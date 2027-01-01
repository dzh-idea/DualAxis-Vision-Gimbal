"""Offline reference plans only. Contains no motion or serial interface."""
import argparse
import csv
import math
import sys
from typing import NamedTuple


class Reference(NamedTuple):
    time_s: float
    yaw_deg: float
    pitch_deg: float
    phase: str


# The interpolation-only reference contains 7.1 s of motion. The controller
# reserves 100 ms at the end of every leg, outside cubic interpolation.
CORNERS = ((-120, 25), (120, 25), (120, -25), (-120, -25))
PHASES = ("upper", "transition", "lower")
DEFAULT_TIMES = (3.1, 0.9, 3.1)
RUN_TIMES = (2.96, 0.88, 2.96)
# The controller starts at the lower left. The alternate offline profile
# reflects the path vertically, beginning at the upper left.
ENDURANCE_CORNERS = ((-30, -10), (30, -10), (30, 10), (-30, 10))


def _positive(values):
    try:
        valid = all(not isinstance(v, bool) and math.isfinite(v) and v > 0 for v in values)
    except (OverflowError, TypeError) as exc:
        raise ValueError("Expected positive finite values") from exc
    if not valid:
        raise ValueError("Expected positive finite values")


def requirements(durations=DEFAULT_TIMES):
    """Analytic max |v| and |a| for each cubic segment in deg/s, deg/s²."""
    if len(durations) != 3:
        raise ValueError("Expected three segment times")
    _positive(durations)
    result = []
    for (axis, distance), t in zip(((0, 240), (1, 50), (0, 240)), durations):
        speed, accel = 1.5 * distance / t, 6.0 * distance / t / t
        _positive((speed, accel))
        result.append((axis, speed, accel))
    return result


def min_times(speed, accel):
    """Minimum segment times for this cubic family; add time to settle separately."""
    if len(speed) != 2 or len(accel) != 2:
        raise ValueError("Need two independent axis limits")
    _positive((*speed, *accel))
    result = tuple(max(v / speed[j], math.sqrt(a / accel[j]))
                   for j, v, a in requirements((1, 1, 1)))
    _positive(result)
    return result


def directed_corners(signs=(1, 1)):
    if len(signs) != 2 or any(isinstance(sign, bool) or sign not in (-1, 1) for sign in signs):
        raise ValueError("Both direction factors must be +1 or -1")
    return tuple((y * signs[0], p * signs[1]) for y, p in CORNERS)


def scan(durations=DEFAULT_TIMES, hz=100, limits=None, signs=(1, 1)):
    """Generate unwrapped joint targets, preserving both 240-degree sweeps."""
    requirements(durations)
    if type(hz) is not int or hz <= 0:
        raise ValueError("Expected a positive integral sample rate")
    if hz > 2**53 or sum(durations) * hz > 2**53:
        raise ValueError("Sample clock exceeds exact floating-point tick range")
    steps = [round(t * hz) for t in durations]
    if any(n < 1 or abs(t * hz - n) > 1e-8 for n, t in zip(steps, durations)):
        raise ValueError("Use segment lengths aligned to the reference clock")
    if limits is not None:
        minimum = min_times(*limits)
        if any(t + 1e-9 < need for t, need in zip(durations, minimum)):
            raise ValueError("Profile exceeds configured limits, minimum segment times: %r" % (minimum,))
    corners = directed_corners(signs)
    tick = 0
    yield Reference(0, corners[0][0], corners[0][1], "start")
    for i, count in enumerate(steps):
        (x, y), (ex, ey) = corners[i:i + 2]
        for j in range(1, count + 1):
            tick += 1
            u = j / count
            s = u * u * (3 - 2 * u)
            yield Reference(tick / hz, x + (ex - x) * s, y + (ey - y) * s, PHASES[i])


def scan_budget(durations=RUN_TIMES, speed=(130, 100), accel=(250, 450),
                rpm=(25, 20), step=(1.5, 1.2), travel=(720, 720), settle_s=0.1):
    """Check a 100 Hz continuous cubic with 0.1-degree F32C commands.

    The drive speed is a ceiling, not evidence of mechanical response.
    Quantized *position* increments are bounded separately from analytic
    trajectory acceleration. Differentiating the staircase is inappropriate.
    """
    for pair in (speed, accel, rpm, step, travel):
        if len(pair) != 2:
            raise ValueError("Expected a limit for each axis")
        _positive(pair)
    _positive((settle_s,))
    if any(x <= 0.1 for x in step) or any(6*r <= 10 for r in rpm):
        raise ValueError("No speed available after one F32C quantum of margin per 10 ms")
    # Same worst-case rounding allowance as firmware/core/motion.c.
    caps = tuple(min(s, 6*r-10, (d-.1)*100)
                 for s, r, d in zip(speed, rpm, step))
    ticks = [t*100 for t in min_times(caps, accel)]
    _positive(ticks)
    shortest = [math.ceil(t-1e-9)/100 for t in ticks]
    segments, reasons = [], []
    pre_min = 0.
    for i, (axis, d) in enumerate((("yaw", 120), ("pitch", 25))):
        if travel[i] < d+.5:
            reasons.append(f"{axis} travel {travel[i]} < {d+.5} deg including tolerance")
        if speed[i] > 6*rpm[i] or int(rpm[i]) != rpm[i] or rpm[i] > 1000:
            reasons.append(f"{axis} check integer drive RPM and configured speed ceiling")
        pre_min = max(pre_min, 1.5*d/caps[i], math.sqrt(6*d/accel[i]))
    if pre_min > 2+1e-9:
        reasons.append(f"preposition needs {pre_min:.4f} s > 2.0 s")
    for phase, (i, v, a), t in zip(PHASES, requirements(durations), durations):
        max_step = v*.01 + .1
        for key, value, limit in (("speed_dps", v, speed[i]), ("accel_dps2", a, accel[i]),
                                  ("drive_rpm", (v+10)/6, rpm[i]), ("step_deg", max_step, step[i])):
            if value > limit + 1e-9:
                reasons.append(f"{phase} {key} {value:.4f} > {limit:g}")
        if not .01 <= t <= 60 or abs(t*100-round(t*100)) > 1e-8:
            reasons.append(f"{phase} must be 10 ms to 60 s on the 10 ms tick")
        segments.append(dict(phase=phase, time_s=t, peak_dps=v, peak_dps2=a,
                             required_rpm=math.ceil((v+10)/6), quantized_step_bound_deg=max_step))
    return dict(feasible=not reasons, reasons=reasons, segments=segments,
                min_preposition_s=math.ceil(pre_min*100-1e-9)/100,
                min_segment_s=shortest, min_including_dwell_s=sum(shortest)+3*settle_s,
                configured_including_dwell_s=sum(durations)+3*settle_s)


def endurance(count=416, duration_s=1200, *, upper_first=False):
    """Offline schedule with substitute times and a choice of first corner."""
    _positive((duration_s,))
    if type(count) is not int or count < 2 or count > 2**53:
        raise ValueError("Expected an integer waypoint count in [2, 2**53]")
    previous = -1.0
    for i in range(count):
        time_s = (i / (count - 1)) * duration_s
        if time_s <= previous:
            raise ValueError("Waypoint timestamps collapse at this precision")
        previous = time_s
        yaw, pitch = ENDURANCE_CORNERS[i % 4]
        phase = "example" if upper_first else "substitute"
        yield Reference(time_s, yaw, -pitch if upper_first else pitch, f"{phase}_{i + 1:03d}")


def load_schedule(path):
    """Load a recorded schedule for analysis only. Never updates the board."""
    with open(path, encoding="utf-8-sig", newline="") as stream:
        points = [Reference(float(r["time_s"]), float(r["yaw_deg"]),
                            float(r["pitch_deg"]), "imported_%03d" % i)
                  for i, r in enumerate(csv.DictReader(stream), 1)]
    if len(points) != 416 or points[0].time_s != 0:
        raise ValueError("Need 416 points, starting at time 0")
    previous = -1.
    for point in points:
        if not (math.isfinite(point.time_s) and point.time_s > previous
                and abs(point.yaw_deg) <= 30 and abs(point.pitch_deg) <= 10):
            raise ValueError(f"Check times and travel at {point.phase}")
        previous = point.time_s
    if any(len({p[index] for p in points}) < 2 for index in (1, 2)):
        raise ValueError("Endurance requires motion on both axes")
    return points


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=["scan", "endurance", "budget"])
    parser.add_argument("--upper-first", action="store_true",
                        help="Reflect the endurance reference vertically (offline only)")
    parser.add_argument("--durations", type=float, nargs=3, default=RUN_TIMES)
    parser.add_argument("--signs", type=int, nargs=2, choices=(-1, 1), default=(1, 1))
    for field in ("speed", "accel", "rpm", "step", "travel"):
        parser.add_argument("--" + field, type=float, nargs=2, metavar=("YAW", "PITCH"))
    args = parser.parse_args()
    if args.upper_first and args.profile != "endurance":
        parser.error("--upper-first applies to endurance only")
    if args.profile != "endurance":
        import json
        try:
            budget = scan_budget(args.durations, **{k: v for k, v in vars(args).items()
                                 if k in ("speed", "accel", "rpm", "step", "travel") and v is not None})
        except ValueError as exc:
            parser.error(str(exc))
        if args.profile == "budget" or not budget["feasible"]:
            print(json.dumps(budget, indent=2), file=sys.stdout if budget["feasible"] else sys.stderr)
            sys.exit(0 if budget["feasible"] else 2)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(Reference._fields)
    refs = (scan(args.durations, signs=args.signs) if args.profile == "scan"
            else endurance(upper_first=args.upper_first))
    for ref in refs:
        writer.writerow(("%.6f" % ref.time_s, "%.5f" % ref.yaw_deg, "%.5f" % ref.pitch_deg, ref.phase))
