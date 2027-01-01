"""Measurement-based statistics shared by bench logs, replay and simulation.

All time differences use one clock per data set. "None" means no evidence.
No device, serial driver or simulation dependency is imported here.
"""
from itertools import groupby
import math
from typing import NamedTuple

from tools.profiles import directed_corners, endurance, RUN_TIMES


class Result(NamedTuple):
    summary: dict
    series: dict  # label -> [(seconds, value or None), ...]
    unit: str


def number(row, key):
    try:
        x = float(row[key])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"Missing or invalid {key}") from exc
    if not math.isfinite(x):
        raise ValueError(f"Nonfinite {key}")
    return x


def integer(row, key):
    x = number(row, key)
    if x < 0 or x != int(x):
        raise ValueError(f"Expected nonnegative integer {key}")
    return int(x)


def rms(values):
    return math.sqrt(math.fsum(x*x for x in values) / len(values)) if values else None


def ack_timing(rows):
    """The Pi measures its own round trips. A target ACK is not a motor ACK."""
    target_rtt = []
    errors = n = rejected = 0
    for row in rows:
        n += 1
        errors = max(errors, integer(row, "parser_errors"))
        rejected += int(integer(row, "status") != 0)
        if integer(row, "kind") == 2:
            value = number(row, "rtt_ms")
            if value < 0:
                raise ValueError("Negative target ACK round-trip time")
            target_rtt.append(value)
    count = len(target_rtt)
    return dict(acks=n, rejected=rejected, parser_errors=errors, target_acks=count,
                target_rtt_p95_ms=sorted(target_rtt)[math.ceil(.95*count)-1] if count else None,
                estimated_mean_one_way_ms=sum(target_rtt)/(2*count) if count else None)


def vision(rows):
    """Include every observed raw center, even a rejected or expired detection."""
    seen, sizes, errors, delays, recovery, curve = set(), set(), [], [], [], []
    valid = duplicates = 0
    lost_at = previous_capture = previous_done = first_done = None
    for row in rows:
        index = integer(row, "frame_id")
        if index in seen:
            duplicates += 1
            continue
        capture = number(row, "capture_s")
        done = number(row, "processed_s")
        if (done < capture or previous_capture is not None and
                (capture <= previous_capture or done < previous_done)):
            raise ValueError("Nonmonotonic capture or processing timestamps")
        if first_done is None:
            first_done = done
        previous_capture, previous_done = capture, done
        seen.add(index)
        size = integer(row, "width"), integer(row, "height")
        sizes.add(size)
        if len(sizes) > 1 or min(size) == 0:
            raise ValueError("Analyze one nonempty image resolution per run")
        flag = integer(row, "valid")
        error = None
        if any(row.get(k) not in (None, "") for k in ("raw_u", "raw_v")):
            offset = [number(row, "raw_"+k) - number(row, "aim_"+k) for k in ("u", "v")]
            error = math.hypot(*offset)
            errors.append(error)
        if flag not in (0, 1) or flag and error is None:
            raise ValueError("Invalid validity flag or missing valid center")
        curve.append((capture, error))
        delays.append((done - capture) * 1000)
        if flag:
            valid += 1
            if lost_at is not None:
                recovery.append(capture - lost_at)
                lost_at = None
        elif valid and lost_at is None:
            lost_at = capture
    count = len(seen)
    elapsed = previous_done - first_done if previous_done is not None and first_done is not None else None
    fps = (count - 1) / elapsed if elapsed else None
    error = rms(errors)
    return Result(dict(
        resolution=next(iter(sizes), None), unique_frames=count, duplicates=duplicates,
        missing_frame_ids=max(seen)-min(seen)+1-count if count else None,
        processed_span_s=elapsed, fps=fps, raw_centers=len(errors), rmse_px=error,
        valid_frames=valid, valid_fraction=valid/count if count else None,
        loss_fraction=1-valid/count if count else None, reacquisition_s=recovery,
        ends_lost=lost_at is not None, mean_latency_ms=sum(delays)/count if count else None,
        p95_latency_ms=sorted(delays)[math.ceil(.95*count)-1] if count else None,
        max_latency_ms=max(delays, default=None),
        meets_target=bool(valid and fps and 20-1e-9 <= fps <= 25+1e-9 and error <= 15)),
        {"Raw center error": curve}, "px")


def yaw(rows):
    """Require matched time and disturbance records from an independent reference."""
    trials: list[list[tuple[float, ...]]] = [[], []]
    for row in rows:
        flag = integer(row, "compensation")
        if flag not in (0, 1):
            raise ValueError("compensation must be 0 or 1")
        sample = tuple(number(row, key) for key in ("t_s", "base_yaw_deg", "external_yaw_deg"))
        if trials[flag] and sample[0] <= trials[flag][-1][0]:
            raise ValueError("Use strictly increasing time per trial")
        trials[flag].append(sample)
    off, on = trials
    if len(off) < 2 or len(off) != len(on):
        raise ValueError("Need two matching independent yaw measurements")
    if any(abs(a[0]-b[0]) > 1e-6 or abs(a[1]-b[1]) > .05 for a, b in zip(off, on)):
        raise ValueError("Mismatched windows or base motion")
    if abs(off[0][2]-on[0][2]) > .05:
        raise ValueError("Initial directions differ")
    if max(abs(x[1]-off[0][1]) for x in off) <= .05:
        raise ValueError("No measurable disturbance")
    summary = dict(duration_s=off[-1][0]-off[0][0], samples_per_trial=len(off))
    curves = {}
    for name, trial in zip(("open", "closed"), trials):
        err = [math.remainder(a-trial[0][2], 360) for t, base, a in trial]
        summary[name + "_peak_deg"] = max(map(abs, err))
        summary[name + "_rms_deg"] = rms(err)
        curves[name.title() + " LOS"] = [(x[0], e) for x, e in zip(trial, err)]
    summary["closed_within_3_deg"] = summary["closed_peak_deg"] <= 3
    summary["open_minus_15_deg"] = summary["open_peak_deg"] - 15
    return Result(summary, curves, "deg")


# MCU telemetry. The encoder axis counters are independent, a held sample is
# never additional settling evidence. The boot flags report previous reset
# causes, so a constant nonzero flag alone does not imply a reset in the run.
TOL_DEG = 0.5
DWELL_MS = 100
MAX_GAP_MS = 120
MAX_AGE_MS = 40
COUNTERS = ("imu_count", "control_count", "pair_count", "yaw_count", "pitch_count",
            "timeouts", "missed", "link_errors")


def telemetry(rows, mode):
    """Isolate one complete session, retaining fault rows and rejecting restarts."""
    samples: list[dict] = []
    end = False
    boot_at_exit = False
    for row in rows:
        current, fault = integer(row, "mode"), integer(row, "fault")
        if current != mode and not samples:
            continue
        if current == mode and end:
            raise ValueError("Multiple runs in file. Split by session before analysis")
        if current != mode:
            if not end and not fault:
                boot_at_exit = (integer(row, "time_ms") < samples[-1]["time_ms"]
                                or integer(row, "control_count") < samples[-1]["control_count"])
            end = True
            if not fault or samples[-1]["fault"]:
                continue
        fields = ("time_ms", "phase", "point", "feedback_age_ms", "jitter_us",
                  "reset_flags", *COUNTERS)
        s = {key: integer(row, key) for key in fields}
        s.update(fault=fault)
        for key in ("imu_age_ms", "skew_us", "sensor_errors", "token", "flags"):
            if key in row:
                s[key] = integer(row, key)
        for key in ("yaw_deg", "pitch_deg", "cmd_yaw_deg", "cmd_pitch_deg", "imu_yaw_deg"):
            s[key] = number(row, key)
        samples.append(s)
    if not samples:
        raise ValueError("No telemetry from the requested mode")
    first, last = samples[0], samples[-1]
    resets = int(boot_at_exit) + sum(
        b["time_ms"] <= a["time_ms"] or any(b[k] < a[k] for k in COUNTERS)
        for a, b in zip(samples, samples[1:]))
    dt = (last["time_ms"]-first["time_ms"])/1000
    gaps = sum(b["time_ms"]-a["time_ms"] > MAX_GAP_MS for a, b in zip(samples, samples[1:]))
    faults = sorted({s["fault"] for s in samples if s["fault"]})
    # The same sample repeated across a watchdog window is not evidence
    # that a loop ran. Keep old logs without optional fields usable.
    stalled = []
    for key, maximum in (("imu_count", 16), ("control_count", 15), ("pair_count", 60),
                         ("yaw_count", MAX_AGE_MS), ("pitch_count", MAX_AGE_MS)):
        since = samples[0]
        for row in samples[1:]:
            if row[key] != since[key]:
                since = row
            elif row["time_ms"] - since["time_ms"] > maximum:
                stalled.append(key)
                break
    sessions = {s.get("token") for s in samples}
    summary = dict(samples=len(samples), observed_s=None if resets else dt,
                   stalled_counters=stalled, session_changed=len(sessions) > 1,
                   imu_not_ready=sum("flags" in s and not (s["flags"] & 1) for s in samples),
                   counter_restarts=resets, first_reset_flags=first["reset_flags"],
                   faults=faults, telemetry_gaps=gaps,
                   stale_samples=sum(s["feedback_age_ms"] > MAX_AGE_MS for s in samples),
                   max_reported_jitter_us=max(s["jitter_us"] for s in samples))
    for key in COUNTERS:
        diff = last[key]-first[key]
        if key.endswith("_count"):
            summary[key[:-6]+"_hz"] = diff/dt if not resets and dt else None
        else:
            summary[key] = diff if not resets else None
    replies = sum(last[k]-first[k] for k in ("yaw_count", "pitch_count"))
    requests = replies + last["timeouts"]-first["timeouts"]
    summary.update(
        motor_replies=None if resets else replies,
        motor_timeout_fraction=None if resets or not requests else summary["timeouts"]/requests,
        max_imu_age_ms=max((s["imu_age_ms"] for s in samples if "imu_age_ms" in s), default=None),
        max_observed_skew_us=max((s["skew_us"] for s in samples if "skew_us" in s), default=None),
        sensor_errors=(last["sensor_errors"]-first["sensor_errors"]
                       if not resets and "sensor_errors" in last and "sensor_errors" in first else None))
    curves = {}
    for axis in ("yaw", "pitch"):
        key = axis + "_deg"
        angles = [s[key] for s in samples if s["feedback_age_ms"] <= MAX_AGE_MS]
        summary[key+"_range"] = [min(angles), max(angles)] if angles else None
        curves[axis.title() + " feedback - command"] = [
            ((s["time_ms"]-first["time_ms"])/1000,
             s[key]-s["cmd_"+key] if s["feedback_age_ms"] <= MAX_AGE_MS else None)
            for s in samples]
    summary.update(endpoint_tol_deg=TOL_DEG, required_dwell_s=DWELL_MS/1000)
    return samples, summary, curves


def arrival(samples, goal):
    """First confirmation in the final uninterrupted in-tolerance window."""
    begin = prev = confirmed = None
    for s in samples:
        t = s["time_ms"]
        if (s["fault"] or s["feedback_age_ms"] > MAX_AGE_MS or
                abs(s["yaw_deg"]-goal[0]) > TOL_DEG or abs(s["pitch_deg"]-goal[1]) > TOL_DEG):
            begin = prev = confirmed = None
            continue
        if prev is not None and t - prev["time_ms"] > MAX_GAP_MS:
            begin = prev = confirmed = None
        if prev is not None and (s["yaw_count"] <= prev["yaw_count"] or
                                 s["pitch_count"] <= prev["pitch_count"]):
            continue
        if begin is None:
            begin = t
        if confirmed is None and t - begin >= DWELL_MS:
            confirmed = t
        prev = s
    return confirmed


def healthy(summary):
    return not (summary["faults"] or summary["counter_restarts"] or
                summary["stalled_counters"] or summary["session_changed"] or
                summary["imu_not_ready"] or (summary["max_observed_skew_us"] or 0) > 3000 or
                summary["telemetry_gaps"] or summary["stale_samples"] or
                (summary["max_imu_age_ms"] or 0) > 16)


def within_travel(summary, yaw_limit, pitch_limit):
    return all(bounds and max(map(abs, bounds)) <= limit+TOL_DEG
               for bounds, limit in ((summary["yaw_deg_range"], yaw_limit),
                                     (summary["pitch_deg_range"], pitch_limit)))


def scan(rows, signs=(1, 1)):
    samples, summary, curves = telemetry(rows, 4)
    corners = directed_corners(signs)
    phases = [(k, list(g)) for k, g in groupby(samples, key=lambda x: x["phase"])]
    order = [k for k, g in phases]
    starts = {k: g[0]["time_ms"] for k, g in phases}
    times, checks = [], []
    for i, (phase, group) in enumerate(phases):
        if phase > 3:
            continue
        # First sample of the next phase is the MCU handoff at the old endpoint.
        segment = group + (phases[i+1][1][:1] if i+1 < len(phases) else [])
        t = arrival(segment, corners[phase])
        times.append(t)
        if phase:
            a, b = corners[phase-1], corners[phase]
            axis = 1 if phase == 2 else 0
            key, fixed = ("pitch_deg", "yaw_deg") if axis else ("yaw_deg", "pitch_deg")
            direction = math.copysign(1, b[axis]-a[axis])
            # Directed multi-turn feedback must actually traverse the long arc.
            progress = [direction*(s[key]-a[axis]) for s in segment]
            peak = -math.inf
            correct = True
            for s, p in zip(segment, progress):
                peak = max(peak, p)
                if (peak-p > TOL_DEG or p < -TOL_DEG or p > abs(b[axis]-a[axis])+TOL_DEG
                        or abs(s[fixed]-a[1-axis]) > TOL_DEG):
                    correct = False
            checks.append(correct and progress[0] <= TOL_DEG
                          and progress[-1] >= abs(b[axis]-a[axis])-TOL_DEG)
    start = starts.get(1)
    program = (starts[4]-start)/1000 if start is not None and 4 in starts else None
    confirmed = len(times) == 4 and all(t is not None for t in times)
    final_hold = bool(4 in starts and all(
        abs(s["yaw_deg"] - corners[-1][0]) <= TOL_DEG and
        abs(s["pitch_deg"] - corners[-1][1]) <= TOL_DEG
        for s in samples if s["phase"] == 4))
    summary.update(
        phases=order, directed_segments_ok=checks, final_hold_ok=final_hold,
        settled_corners=sum(t is not None for t in times),
        confirmation_s_from_scan=[(t-start)/1000 if t is not None and start is not None else None
                                  for t in times],
        segment_program_s=[(starts[i+1]-starts[i])/1000 if i in starts and i+1 in starts else None
                           for i in (1, 2, 3)],
        preposition_s=(start-samples[0]["time_ms"])/1000 if start is not None else None,
        reference_motion_s=sum(RUN_TIMES), program_s=program,
        feedback_s=(times[-1]-start)/1000 if confirmed and start is not None else None,
        complete=healthy(summary) and within_travel(summary, 120, 25)
                 and order == [0, 1, 2, 3, 4] and confirmed and final_hold
                 and all(checks) and summary["pair_hz"] is not None and summary["pair_hz"] > 0)
    return Result(summary, curves, "deg")


def endurance_run(rows, schedule=None):
    samples, summary, curves = telemetry(rows, 5)
    points = list(endurance()) if schedule is None else schedule
    grouped = [(k, list(g)) for k, g in groupby(samples, key=lambda s: s["point"]) if k]
    indices = [k for k, g in grouped]
    if any(i > len(points) for i in indices):
        raise ValueError("Waypoint outside schedule")
    sent, reached, timeout, lateness = set(), set(), set(), []
    confirmations = {}
    start = next((s["time_ms"] for s in samples if s["phase"] == 5), None)
    stop = next((s["time_ms"] for s in samples if s["phase"] == 4), None)
    for i, (k, group) in enumerate(grouped):
        point = points[k-1]
        segment = group + (grouped[i+1][1][:1] if i+1 < len(grouped) else [])
        # A selected index alone does not prove command transmission.
        if segment[-1]["pair_count"] > segment[0]["pair_count"]:
            sent.add(k)
        # Handoff timestamps can be quantized by telemetry. A later sample
        # moving toward k+1 must not invalidate a proven dwell at k.
        t = arrival(group, (point.yaw_deg, point.pitch_deg))
        if t is None and len(segment) > len(group):
            t = arrival(segment, (point.yaw_deg, point.pitch_deg))
        if k in sent and t is not None and not any(s["phase"] == 6 for s in group):
            reached.add(k)
            if start is not None:
                confirmations[k] = (t-start)/1000
        if any(s["phase"] == 6 for s in group):
            timeout.add(k)
        if start is not None and k > 1 and group[-1]["phase"] != 6:
            late = (segment[-1]["time_ms"]-start)/1000-point.time_s
            lateness.append(abs(late))
    # Difference of IMU and encoder changes on a stationary base. This is
    # relative consistency only. It cannot establish absolute heading drift.
    drift = None
    if healthy(summary) and len(samples) > 1:
        # The MCU transmits wrapped IMU yaw but multi-turn encoder position.
        imu_change = math.fsum(math.remainder(b["imu_yaw_deg"]-a["imu_yaw_deg"], 360)
                               for a, b in zip(samples, samples[1:]))
        drift = imu_change - (samples[-1]["yaw_deg"]-samples[0]["yaw_deg"])
    elapsed = (stop-start)/1000 if start is not None and stop is not None else None
    phases = [k for k, _ in groupby(samples, key=lambda s: s["phase"])]
    correct_phase = phases == [0, 5, 4] and all(
        (s["phase"] == 0 and s["point"] in (0, 1)) or
        (s["phase"] == 5 and 2 <= s["point"] <= len(points)) or
        (s["phase"] == 4 and s["point"] == len(points)) for s in samples)
    summary.update(
        phases=phases, phase_order_ok=correct_phase,
        schedule="original order / substitute times" if schedule is None else "imported",
        planned=len(points), sent=len(sent), settled=len(reached), timed_out=len(timeout),
        skipped=len(points)-len(sent|timeout), pending=len(sent-reached-timeout),
        first_confirmation_s=confirmations.get(1), last_confirmation_s=confirmations.get(len(points)),
        missing_waypoints=sorted(set(range(1, len(points)+1))-reached),
        preposition_s=(start-samples[0]["time_ms"])/1000 if start is not None else None,
        max_schedule_error_s=max(lateness, default=None), active_elapsed_s=elapsed,
        relative_yaw_drift_deg=drift,
        complete=healthy(summary) and within_travel(summary, 30, 10)
                 and correct_phase and len(reached) == len(points) and not timeout
                 and indices == list(range(1, len(points)+1))
                 and elapsed is not None and elapsed >= 1200)
    return Result(summary, curves, "deg")
