"""Four independent offline experiments. No device access is possible here."""
import argparse
import csv
import json
import math
from pathlib import Path
from time import perf_counter
from xml.sax.saxutils import escape

from . import metrics
from .profiles import load_schedule, scan_budget


def synthetic_tracking():
    """Project a fixed far marker into the camera, occlude, then move it once."""
    import cv2
    import numpy as np
    from tests.rig import Rig, Mode
    from vision.pipeline import Pipeline

    pipe = Pipeline.synthetic()
    with Rig() as rig:
        rig.start(Mode.TRACK)
        state = rig.step(40)
        for index in range(200):
            goal = (4.2, -2.2) if index < 100 else (-3., 2.2)
            dy = math.radians(goal[0] - state["truth_yaw_deg"])
            dp = math.radians(goal[1] - state["truth_pitch_deg"])
            point = (320 + round(500*math.tan(dy)), 240 - round(500*math.tan(dp)/math.cos(dy)))
            img = np.zeros((480, 640, 3), np.uint8)
            if not 93 <= index < 100:
                cv2.circle(img, point, 13, (0, 0, 255), -1)
            t = state["time_ms"] / 1000
            # Virtual 3 ms image processing, 40 ms acquisition interval.
            row = pipe.process(img, index+1, t, t+.003)
            rig.step(3)
            rig.target(index+1, row["dyaw_deg"] or 0, row["dpitch_deg"] or 0,
                       valid=bool(row["valid"]), age_ms=3)
            row.update(truth_yaw_deg=state["truth_yaw_deg"],
                       truth_pitch_deg=state["truth_pitch_deg"], fault=state["fault"])
            yield row
            state = rig.step(37)
            if state["fault"]:
                raise RuntimeError(f'TRACK fault {state["fault"]} after frame {index+1}')


def yaw_trials():
    """Different rig instances with identical excitation and observation windows."""
    from tests.rig import Rig, Mode

    for enabled in (0, 1):
        with Rig() as rig:
            if enabled:
                rig.start(Mode.HOLD)
            state = rig.step(200)
            for tick in range(1601):
                t = tick*.005
                angle = 2*math.pi*t/8
                base = 12*math.sin(angle) - 1.5*math.sin(3*angle)
                if tick:
                    state = rig.step(5, base_yaw_deg=base)
                if state["fault"]:
                    raise RuntimeError(f'Yaw trial fault {state["fault"]}')
                # Read the simulated camera pose from the plant, never from fusion.
                yield dict(t_s=t, compensation=enabled, base_yaw_deg=base,
                           external_yaw_deg=state["truth_yaw_deg"])


def motion(name):
    from tests.rig import Rig, Mode

    if name == "scan" and not scan_budget()["feasible"]:
        raise ValueError("Infeasible simulation settings")
    with Rig() as rig:
        rig.start(Mode.SCAN if name == "scan" else Mode.ENDURANCE)
        yield rig.state()
        step, limit = (10, 20_000) if name == "scan" else (40, 1_250_000)
        for _ in range(limit//step):
            state = rig.step(step)
            yield state
            if state["phase"] in (4, 6) or state["fault"]:
                break


def simulate(name):
    if name == "vision":
        return synthetic_tracking()
    if name == "yaw":
        return yaw_trials()
    return motion(name)


def read_rows(path):
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        suffix = path.suffix.lower()
        if suffix == ".csv":
            rows = list(csv.DictReader(stream))
        elif suffix == ".jsonl":
            rows = [json.loads(line) for line in stream if line.strip()]
        elif suffix == ".json":
            rows = json.load(stream)
        else:
            raise ValueError("Use .csv, .json (array of rows), or .jsonl")
        if not isinstance(rows, list) or not rows or not all(isinstance(r, dict) for r in rows):
            raise ValueError("Expected a nonempty sequence of measurements")
        return rows


def plot(path, title, result):
    """Small, dependency-free SVG. Keep extrema when reducing long records."""
    times = [t for curve in result.series.values() for t, y in curve]
    values = [y for curve in result.series.values() for t, y in curve if y is not None]
    x0, x1 = min(times, default=0), max(times, default=1)
    def scale(v):
        unit = 10 ** (math.floor(math.log10(v)) - 1)
        return math.ceil(v / (5 * unit)) * 5 * unit

    hi = scale(1.02 * max(.1, max(map(abs, values), default=0)))
    lo = 0 if result.unit == "px" else -hi
    dx = scale(max(1e-8, x1-x0))
    s = result.summary
    if "resolution" in s and s["resolution"]:
        caption = (f'{s["resolution"][0]} × {s["resolution"][1]} px   ·   '
                   f'{s["raw_centers"]}/{s["unique_frames"]} detected')
        if s["fps"] is not None:
            caption += f'   ·   {s["fps"]:.2f} fps'
        if s["rmse_px"] is not None:
            caption += f'   ·   RMSE {s["rmse_px"]:.2f} px'
    elif "samples_per_trial" in s:
        caption = (f'{s["samples_per_trial"]} samples per trial   ·   '
                   f'Peak error {s["open_peak_deg"]:.2f}° open loop, {s["closed_peak_deg"]:.2f}° closed loop')
    else:
        caption = f'{s["samples"]} samples   ·   Endpoint tolerance ±{s["endpoint_tol_deg"]}°'
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 448" role="img">',
        f'<title>{escape(title)}</title><desc>{escape(caption)}</desc>',
        '<rect width="960" height="448" fill="#f8fafc"/>',
        '<g font-family="Arial,sans-serif" font-size="15" fill="#142e43">',
        f'<text x="36" y="40" font-size="23" font-weight="bold">{escape(title)}</text>',
        f'<text x="36" y="67">{escape(caption)}</text>',
        f'<text x="36" y="105" font-weight="bold">Error ({result.unit})</text>',
        '<text x="495" y="431" text-anchor="middle">Elapsed time (s)</text>']
    for j in range(5):
        x, y = 76+205*j, 374-62*j
        svg.extend([
            f'<path stroke="#ccd8e0" d="M76 {y}H896 M{x} 126V374"/>',
            f'<text x="62" y="{y+5}" text-anchor="end">{lo+(hi-lo)*j/4:.3g}</text>',
            f'<text x="{x}" y="401" text-anchor="middle">{dx*j/4:.4g}</text>'])
    for j, (label, curve) in enumerate(result.series.items()):
        color = ("#006c8e", "#b94816")[j]
        x = 370+265*j
        svg.append(f'<path stroke="{color}" stroke-width="3" d="M{x} 100h28"/>')
        svg.append(f'<text x="{x+36}" y="105">{escape(label)}</text>')
        if result.unit == "px" and any(y is None for _, y in curve):
            svg.append('<rect x="635" y="91" width="25" height="15" fill="#f7dca9"/>')
            svg.append('<text x="672" y="105">No detection</text>')
            for (t, y), (next_t, _) in zip(curve, curve[1:]):
                if y is None:
                    svg.append(f'<rect x="{76+820*(t-x0)/dx:.2f}" y="126" '
                               f'width="{820*(next_t-t)/dx:.2f}" height="248" fill="#f7dca9"/>')
        parts = []
        stride = max(1, len(curve)//1650)
        pen = "M"
        for k in range(0, len(curve), stride):
            group = curve[k:k+stride]
            if stride > 2 and all(y is not None for t, y in group):
                group = sorted({min(group, key=lambda p: p[1]), max(group, key=lambda p: p[1])})
            for t, y in group:
                if y is None:
                    pen = "M"
                    continue
                parts.append(f"{pen}{76+820*(t-x0)/dx:.2f},{374-248*(y-lo)/(hi-lo):.2f}")
                pen = "L"
        svg.append(f'<path fill="none" stroke="{color}" stroke-width="2.3" d="{" ".join(parts)}"/>')
    if not values:
        svg.append('<text x="450" y="200">No measurements</text>')
    svg.append('</g></svg>')
    path.write_text("\n".join(svg) + "\n", encoding="utf-8", newline="\n")


def analyze(name, rows, signs=(1, 1), schedule=None):
    if name == "vision":
        return metrics.vision(rows)
    if name == "yaw":
        return metrics.yaw(rows)
    if name == "scan":
        return metrics.scan(rows, signs)
    return metrics.endurance_run(rows, schedule)


def save_json(path, report):
    path.write_text(json.dumps(report, allow_nan=False, indent=2)+"\n", encoding="utf-8")


def run(name, out, source=None, origin=None, signs=(1, 1), schedule=None):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = perf_counter()
    input_source = None
    session_mode = None
    if source is None:
        rows = [dict(r, origin="simulation") for r in simulate(name)]
        origin = "simulation"
        with (out / (name+".csv")).open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    else:
        rows = read_rows(source)
        session = source.with_name("session.json")
        sources = {str(row.get(key, "")).strip().lower() for row in rows
                   for key in ("source", "origin") if row.get(key)}
        if session.is_file():
            info = json.loads(session.read_text(encoding="utf-8-sig"))
            if isinstance(info, dict):
                if info.get("source"):
                    sources.add(str(info["source"]).strip().lower())
                session_mode = info.get("mode")
        if sources:
            input_source = ", ".join(sorted(sources))
        offline = {"simulation", "synthetic", "video", "replay", "host simulation"}
        if origin in ("hardware", "historical") and sources & offline:
            raise ValueError("Offline input cannot be labeled as hardware or historical measurements")
    result = analyze(name, rows, signs, schedule)
    report = dict(experiment=name, origin=origin or "replay",
                  clock="virtual" if source is None or input_source == "simulation" else "input log",
                  **result.summary)
    if source is not None:
        if input_source == "simulation" and all(r.get("clock") == "host monotonic" for r in rows):
            report["clock"] = "host monotonic"
        report["input_source"] = input_source
        report["session_mode"] = session_mode
        link = source.with_name("link.jsonl")
        if source.name in ("vision.csv", "telemetry.csv") and link.is_file() and link.stat().st_size:
            report["link"] = metrics.ack_timing(read_rows(link))
    else:
        report["host_runtime_s"] = perf_counter()-t0
        if name == "scan":
            report["trajectory"] = scan_budget()
        if name == "vision":
            e = [v for t, v in result.series["Raw center error"]]
            report["initial_errors_px"] = [e[0], e[100]]
            report["last_10_max_px"] = [
                max(group) if None not in group else None for group in (e[83:93], e[-10:])]
    titles = {"vision": "Visual tracking", "scan": "Scan following error",
              "yaw": "Line-of-sight stabilization", "endurance": "Endurance following error"}
    plot(out / (name+".svg"), titles[name] + "  /  " + report["origin"], result)
    save_json(out / (name+".json"), report)
    return report


def main(argv=None):
    names = ("vision", "scan", "yaw", "endurance")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", nargs="?", choices=("all", *names), default="all")
    parser.add_argument("--out", type=Path, help="Default runs/experiments, or runs/analysis for files")
    parser.add_argument("--input", type=Path, help="Analyze one CSV/JSON/JSONL file instead of simulating")
    parser.add_argument("--origin", choices=("replay", "historical", "hardware"))
    parser.add_argument("--schedule", type=Path, help="Recorded time_s,yaw_deg,pitch_deg waypoints")
    parser.add_argument("--signs", type=int, nargs=2, help="Yaw and pitch signs for recorded scan")
    args = parser.parse_args(argv)
    if args.input and args.name == "all" or not args.input and (args.origin or args.signs or args.schedule):
        parser.error("Use --input and a single experiment name for all replay options")
    if args.schedule and args.name != "endurance" or args.signs and args.name != "scan":
        parser.error("--schedule applies to endurance, --signs applies to scan")
    if args.out is None:
        args.out = Path("runs/analysis" if args.input else "runs/experiments")
    try:
        schedule = load_schedule(args.schedule) if args.schedule else None
        reports = {}
        for name in names if args.name == "all" else (args.name,):
            if args.input and args.input.resolve() == (args.out / (name+".json")).resolve():
                parser.error("Choose an output directory different from the input JSON")
            reports[name] = run(name, args.out, args.input, args.origin, args.signs or (1, 1), schedule)
        if args.name == "all":
            save_json(args.out / "summary.json", reports)
        print(json.dumps(reports, allow_nan=False, indent=2))
    except (ValueError, KeyError, OSError) as exc:
        parser.error(f"Cannot evaluate: {exc}")


if __name__ == "__main__":
    main()
