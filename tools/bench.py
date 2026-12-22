"""Draw the early prototype's sparse UART snapshots without interpolation."""
from csv import DictReader
from math import ceil, floor, fsum, sqrt
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def snapshots(source):
    with source.open(encoding="utf-8-sig", newline="") as stream:
        rows = [{k: int(row[k]) for k in ("t_ms", "TY", "TP", "BY", "BP")}
                for row in DictReader(stream)]
    if len(rows) < 2 or any(b["t_ms"] <= a["t_ms"] for a, b in zip(rows, rows[1:])):
        raise ValueError("Need at least two samples in increasing time order")
    return rows


def errors(rows):
    """Pointwise errors at logged instants. Never assume a uniform sample rate."""
    if not rows:
        raise ValueError("Missing observations")
    metrics = {"samples": len(rows), "span_s": (rows[-1]["t_ms"] - rows[0]["t_ms"]) / 1000}
    for name, target, reading in (("yaw", "TY", "BY"), ("pitch", "TP", "BP")):
        residuals = [(r[reading] - r[target]) / 10. for r in rows]
        metrics[name] = dict(peak_deg=max(map(abs, residuals)),
                             rmse_deg=sqrt(fsum(e * e for e in residuals) / len(rows)))
    return metrics


def render(rows, output):
    time = [(r["t_ms"] - rows[0]["t_ms"]) / 1000 for r in rows]
    max_gap = max(b - a for a, b in zip(time, time[1:]))
    span = ceil(time[-1])
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 528" role="img">',
        '<title>Early prototype, two-axis setpoint changes and return</title>',
        '<desc>Each cross is a sampled target and each ring an IMU estimate. No interpolation.</desc>',
        '<rect width="960" height="528" fill="#f8fafc"/>',
        '<g font-family="Arial, sans-serif" fill="#142e43">',
        '<text x="36" y="40" font-size="23" font-weight="bold">Two-axis step and return</text>',
        '<text x="924" y="39" text-anchor="end" font-size="15" fill="#226052">BENCH  /  OCT 2026</text>',
        f'<text x="36" y="67" font-size="15">{len(rows)} UART snapshots'
        f'   ·   {time[-1]:.3f} s window   ·   longest gap {max_gap:.3f} s</text>',
        '<g font-size="15">',
        '<path d="M634 56l12 12m-12 0l12 -12" stroke="#b94816" stroke-width="3"/>',
        '<text x="657" y="67">Setpoint</text>',
        '<circle cx="761" cy="62" r="9" fill="none" stroke="#006c8e" stroke-width="2.5"/>',
        '<text x="778" y="67">IMU estimate</text>']
    for axis, target, measured, top in (("Yaw", "TY", "BY", 119), ("Pitch", "TP", "BP", 318)):
        values = [r[key] for r in rows for key in (target, measured)]
        lo, hi = floor((min(values) - 1) / 5) * 5, ceil((max(values) + 1) / 5) * 5
        svg.append(f'<text x="36" y="{top-12}" font-weight="bold">{axis} (deg)</text>')
        for n in range(lo, hi + 1, 5):
            y = top + 142*(hi-n)/(hi-lo)
            svg.append(f'<path stroke="#ccd8e0" d="M91 {y:.2f}h815"/>')
            svg.append(f'<text x="73" y="{y+5:.2f}" text-anchor="end">{n/10:.1f}</text>')
        for tick in range(span+1):
            x = 91 + 815*tick/span
            svg.append(f'<path stroke="#dce5e9" d="M{x:.2f} {top}v142"/>')
            if axis == "Pitch":
                svg.append(f'<text x="{x:.2f}" y="486" text-anchor="middle">{tick}</text>')
        for r, t in zip(rows, time):
            x = 91 + 815*t/span
            yt = top + 142*(hi-r[target])/(hi-lo)
            ym = top + 142*(hi-r[measured])/(hi-lo)
            svg.append(f'<path d="M{x-6:.2f} {yt-6:.2f}l12 12m-12 0l12 -12" '
                       'stroke="#b94816" stroke-width="2.5"/>')
            svg.append(f'<circle cx="{x:.2f}" cy="{ym:.2f}" r="9" fill="none" '
                       'stroke="#006c8e" stroke-width="2.5"/>')
    svg += ['<text x="498" y="514" text-anchor="middle">Time since first sample (s)</text>',
            '</g></g></svg>']
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text("\n".join(svg)+"\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    data = snapshots(ROOT / "examples/bench-steps.csv")
    render(data, ROOT / "runs/bench/steps.svg")
    print(json.dumps(errors(data), indent=2))
