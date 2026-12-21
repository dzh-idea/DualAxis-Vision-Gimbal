"""Host-clock tracking benchmark with simulated mechanics, no camera or UART."""
import argparse
import csv
import math
from pathlib import Path
import time

import cv2
import numpy as np

from tests.rig import Rig, Mode
from vision.pipeline import Pipeline
from .experiments import analyze, plot, save_json


def capture_run():
    pipe = Pipeline.synthetic()
    rows = []
    with Rig() as rig:
        rig.start(Mode.TRACK)
        rig.step(40)  # settle the simulated setup before starting the host timer
        start = time.monotonic()
        advanced_ms = 0
        for index in range(200):
            due = start + index / 24
            remaining = due - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            # Advance the real firmware and plant according to observed host
            # elapsed time, including scheduler lateness, rounded down to ms.
            scene = time.monotonic()
            tick = int((scene-start)*1000)
            state = rig.step(tick-advanced_ms)
            if state["fault"]:
                raise RuntimeError(f'MCU fault {state["fault"]} before frame {index+1}')
            goal = (4.2, -2.2) if index < 100 else (-3., 2.2)
            dy = math.radians(goal[0] - state["truth_yaw_deg"])
            dp = math.radians(goal[1] - state["truth_pitch_deg"])
            point = (320 + round(500*math.tan(dy)), 240 - round(500*math.tan(dp)/math.cos(dy)))
            image = np.zeros((480, 640, 3), np.uint8)
            if not 93 <= index < 100:
                cv2.circle(image, point, 13, (0, 0, 255), -1)

            capture = time.monotonic()
            row = pipe.process(image, index+1, capture)
            advanced_ms = int((time.monotonic()-start)*1000)
            rig.step(advanced_ms-tick)
            age = math.ceil((time.monotonic()-capture)*1000)
            rig.target(index+1, row["dyaw_deg"] or 0, row["dpitch_deg"] or 0,
                       valid=bool(row["valid"]) and age <= 120, age_ms=age)
            ack = time.monotonic()
            row.update(origin="simulation", clock="host monotonic", scene_s=scene,
                       lateness_ms=(scene-due)*1000, capture_to_mock_ack_ms=(ack-capture)*1000,
                       truth_yaw_deg=state["truth_yaw_deg"], truth_pitch_deg=state["truth_pitch_deg"])
            rows.append(row)
    return rows, ack-start


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("runs/paced"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rows, duration = capture_run()
    result = analyze("vision", rows)
    report = dict(experiment="vision", origin="host simulation", clock="host monotonic",
                  requested_fps=24, host_run_s=duration, **result.summary,
                  max_schedule_lateness_ms=max(r["lateness_ms"] for r in rows),
                  mean_capture_to_mock_ack_ms=sum(r["capture_to_mock_ack_ms"] for r in rows)/len(rows))
    with (args.out/"vision.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    save_json(args.out/"vision.json", report)
    plot(args.out/"vision.svg", "Tracking  /  Host-clock simulation", result)
    print((args.out/"vision.json").read_text(encoding="utf-8"))


if __name__ == "__main__":
    main()
