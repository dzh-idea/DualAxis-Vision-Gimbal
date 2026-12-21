"""Replay body-frame BMI088 samples in the firmware estimator without I/O."""
import argparse
import csv
import ctypes as c
import json
import math
from pathlib import Path

from tests.rig import library

COLUMNS = ("gyro_us", "accel_us", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps")
OUTPUT = ("gyro_us", "status", "yaw_deg", "pitch_deg", "bias_x_dps", "bias_y_dps",
          "bias_z_dps", "qw", "qx", "qy", "qz")
STATUS = {-1: "rejected", 0: "calibrating", 1: "ready", 2: "singular"}


def fixture():
    """A stationary bias interval, a yaw sweep and a tilt. Units are g and deg/s."""
    for i in range(1000):
        us = 5000 * (i + 1)
        yaw_rate = 30 if 400 <= i < 600 else 0
        pitch_rate = 15 if 600 <= i < 800 else 0
        # The accelerometer samples the end of each body-rate interval.
        tilt = math.radians(min(200, max(i - 599, 0)) * 15 / 200)
        yield (us, us - 50, math.sin(tilt), 0, -math.cos(tilt),
               0.1, pitch_rate - 0.2, yaw_rate + 0.3)


def read_samples(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.reader(stream, strict=True)
        if tuple(next(reader, ())) != COLUMNS:
            raise ValueError("Expected columns " + ",".join(COLUMNS))
        for row in reader:
            try:
                if len(row) != len(COLUMNS):
                    raise ValueError
                times = (int(row[0]), int(row[1]))
                values = tuple(map(float, row[2:]))
                if not all(math.isfinite(v) for v in values):
                    raise ValueError
            except ValueError as exc:
                raise ValueError(f"Invalid IMU row at line {reader.line_num}") from exc
            yield (*times, *values)


def estimate(samples):
    """Stream the sensor input through gimbal_clock and gimbal_sensor, in order."""
    lib = library()
    obj = None
    previous = None
    obs = (c.c_double * 9)()
    try:
        for i, (gyro, accel, *values) in enumerate(samples, 2):
            now = max(gyro, accel)
            if (min(gyro, accel) < 0 or abs(gyro - accel) >= 2**31
                    or (previous and any(not 0 < t - last < 2**31
                                         for t, last in zip((gyro, accel), previous)))):
                raise ValueError(f"Expected increasing, unwrapped microseconds at line {i}")
            previous = (gyro, accel)
            if not obj:
                obj = lib.rig_sensor_create(now)
                if not obj:
                    raise MemoryError
            status = lib.rig_sensor_step(obj, now, gyro, accel, (c.c_float * 6)(*values), obs)
            # Never export stale angles during rejection or recalibration.
            yield (gyro, STATUS[status], *(tuple(obs) if status > 0 else ("",) * len(obs)))
        if not previous:
            raise ValueError("Empty sample stream")
    finally:
        if obj:
            lib.rig_free(obj)


def replay(path, output):
    counts = dict.fromkeys(STATUS.values(), 0)
    first = None
    # Use a private output directory per invocation and publish only complete CSVs.
    pending = output / "attitude.csv.partial"
    with pending.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(OUTPUT)
        for row in estimate(read_samples(path)):
            writer.writerow(row)
            counts[row[1]] += 1
            if row[1] == "ready" and first is None:
                first = row[0]
    pending.rename(output / "attitude.csv")
    return {"samples": sum(counts.values()), "states": counts, "first_ready_us": first}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo", action="store_true", help="generate a 5 s, 200 Hz synthetic sequence")
    source.add_argument("--input", type=Path, help="CSV with unwrapped timestamps in microseconds")
    parser.add_argument("--out", type=Path, required=True, help="new directory, never overwritten")
    args = parser.parse_args()
    try:
        if args.input and not args.input.is_file():
            raise ValueError("Input must be an existing CSV file")
        args.out.mkdir(parents=True, exist_ok=False)
        path = args.input
        if args.demo:
            path = args.out / "input.csv"
            with path.open("x", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(COLUMNS)
                writer.writerows(fixture())
        result = replay(path, args.out)
        result["source"] = "synthetic" if args.demo else "file"
        result["controller"] = "offline estimator only"
        summary = json.dumps(result, indent=2) + "\n"
        (args.out / "summary.json").write_text(summary, encoding="utf-8")
        print(summary, end="")
    except (OSError, csv.Error, ValueError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
