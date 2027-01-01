"""Host checks and a closed-loop optical simulation. Never opens a device."""
import math
import os
from pathlib import Path
import threading
import unittest
import subprocess
from tools.build_host import core, compile_c

ROOT = Path(__file__).resolve().parent


def simulate(exe, timeout=30):
    import cv2
    import numpy as np
    from vision.tracker import BlobTracker

    # A stationary target, a brief occlusion, then a second location.
    # Angles are small and projection is separable. This is an ideal fixture.
    tracker = BlobTracker()
    yaw, pitch = 0.0, 0.0
    fx, fy = 430.0, 440.0
    cx, cy = 160, 120
    errors: list[float | None] = []
    with subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          universal_newlines=True) as sim:
        if sim.stdin is None or sim.stdout is None:
            raise RuntimeError("Could not open plant pipes")
        # Bound the pipe read too. wait(timeout) covers only process shutdown.
        expired = threading.Event()

        def stop_plant():
            if sim.poll() is None:
                expired.set()
                sim.kill()

        watchdog = threading.Timer(timeout, stop_plant)
        watchdog.start()
        try:
            for frame_id in range(150):
                target = (9, -6) if frame_id < 75 else (-5, 4)
                u = cx + round(fx * math.tan(math.radians(target[0] - yaw)))
                v = cy - round(fy * math.tan(math.radians(target[1] - pitch)))
                img = np.zeros((240, 320, 3), dtype=np.uint8)
                hidden = 65 <= frame_id < 75
                if not hidden:
                    cv2.circle(img, (u, v), 12, (0, 0, 255), -1)
                m = tracker.update(img, frame_id / 25)
                if m.valid == hidden:
                    raise RuntimeError("Unexpected visibility in synthetic scene")
                dyaw = dpitch = 0.0
                if m.valid:
                    errors.append(math.hypot(m.raw_px[0] - cx, m.raw_px[1] - cy))
                    dyaw = math.degrees(math.atan2(m.filtered_px[0] - cx, fx))
                    dpitch = math.degrees(math.atan2(cy - m.filtered_px[1], fy))
                else:
                    errors.append(None)
                sim.stdin.write("%d %.8f %.8f\n" % (m.valid, dyaw, dpitch))
                sim.stdin.flush()
                reply = sim.stdout.readline()
                if expired.is_set():
                    raise TimeoutError("No timely response from the synthetic plant")
                if not reply:
                    raise RuntimeError("Synthetic plant ended before the last frame")
                yaw, pitch = map(float, reply.split())
                if not (math.isfinite(yaw) and math.isfinite(pitch)):
                    raise RuntimeError("Nonfinite feedback")
            sim.stdin.close()
            if sim.wait(timeout=5):
                raise RuntimeError("Synthetic plant exited unexpectedly")
        finally:
            watchdog.cancel()
            watchdog.join()
            if sim.poll() is None:
                sim.kill()
    for first, stop in [(0, 65), (75, 150)]:
        initial = errors[first]
        tail = [x for x in errors[stop-10:stop] if x is not None]
        if initial is None or initial < 20 or len(tail) != 10 or max(tail) > 3:
            raise RuntimeError("Closed-loop error did not converge")
        print("SIM ONLY: initial %.1f px, final 10 frames max %.1f px" %
              (initial, max(tail)))
    print("SIM ONLY: 150 synthetic frames with a 10-frame occlusion. No hardware tested.")


def main():
    os.chdir(ROOT)
    suffix = ".exe" if os.name == "nt" else ""
    suites = {
        "f32c": ["firmware/core/f32c.c"],
        "attitude": ["firmware/core/attitude.c"],
        "bmi088": ["firmware/board/bmi088.c"],
        "bmi088_spi": ["firmware/board/bmi088.c", "firmware/board/spi/imu_bus_spi.c"],
        "system": core(),
        "frame_safety": ["firmware/core/f32c.c", "firmware/core/bus.c", "firmware/core/wire.c"],
        "timing": core(),
    }
    for name, sources in suites.items():
        exe = ROOT/"build"/("test_" + name + suffix)
        compile_c(exe, [*sources, "tests/test_" + name + ".c"], ["-Ifirmware/board"])
        subprocess.run([str(exe)], check=True, timeout=20)
    plant = ROOT/"build"/("plant" + suffix)
    compile_c(plant, ["firmware/core/f32c.c", "firmware/core/attitude.c", "tests/plant.c"])
    simulate(str(plant))
    tests = unittest.TestSuite()
    for folder in ("vision", "tools", "tests"):
        modules = sorted((ROOT / folder).glob("test_*.py"))
        if not modules:
            raise RuntimeError(f"No tests found under {folder}")
        for module in modules:
            suite = unittest.TestLoader().loadTestsFromName(f"{folder}.{module.stem}")
            if not suite.countTestCases():
                raise RuntimeError(f"Empty test module: {module.name}")
            tests.addTests(suite)
    outcome = unittest.TextTestRunner(verbosity=2).run(tests)
    if outcome.skipped or outcome.expectedFailures or not outcome.wasSuccessful():
        raise SystemExit(1)
    print(f"PASS: {outcome.testsRun} Python tests, {len(suites)} C suites and 1 optical regression. No hardware.")


if __name__ == "__main__":
    main()
