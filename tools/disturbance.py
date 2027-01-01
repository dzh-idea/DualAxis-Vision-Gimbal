"""Closed-loop delay and bias experiments. Uses a mock motor bus and virtual time."""
from collections import deque
import json
import math

from tests.rig import Mode, Rig
from tools.imu_replay import estimate


def rms(samples):
    return math.sqrt(math.fsum(x * x for x in samples) / len(samples))


def delayed_target(delay_ms, phase=0.0, steps=1200):
    """Fixed optical target, sinusoidal base and 25 Hz angular observations.

    The measured quantity is pointing error in degrees. Reporting the actual
    line of sight avoids confusing it with the delayed sensor measurement.
    """
    if (not isinstance(delay_ms, int) or delay_ms % 5 or not 0 <= delay_ms <= 120
            or not isinstance(steps, int) or steps < 401 or not math.isfinite(phase)):
        raise ValueError("Expected 0 to 120 ms in 5 ms increments and a valid time window")
    pending: deque[tuple[int, int, float, float]] = deque()
    yerr, perr = [], []
    with Rig() as rig:
        rig.start(Mode.TRACK)
        rig.step(40)
        frame = 0
        for step in range(steps):
            t = .005 * step
            base = 6 * (math.sin(math.tau * .7 * t + phase) - math.sin(phase))
            s = rig.step(5, base)
            if s["fault"]:
                raise RuntimeError(f"tracking fault {s['fault']} at step {step}")
            dyaw = 4.0 - s["truth_yaw_deg"]
            dpitch = -2.0 - s["truth_pitch_deg"]
            if step % 8 == 0:
                frame += 1
                pending.append((rig.now, frame, dyaw, dpitch))
            if pending and rig.now - pending[0][0] >= delay_ms:
                capture, number, y, p = pending.popleft()
                rig.target(number, y, p, age_ms=rig.now - capture)
            # Predeclare a two-second acquisition interval for all delays.
            if step >= 400:
                yerr.append(dyaw)
                perr.append(dpitch)
    radial = [math.hypot(y, p) for y, p in zip(yerr, perr)]
    return dict(ms=delay_ms, phase_rad=phase, n=len(yerr), yaw_rms_deg=rms(yerr),
                pitch_rms_deg=rms(perr), max_deg=max(radial), radial_rms_deg=rms(radial))


def bias_step(rate=.1, seconds=60):
    """Residual gyro offset on both axes after the initial alignment."""
    if not math.isfinite(rate) or not isinstance(seconds, int) or seconds <= 0:
        raise ValueError("Invalid rate or duration")

    def samples():
        for i in range(400 + 200 * seconds):
            time = 5000 * (i + 1)
            b = 0. if i < 400 else rate
            yield time, time, 0., 0., -1., 0., b, b

    yaw, pitch = [], []
    for i, row in enumerate(estimate(samples())):
        if i >= 400:
            if row[1] != "ready":
                raise RuntimeError(f"unexpected estimator state {row[1]}")
            yaw.append(row[2])
            pitch.append(row[3])
    return dict(seconds=seconds, injected_dps=rate, yaw_end_deg=yaw[-1],
                pitch_end_deg=pitch[-1], pitch_rms_deg=rms(pitch),
                tail_pitch_rms_deg=rms(pitch[-200:]))


if __name__ == "__main__":
    print(json.dumps({"source": "simulation", "period_ms": 5,
                      "delay": [delayed_target(t) for t in (0, 20, 40, 60, 80, 100)],
                      "bias": [bias_step(r) for r in (-.1, .1)]}, indent=2, allow_nan=False))
