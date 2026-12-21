# Experiments and evidence

The historical bench samples, original prototype results and software experiments answer different questions. Only the short step test has measured rows in this repository. The four simulation traces below are generated from the current code.

## Recorded two-axis step test

![Recorded yaw and pitch setpoints and IMU estimates during a one-degree step and return](images/steps.svg)

On October 30, 2026, the early prototype received separate yaw and pitch updates while both axes were active. Each target increased by 1° and later returned to its initial value. The [recorded extract](../examples/bench-steps.csv) contains ten snapshots spanning 7.681 s. The largest gap is 1.017 s.

| Original field | Meaning | Unit |
|---|---|---|
| `t_ms` | Controller timestamp | ms |
| `TY`, `TP` | Yaw and pitch setpoints | 0.1° |
| `BY`, `BP` | IMU estimates of yaw and pitch | 0.1° |

Run `python -m tools.bench` to regenerate `runs/bench/steps.svg`. Markers represent logged values at their own timestamps. The data do not establish the exact command times, simultaneous axis updates, continuous tracking error, overshoot or settling time. The original full serial session is outside this repository.

## Four independent software experiments

```sh
python -m tools.experiments all
```

The [rig](../tests/rig.c) compiles the firmware core into a native shared library and exchanges actual serialized packets with Python. A rate-limited motor model generates encoder replies. Synthetic inertial readings enter the fusion and control code. The model omits load-dependent dynamics, electrical noise and the internal FOC implementation.

| Experiment | Conditions | Reference run |
|---|---|---|
| [Visual tracking](images/vision.svg) | 640 × 480, 25 fps virtual clock, 3 ms modeled image delay, 200 frames | 193 detected centers, 11.75 px RMSE, 0.28 s to reacquire |
| [Two-row scan](images/scan.svg) | 10 ms observation interval, 0.5° endpoint tolerance, 100 ms dwell | 2.12 s prepositioning, 7.10 s program, four confirmed corners |
| [Base yaw disturbance](images/yaw.svg) | Two matched 8 s trials, 1,601 samples each | Peak line-of-sight error of 13.50° open loop and 1.04° closed loop |
| [Endurance](images/endurance.svg) | 40 ms telemetry samples, 416 waypoints, substitute timing | 416 confirmed arrivals over 1,200 s of virtual time after prepositioning |

![Simulated yaw disturbance, open loop and with inertial stabilization](images/yaw.svg)

The yaw experiment observes the camera direction from the plant independently of the estimator. Its peak input differs from the historical 15° base-disturbance test. The endurance simulation reconstructs the corner order with evenly distributed handoff times because the original 416 timestamps are unavailable.

For a host-clock benchmark, run `python -m tools.paced`. It schedules 200 synthetic frames at 24 fps and records observed host timing in `runs/paced/`. It cannot measure Raspberry Pi, USB camera or physical UART latency.

### Reference paths

```sh
python -m tools.profiles budget
python -m tools.profiles scan --durations 3.1 0.9 3.1
python -m tools.profiles endurance --upper-first
```

The budget checks cubic speed and acceleration, travel, discrete step limits and the motor rpm ceiling. The controller schedules 2.96 s, 0.88 s and 2.96 s of motion with a 0.10 s dwell at the end of each leg. Prepositioning and delayed feedback can lengthen total execution.

The second command emits the alternate interpolation-only plan with 711 samples over 7.1 s, excluding dwells. The final command exports an upper-left-first endurance example. Omit `--upper-first` for the controller's lower-left-first order. These commands output references only. They cannot transmit to a motor.

## Recompute a result from saved rows

After the simulation, try

```sh
python -m tools.experiments vision --input runs/experiments/vision.csv
python -m tools.experiments scan --input runs/experiments/scan.csv
python -m tools.experiments yaw --input runs/experiments/yaw.csv
python -m tools.experiments endurance --input runs/experiments/endurance.csv
```

The [analyzer](../tools/experiments.py) accepts CSV, a JSON array or JSON Lines. It writes replay outputs under `runs/analysis/` and retains the input source when available. Keep the corresponding session metadata and link log beside the measurements. Offline labels prevent known simulations and videos from being presented as hardware measurements. A manually supplied origin cannot authenticate an unknown file.

[Metrics](../tools/metrics.py) use the following rules.

- Image error is the Euclidean distance from each observed raw centroid to the aim point. RMSE includes detected centers even when the controller rejects the image. Missing centers are reported separately and never replaced by zero. Processed fps uses the first and last completion timestamps of unique frames.
- A yaw comparison needs matching timestamps, base motion and initial orientation for both trials. Provide `t_s`, `compensation` (0 or 1), `base_yaw_deg` and independently measured `external_yaw_deg`.
- Scan and endurance require fresh feedback from both axes, consistent session state and advancing counters. A frozen encoder sample cannot extend the settling interval. Board telemetry is nominally 25 Hz, so phase transitions have sampling uncertainty.
- For an independent recorded schedule, provide `--schedule` with 416 rows of `time_s,yaw_deg,pitch_deg` beginning at zero. Schedule import affects analysis only.

## Body-frame IMU replay

`python -m tools.imu_replay --demo --out runs/imu` creates a five-second, 200 Hz input, estimates attitude through the [production sensor path](../firmware/core/gimbal.c) and writes `attitude.csv` and `summary.json`. Each run needs a new output directory. To process an existing log, use `--input your-log.csv` in place of `--demo`. Supply this header in order.

```csv
gyro_us,accel_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps
```

Use calibrated units in the forward, right, down frame. Specific force at rest is approximately (0, 0, −1) g. Both timestamps are strictly increasing, unwrapped microseconds from the same clock. The replay uses the later timestamp as arrival time and converts the two timestamps to the firmware's 32-bit timer. It omits unknown transport delay. Duplicate, reversed or non-finite data abort the import. Sensor rejections leave the angle and quaternion columns empty. A new 400-sample stationary interval is required after a rejection. A singular attitude is marked separately.

This fixture has a 2 s stationary interval with a constant gyro bias, a 30° yaw rotation and a 15° pitch rotation. The last estimate was 30.000° yaw and 15.012° pitch. A CSV replay produced the same rows as the generated sequence. The [tests](../tools/test_imu_replay.py) also cover timer wrap, excessive skew, gaps and saturation. The replay exercises estimation only. Motor-bus commands and the feedback loop are tested separately with the digital plant.
