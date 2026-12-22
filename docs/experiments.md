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

Run `python -m tools.bench` to regenerate `runs/bench/steps.svg` and calculate unweighted residuals at the ten recorded instants. Yaw RMSE was 0.200° and peak absolute error 0.5°. Pitch RMSE was 0.230° and peak absolute error 0.6°. Each residual is the IMU estimate minus the setpoint in degrees. Markers represent logged values at their own timestamps. The data do not establish the exact command times, simultaneous axis updates, continuous tracking error, overshoot or settling time. The original full serial session is outside this repository.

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

## Delayed observations and gyro bias

Run `python -m tools.disturbance` in the activated environment to print the [experiment results](../tools/disturbance.py) as JSON. The program runs the same firmware control core, sensor fusion and packet parser as the other host experiments. It substitutes ideal angular measurements for image processing to isolate transport delay. The 25 Hz marker stays fixed at +4° yaw and −2° pitch. The base moves through a sinusoid of amplitude 6° at 0.7 Hz. Each six-second run uses a 5 ms plant step and excludes the first two seconds for acquisition. The combined error is the Euclidean norm of yaw and pitch residuals against plant truth. Each RMS value uses 800 samples.

| Image age (ms) | Previous RMSE (°) | Current RMSE (°) | Current peak (°) |
| ---: | ---: | ---: | ---: |
| 0 | 1.885 | 1.885 | 2.633 |
| 20 | 1.978 | 1.886 | 2.638 |
| 40 | 2.076 | 1.886 | 2.633 |
| 60 | 2.189 | 1.886 | 2.633 |
| 80 | 2.320 | 1.886 | 2.633 |
| 100 | 4.898 | 4.812 | 8.665 |

The previous version added a delayed observation to the attitude at receipt. The current version reconstructs the estimated pose at exposure. At 100 ms the observation has only 20 ms left before expiry, less than a full camera period. The controller holds its command between valid observations. Reducing pipeline latency is essential in this regime. The [regression tests](../tests/test_disturbance.py) also vary the starting phase and reject reordered exposures.

For the bias experiment, the simulated IMU stays level. After calibration, both the pitch-rate and vertical gyro channels receive a constant ±0.1°/s offset for 60 s. The RMS pitch error during the last second fell from 0.06250° to 0.00071°. The yaw estimate still accumulated about 6° of error in either direction. A six-axis IMU lacks an absolute heading reference. This controlled offset test does not characterize temperature sensitivity.

To reproduce the earlier results on a POSIX system with a full Git history, compile the same experiment against a separate export of the previous controller. Use an empty destination.

```sh
mkdir -p build/previous
git archive 8e244798bcb8 | tar -x -C build/previous
cp tools/disturbance.py build/previous/tools/
(cd build/previous && python -m tools.disturbance)
```

## Timing and recovery

The [C timing fixture](../tests/test_timing.c) drives both scan directions with alternating intervals of `10 + j` and `10 − j` ms. It tests all integer values of `j` from zero to five with immediate quantized encoder feedback. All twelve runs reached all four corners. Total time including prepositioning rose from 9.210 s at zero jitter to 9.695 s at 5 ms jitter. Peak quantized increments were 1.4° in yaw and 1.1° in pitch across all runs. These figures describe a synchronous encoder fixture. The independent serial-bus simulation above includes transmission and turnaround.

A separate test crosses the 32-bit timer rollover during a delayed observation. Others inject an encoder reply after STOP, a sensor outage alongside link corruption, stale commands and a missing heartbeat. The controller must keep the first fault, reject premature restart and require a new arming sequence after recovery. The active control deadline remains 15 ms.
