# DualAxis Vision Gimbal

[中文说明](README.zh-CN.md) · [Protocol](protocol/README.md) · [Test results](docs/validation.md) · [Experiment data](docs/results/summary.json)

A Raspberry Pi 4B tracks a red or green marker. An STM32G474RE combines 200 Hz BMI088 measurements with encoder feedback to steer two WHEELTEC F32C drives at 100 Hz. Slip rings carry wiring across the yaw and pitch joints for continuous rotation.

**Start without hardware.** The simulator runs the same C control and protocol code as the firmware. The [hardware profile](config/hardware.h) keeps motor enable and motion locked. Tracking accuracy and endurance on the physical gimbal remain unverified.

![Raw center error over 200 synthetic frames, with a brief occlusion and a target change](docs/results/vision.svg)

The marker disappears for seven frames. When it reappears, the camera model has a 74 px error. Over the final ten frames, the error stays below 1.5 px. Each valid image updates the reference once. The faster attitude loop continues between images.

## Reproduce the experiments

Use Python 3.10+ and a native C11 compiler such as GCC. Run the commands from the repository root.

```bash
git clone https://github.com/dzh-idea/DualAxis-Vision-Gimbal.git
cd DualAxis-Vision-Gimbal
```

**Linux or Raspberry Pi OS**

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
sh test.sh
.venv/bin/python -m tools.experiments all
```

**Windows PowerShell with MinGW-w64 GCC on PATH**

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -B verify.py
.\.venv\Scripts\python.exe -m tools.experiments all
```

The test runner checks four native C suites, 57 Python cases and a 150-frame optical regression with a ten-frame occlusion. The separate experiments below write CSV samples, JSON metrics and SVG plots to `runs/experiments/`. Replace `all` with the experiment name to run one case.

| Experiment | Recorded simulation | Measurement |
|---|---|---|
| [vision](docs/results/vision.svg) | 11.75 px RMSE at a virtual 25 fps | 193 raw centers in 200 synthetic frames, 0.28 s to reacquire |
| [scan](docs/results/scan.svg) | 7.10 s programmed, 7.04 s to final feedback confirmation | Two 240° sweeps separated by a 50° pitch change. Prepositioning took another 2.12 s |
| [yaw](docs/results/yaw.svg) | Peak error fell from 13.50° to 1.04° | Identical 8 s base disturbance with and without attitude feedback |
| [endurance](docs/results/endurance.svg) | 416/416 waypoints settled in 1,200 virtual seconds | Original waypoint order with substitute timings. No physical thermal test |

For a host-clock run, use `python -m tools.paced` inside the environment. A [recorded 200-frame run](docs/results/paced.json) at a requested 24 fps measured 24.03 fps and 11.72 px RMSE. This measures the synthetic pipeline on a desktop. Camera exposure, Raspberry Pi throughput and physical UART latency require separate measurements.

## Architecture

| Component | Responsibility |
|---|---|
| [Pi vision](vision/__main__.py) | Latest-frame camera capture, headless video replay, synthetic scenes, red/green HSV detection, calibration, quality gates and session logging |
| [MCU application](firmware/main.c) | Dedicated Pi UART, motor UART, ST-LINK telemetry, I²C, interrupt buffers, TIM2 and independent watchdog |
| [Control core](firmware/core/gimbal.c) | Quaternion fusion of 200 Hz BMI088 samples, local attitude feedback, multi-turn trajectories and latched faults |
| [F32C bus](firmware/core/bus.c) | Serialized queries, validated feedback, volatile setup and paired position commands |
| [Simulation](tests/rig.c) | The same portable C control and protocol sources coupled to a rate-limited motor model and synthetic inertial measurements |

## Firmware

Install GNU Make, curl, GNU Arm Embedded GCC and newlib-nano. On Windows x64 the build helper can fetch an isolated, pinned cross-compiler. These commands fetch, build and inspect files without flashing a controller. Choose the command for your toolchain.

```sh
python firmware/build.py --fetch                 # installed Arm toolchain
python firmware/build.py --fetch --windows-gcc   # Windows x64 alternative
```

The build verifies 23 pinned LL/CMSIS files including startup assembly and licenses. It produces `firmware/build/arm/gimbal.elf`, `gimbal.map` and `gimbal.bin`, and checks the vector table, entry point and memory boundaries. Rebuild offline with the same cache via `python firmware/build.py`.

## Bench boundary

The supplied [hardware settings](config/hardware.h) block motor activation. F32C angle queries are read-only. A commissioned system requires a verified board revision, wiring, motor IDs, current-position behavior on enable, axis signs, camera calibration, IMU mounting and conservative per-axis limits. Always provide independent power isolation and support the payload. The six-axis IMU supplies short-term relative yaw only.

See the [board and dependency notes](docs/board.md), [calibration guide](docs/vision.md), [control modes](docs/control.md) and [experiment definitions](docs/experiments.md). Source acknowledgments are in [NOTICE.md](NOTICE.md).

This repository is public for review. No open-source license is granted for the original project code.
