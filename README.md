# Dual-Axis Vision Tracking and Inertial Stabilization Gimbal

I built this gimbal to keep a camera pointed at a target as its base moves. A Raspberry Pi 4B locates a red or green marker in OpenCV. An STM32G474RE combines those observations with a BMI088 IMU and commands two brushless motor drives. I implemented the STM32 attitude loop and the UART interface. Each F32C drive runs its own field-oriented motor control (FOC). The application stops following a stale target.

![Simulated marker loss and recovery with measured pixel error and modeled camera attitude](docs/images/tracking.gif)

*Closed-loop simulation.* The marker disappears for seven camera frames. After it returns on the opposite side of center, the two axes steer back toward it. The trace covers eight seconds at 25 fps, with an image-plane RMSE of 11.75 px over 193 measured centers. [Inspect the full trace](docs/images/vision.svg).

**Run it without hardware.** The camera demo needs Python 3.10 or newer. With GCC or Clang, you can close the loop through the same C controller compiled for the STM32. The host tests, simulated serial link and ARM build have been checked. The current board configuration blocks motor enable and motion.

## Try the camera pipeline

Clone the repository and create a fresh environment. On Linux, use `python3 -m venv .venv` if your system has no `python` command.

```sh
git clone https://github.com/dzh-idea/DualAxis-Vision-Gimbal.git
cd DualAxis-Vision-Gimbal
python -m venv .venv
```

Activate it with `. .venv/bin/activate` on Linux or `.\.venv\Scripts\Activate.ps1` in Windows PowerShell. If PowerShell restricts activation, replace `python` below with `.\.venv\Scripts\python.exe`. Install the dependencies and run the detector.

```sh
python -m pip install -r requirements.txt
python -m vision --source synthetic --fast --frames 150
```

Look for `Processed 150 frames` and a new directory under `runs/`. Inspect `vision.csv` to see the marker disappear for ten frames. This example tests image processing only. To see camera error drive the simulated motors, run

```sh
python -m tools.experiments vision
```

With a native C11 compiler this produces `runs/experiments/vision.csv` using a virtual camera and a simplified motor model. To regenerate the animation, install Pillow 10.1+ and run `python -m tools.tracking_gif runs/experiments/vision.csv runs/tracking.gif`. Choose a new GIF path on each run.

## How the loops fit together

![Camera, Raspberry Pi, STM32 attitude loop, BMI088 feedback, safety interlocks and paired F32C motor drives](docs/images/architecture.svg)

The Pi sends a line-of-sight correction for each accepted frame. A marker observed on the left can already be near the center when the packet arrives. I keep a short attitude history on the STM32 so the controller can apply that correction at the estimated capture time. The firmware pairs BMI088 readings at a nominal 200 Hz, updates the attitude loop at 100 Hz and sends position setpoints to the two drives. Encoder feedback distinguishes multi-turn joint position from camera direction.

In a [delay experiment](docs/experiments.md#delayed-observations-and-gyro-bias) with a moving base, compensating for 80 ms of delay reduced simulated pointing RMSE from 2.32° to 1.89°. At 100 ms, observations expired between updates and the error rose to 4.81°. The 120 ms freshness limit still applies.

| Start here | What to inspect |
|---|---|
| [Vision and calibration](docs/vision.md) | Marker selection, camera intrinsics and axis registration |
| [Serial protocols](protocol/README.md) | Frame layouts, CRC, XOR and session timing |
| [Controller](docs/control.md) | Quaternion fusion, axis limits, state transitions and fault handling |
| [Board integration](docs/board.md) | Pin assignments, startup, linker layout and commissioning checks |
| [IMU interfaces](docs/imu-interfaces.md) | Default I²C acquisition and a separately tested SPI transport |
| [Experiments](docs/experiments.md) | Metrics, CSV replay and the limits of each test |

## Prototype measurements

I designed and assembled the mechanism, routed the slip-ring wiring for continuous rotation on both axes, and integrated the vision, sensing and motor interfaces. These **separate hardware trials** took place during development from August to October 2026.

| Trial | Result |
|---|---|
| Visual tracking | 20–25 fps with image-plane RMSE ≤ 15 px |
| Two-row scan | ±120° yaw and ±25° pitch in 7.1 s |
| Base yaw disturbance | Line-of-sight error fell from 15° open loop to ≤ 3° with inertial stabilization |
| Continuous operation | Approximately 20 minutes across 416 waypoints |

<table>
<tr>
<td width="24%"><img src="docs/images/prototype-bench.jpg" alt="Early gimbal assembly with controller board and a printed angular scale"></td>
<td width="76%"><img src="docs/images/steps.svg" alt="Ten recorded yaw and pitch snapshots during a separate one-degree step test"></td>
</tr>
</table>

The early assembly photo and the [ten recorded snapshots](examples/bench-steps.csv) document a separate stage of development. The plot shows a 1° change and return on each axis. At these ten instants the yaw and pitch RMSE values were 0.200° and 0.230°. The sparse record cannot establish settling time or verify the separate performance figures above. The current firmware still needs its own hardware commissioning.

## Reproduce the software checks

With a native C11 compiler on `PATH`, run the following from the activated environment. Windows requires a MinGW-w64 toolchain for these host tests.

```sh
python verify.py
python -m tools.experiments all
python -m tools.bench
python -m tools.disturbance
python -m tools.imu_replay --demo --out runs/imu
python -m tools.imu_replay --input runs/imu/input.csv --out runs/replay
```

`verify.py` compiles seven C suites, runs 109 Python tests and checks an optical feedback loop. The experiment runner saves CSV, JSON and SVG files under `runs/experiments/`. The bench plot uses only the recorded CSV. The delay and bias experiment prints JSON and uses virtual time. Linux users can also run `python -m tests.pty_link` to exercise pySerial on a private pseudo-terminal.

The [IMU replay](docs/experiments.md#body-frame-imu-replay) passes 1,000 synthetic samples through the C estimator. The [CI workflow](.github/workflows/offline.yml) covers the host, Linux serial loopback and uncommissioned ARM build.

To rebuild the STM32 firmware, install GNU Make and Arm GNU Toolchain with newlib-nano, then run `python firmware/build.py`. On Windows x64, `python firmware/build.py --windows-gcc` can install the pinned compiler in the local build cache. The build checks the ARM image and interrupt vectors. It has no flashing step.

The camera worker owns the video handle until the driver finishes reading. A close timeout or a release failure ends verification with an error. A frame arriving after shutdown is discarded. The ARM builder checks the dependency manifest before staging files, then verifies the copies as well.

The [serial regression tests](tests/test_frame_safety.c) exercise overlapping STOP frames and motor replies on the host. A command can still decode before an overlapping STOP. The motor bus waits for 1 ms of silence before accepting a reply, but a corrupt or delayed reply can still look valid. Review the [receiver limits](protocol/README.md#receiver-boundaries) before bench testing. Drive timing and physical stopping still require independent checks.

## Source and terms

The [third-party notices](THIRD_PARTY_NOTICES.md) identify the original embedded dependencies, their licenses and the separate motor firmware. No project-wide license has been granted.
