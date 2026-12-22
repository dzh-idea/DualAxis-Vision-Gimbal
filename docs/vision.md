# Vision and camera registration

The [command-line client](../vision/__main__.py) has three image sources. It also supports UART-only sessions where the controller runs a joint profile.

| Source | Use | Serial access |
|---|---|---|
| `synthetic` | Deterministic marker motion with noise and an occlusion | Blocked |
| `video` | Replay every decodable frame from a file | Blocked |
| `camera` | Latest frame from a USB camera | Only with an explicit port |
| `none` | MCU status, control or a one-shot command | Requires an explicit port |

The default without a port is a 150-frame synthetic session. The default with a port is UART-only DRY_RUN. A video file cannot be paired with a physical UART. Headless OpenCV supports every offline example below. Interactive preview requires a GUI-enabled OpenCV installation and display.

## Test capture and replay

Run from the repository root. Choose unused output directories because each session creates a new directory and refuses to overwrite an earlier one.

```sh
python -m vision --source synthetic --color green --fast --frames 150 --save-video --out runs/green
python -m vision --source video --video runs/green/capture.avi --color green --fast --out runs/replay
```

The first command produces `session.json`, `vision.csv` and an MJPEG recording. The second runs detection on the recorded pixels. Without measured intrinsics and a registered axis map the video reports pixel offsets only. The `--fast` option removes pacing. Use the media timestamp for scene timing, since offline processing speed depends on the host.

The [capture worker](../vision/capture.py) retains one camera frame so slow processing can discard old observations. The [recorder](../vision/record.py) uses a bounded queue. Live sessions terminate on overflow. The vision CSV retains its source label even when separated from its metadata. Hardware sessions also log MCU telemetry and acknowledgement timing.

## From a marker to an angle

1. [The tracker](../vision/tracker.py) thresholds red or green in HSV, cleans the mask and evaluates connected components. Red spans both ends of the hue interval.
2. Initial acquisition favors a large, well-resolved component. If the runner-up has at least 90% of its area, the detector waits. During tracking, the score is normalized displacement plus 0.75 times the absolute log area ratio to the last accepted component. Lower scores win. Scores separated by less than 0.12 are ambiguous. In that case the tracker reports a missing observation and preserves its last accepted state until expiry. The default area threshold is 250 px², the association gate is 65 px and association memory lasts 0.25 s. The quality score combines area and aspect ratio.
3. A first-order filter with a 45 ms time constant smooths accepted positions. Missing frames produce no extrapolated target. The raw center remains available for error analysis.
4. [Projection](../vision/pipeline.py) undistorts the intended aim and marker center. With normalized coordinates `x` right and `y` down, the local angles are `atan(x)` and `atan2(-y, sqrt(1+x²))`. The registered 2×2 matrix maps the difference to yaw and pitch in degrees.
5. Nonfinite projections, corrections beyond ±60°, duplicate observations, low quality and images older than 120 ms cannot command a new correction. The [link](../vision/link.py) checks age again at transmission.

## Calibrate on the actual assembly

The [example camera file](../config/camera.example.json) is deliberately uncalibrated. Keep measured files under `calib/`. Use `python -m vision.calibrate intrinsics --help` and `python -m vision.calibrate axes --help` to inspect the required inputs.

- For intrinsics, collect at least eight distinct checkerboard views at the operating resolution. Supply the inner-corner count and measured square size in millimeters. Check the per-view residuals and repeat poorly distributed views.
- For axis registration, observe one fixed distant marker at the reference pose and after separate small yaw and pitch changes, returning to the same reference between measurements. Supply signed measured rotations in the range 0.2° to 10° in magnitude. The solver rejects collinear or poorly conditioned observations.
- Validate the mapping with independent marker offsets in both directions. An axis map is local to this camera orientation, resolution and mounting geometry.

For a Raspberry Pi, confirm the USB camera backend, requested resolution and actual frame timing before connecting the MCU. A TRACK request requires live capture, measured registration, a fresh target, a dedicated serial port and explicit motion authorization. The shipped [hardware configuration](../config/hardware.h) still blocks movement. Review the [bench requirements](board.md) independently.
