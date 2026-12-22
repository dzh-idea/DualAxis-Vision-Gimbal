# Attitude, joint coordinates and motion limits

## Two coordinate systems

The camera body frame points forward, right and down. Positive yaw looks right and positive pitch looks up. The row-major `mount` matrix maps BMI088 vectors into this frame. It must be orthonormal with determinant +1. With a level stationary payload, specific force should be close to [0, 0, −1] g.

Each encoder reports a signed multi-turn angle in 0.1° increments. The STM32 records both initial readings at arming and applies `sign` to the change from each datum. The simulation reverses the pitch encoder deliberately. A full joint revolution returns the camera to its original direction while the encoder retains the turn.

[Attitude fusion](../firmware/core/fusion.c) estimates gyro bias from 400 consecutive stationary samples. Acceleration must stay within 0.04 g of 1 g and angular speed within 1.5°/s. The combined sample standard deviation of the three gyro channels must stay below or equal to 0.2°/s. The dispersion check rejects oscillation even when the average rate is zero. A slow continuous rotation can still bias this estimate. The estimator integrates a normalized quaternion using actual gyro intervals. Gravity corrects tilt when the acceleration magnitude is within 0.1 g of 1 g. A bounded integral correction can also reduce tilt drift. After two seconds with residual rate below 0.5°/s, gravity magnitude error below 0.015 g and gravity cross-product magnitude below 0.006, the estimator integrates that cross product with gain 0.12 s⁻². It limits the correction vector to 0.25°/s. Motion freezes adaptation. Recalibration clears it. These are software parameters. Sustained linear acceleration can look like tilt. Absolute yaw remains unobservable with a six-axis IMU and can drift.

## Controller and drive interface

[The outer loop](../firmware/core/attitude.c) computes a rate demand in degrees per second for each axis.

```text
error = shortest angular difference between the target and measured attitude
rate  = motor_per_imu × (kp × error + integral − kd × measured gyro rate)
```

The integrator has a fixed bound and stops accumulating when it would push saturation further. Rate change, speed, per-step travel and absolute travel constrain the next position. Both axes must pass validation before either setpoint is committed. The firmware checks the **quantized** step against the last position pair that actually reached the bus scheduler.

In tracking mode a valid image produces a single new attitude target. The firmware subtracts the reported image age and the estimated added transport delay from the local clock, then interpolates unwrapped yaw and pitch between the bracketing gyro observations. A 64-sample history covers the 120 ms age limit even at 2 ms intervals. A capture after the newest observation uses that pose without prediction. A frame before mode entry, before the previous accepted exposure or outside the usable history cannot move the target. A missing or expired measurement freezes the current command and clears the integrator and rate state. Local attitude control is inhibited at absolute pitch ≥ 70° or absolute roll ≥ 60°. Multi-turn joint profiles use encoder position through these orientations.

The F32C modules perform the inner motor control. On the [motor bus](../protocol/README.md), two 9-byte position commands and two 6-byte queries with 9-byte replies use 48 bytes per cycle. At 115200 baud and 8N1 this takes about 4.17 ms on the wire. Four 1 ms quiet intervals leave roughly 1.83 ms of a 10 ms period for turnaround, processing and queuing. Measure the actual pair and feedback rates independently of the scheduled control rate.

## States

| ID | State | Behavior |
|---:|---|---|
| 0 | DISARMED | No motion, periodic position queries |
| 1 | DRY_RUN | Protocol and sensor observations only |
| 2 | HOLD | Maintain the line of sight at entry |
| 3 | TRACK | Follow fresh camera corrections |
| 4 | SCAN | Preposition, upper row, pitch transition, lower row |
| 5 | ENDURANCE | Preposition and traverse 416 scheduled waypoints |
| 6 | FAULT | Latch the first failure and request drive disable if active |
| 7 | ROTATE | Command a single full turn on both axes in 8 s, then hold |

The [motion generator](../firmware/core/motion.c) interpolates along a cubic, `3u² − 2u³`. Each control interval advances both axes by the same fraction of the path. The maximum derivative over the next interval limits that fraction so the largest increment leaves 0.1° for quantization. Longer sampling intervals can stretch a leg. Arrival checks still use elapsed wall time, and an active cycle above 15 ms still faults. Telemetry phase 0 covers setup or prepositioning, 1–3 cover scan legs, 4 signals completion, 5 indicates endurance motion and 6 marks an arrival timeout. The Pi requests STOP when the session closes.

Motion requires a commissioned board profile, valid mounting and limits, fresh feedback on both axes, a ready IMU and a valid session ticket. The default build rejects all five motion states. STOP clears pending motion. After an active stop both old encoder readings are invalidated. A reply to an outstanding pre-stop query cannot qualify for a new arming request. Both axes must report again. CLEAR releases a fault into DISARMED after the disable sequence. Neither command resumes an earlier target.

## Fault codes

| Code | Cause |
|---:|---|
| 0 | No fault |
| 1 | Heartbeat missing for more than 300 ms |
| 2 | Invalid IMU data or age above 16 ms |
| 3 | Missing encoder feedback or age above 40 ms |
| 4 | Control interval above 15 ms |
| 5 | Invalid controller step |
| 6 | No valid tracking observation for more than 600 ms |
| 7 | Travel, following error or actual step outside limits |
| 8 | Waypoint arrival more than 1 s late |
| 9 | UART or acknowledgement queue failure |
| 10 | Local attitude singularity guard |
| 11 | Invalid or out-of-range target |
| 12 | No motor command pair progress for more than 60 ms |

The [firmware state machine](../firmware/core/gimbal.c) checks deadlines both when receiving a packet and during the periodic control step. A late heartbeat or target cannot clear an expired interval. See the [board integration guide](board.md) for physical safeguards.

If the transmit queue refuses the first axis, the last accepted pair remains the slew reference. After the yaw packet is accepted, the corresponding pitch command stays latched across retries. A newer command waits for the next pair. A skewed or rejected IMU sample clears the arming interlock immediately, even if the next control tick is still pending. See the [system regressions](../tests/test_system.c).
