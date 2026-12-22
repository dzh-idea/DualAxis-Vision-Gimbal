# BMI088 acquisition over I²C and SPI

The [G474RE build](board.md) uses I²C1 for the camera-side IMU. The optional
[four-wire SPI adapter](../firmware/board/spi/imu_bus_spi.c) lets a different
board reuse the [same register driver](../firmware/board/bmi088.c). It has a
host test port and no assigned STM32 pins. The [Makefile](../firmware/Makefile)
builds the I²C implementation by default.

## Sensor connections

| Interface | Selection and data paths | Checks on the actual board |
|---|---|---|
| [I²C1](../firmware/board/imu_bus.c) | PB8 SCL and PB9 SDA, AF4. PS high selects I²C for the gyro. Keep CSB1 high for the accelerometer. | Verify pull-ups, PB8 boot configuration and rise times. Check the two address straps against [board_config.h](../firmware/board/board_config.h). The seven-bit addresses are `0x19` and `0x69`, with alternatives `0x18` and `0x68`. |
| Optional four-wire SPI | PS low selects SPI for the gyro. SCK and SDI fan out to both dies. CSB1 selects acceleration and CSB2 selects angular rate. Both selects idle high. | Confirm the module exposes both selects. Check SDO1 and SDO2 routing and the inactive output state before sharing a return line. Confirm logic levels, grounding and power sequencing. |

This SPI arrangement uses a logical star with independent chip selects. Only
one die may drive the receive path at a time. The [Bosch connection diagrams](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=53)
describe the sensor package. Check the module schematic for fixed straps or
level translators. There is no verified SPI board layout or CubeMX configuration
for this port.

## Register configuration

[Initialization](../firmware/board/bmi088.c) waits 40 ms for power-up, checks
both chip IDs and reads back each setting after its delay. The table uses
hexadecimal bytes and follows the [accelerometer](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=26)
and [gyroscope](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=39) register maps in Bosch
BST-BMI088-DS000-19.

| Die | Registers and values | Interpretation |
|---|---|---|
| Both | `00` reads `1E` on ACC and `0F` on GYR | Reject unexpected identities |
| ACC | `7D ← 04`, wait 10 ms, `7C ← 00`, wait 30 ms | Enable sampling and enter active mode |
| ACC | `40 ← A9`, `41 ← 01` | Normal filtering, 200 Hz, ±6 g |
| GYR | `11 ← 00`, wait 40 ms, `0F ← 03`, `10 ← 04` | Normal mode, ±250°/s, 200 Hz with 23 Hz bandwidth. Read back the low three bandwidth bits because bit 7 is read-only. |
| GYR | `34 ← 00`, `3D ← 00`, `3E ← 40` | Disable external tagging and select untagged XYZ FIFO frames |

The remaining writes have 2 ms delays. The driver checks ACC error bits
using mask `0x1D` at `0x02` and discards an old acceleration burst after setup.
During acquisition it checks one of 13 entries every 50 ms when idle. A
readback mismatch stops sampling until reinitialization.

## From register bytes to a sample

The foreground loop alternates status polls at least 200 µs apart. ACC
status bit 7 at `0x03` indicates fresh acceleration. For the gyro, the driver
reads FIFO status `0x0E` to avoid missing a short data-ready pulse. A depth
of zero means wait. Exactly one frame triggers a six-byte burst at `0x3F`.
Backlog or overrun clears both pending samples and requests a FIFO flush.
A [partial gyro FIFO read](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=43) can discard bytes from a frame.

Each axis is a signed little-endian 16-bit integer. The driver rejects
−32768 and +32767 as potential saturation. It converts an ACC count using
`raw × 6 / 32768` g and a GYR count using `raw × 250 / 32768` °/s. For
example, the bytes `00 40` give +3 g on ACC and `00 C0` give −125°/s on GYR.

TIM2 timestamps record when software observed readiness. They include
polling uncertainty. Each pair must have at most 3 ms skew and 4 ms age,
and successive readings of the same die must be at least 2.5 ms apart.
The missed-pair estimate uses the larger of the two inter-sample intervals,
rounded to the nearest 5 ms period, less one. Thus a 10 ms gap on either
or both channels adds one. This estimate cannot establish the exact number
of conversions lost. The configured 200 Hz rate still needs a timing trace
from the board.

### Bias and temperature

[Fusion](../firmware/core/fusion.c) averages 400 consecutive quiet samples
with acceleration magnitude within 0.04 g of 1 g and angular speed at most
1.5°/s. The sample dispersion check and [bounded tilt correction](control.md)
reduce the effect of oscillating startup samples and residual tilt drift.
Gravity constrains tilt but
cannot distinguish a steady yaw bias from slow yaw motion. A residual
0.1°/s about the vertical integrates to 6° in one minute.

The driver does not sample temperature or compensate thermal drift. For
future characterization, [ACC registers `0x22–0x23`](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=28)
encode a signed 11-bit value. Combine `(msb << 3) | (lsb >> 5)`, subtract
2048 if the result is at least 1024, then compute `23 + signed_value / 8`
in °C using floating-point division. A thermal model would require measured
bias and temperature over the operating range for the mounted unit.

## Porting the SPI adapter

Use the [port contract](../firmware/board/spi/imu_bus_spi.h) with the
[bus API](../firmware/board/imu_bus.h). A board port must replace the I²C
peripheral setup in [platform.c](../firmware/board/platform.c) and link
`board/spi/imu_bus_spi.c` in place of `board/imu_bus.c`. Keep the timer
running. Call `imu_spi_bind(&port)` before `bmi088_init()` and repeat both
after sensor power loss. The callback context must remain valid.

1. `select` asserts one chip select. On `IMU_SPI_IDLE`, stop any pending
   transfer, end buffer access and release both selects, including on error.
2. `exchange` starts one MSB-first, full-duplex burst and polls that same
   burst on subsequent calls. Keep CS low throughout. Return 0 while pending,
   the full byte count on completion, or a negative error. Both callbacks
   must be bounded and non-reentrant.
3. Use SPI mode 0 or 3 and check [Bosch timing limits](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=45)
   against the actual bus load. The 10 MHz limit assumes 25 pF. Account
   for at least 40 ns of CS setup and hold and 45 ns each for clock high
   and low. The adapter's 1.2 ms request timeout does not enforce these
   electrical timings.

The accelerometer starts in I²C mode. A [discarded startup transaction](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=13)
provides a rising CSB1 edge. Every subsequent ACC read also needs a dummy
byte. The logical I²C addresses choose a die and never appear on MOSI.

| Request | MOSI bytes in one CS assertion | Receive bytes, counting from zero |
|---|---|---|
| Enter ACC SPI mode | `80 00 00` | Discard the entire transaction |
| Read ACC ID | `80 00 00` | `rx[2] = 1E` |
| Read GYR ID | `80 00` | `rx[1] = 0F` |
| Read ACC XYZ | `92` then seven zeros | `rx[2..7]` |
| Read GYR FIFO XYZ | `BF` then six zeros | `rx[1..6]` |
| Write ACC configuration | `40 A9` | Ignore both bytes |

Only one foreground request may be active. `imu_progress()` returns 0 while
pending, 1 on success and −1 on failure. Short transfers, overlap and
timeouts invalidate the request. Data reaches the caller only after a full
burst and successful CS release. A release failure requires rebinding.
The adapter repeats the startup transaction after a bus error or ACC reset.

## Run the host checks

From the repository root with a C11 compiler and a POSIX shell, run

```sh
cc -std=c11 -pedantic -Wall -Wextra -Werror -O2 -Ifirmware/core -Ifirmware/board \
  firmware/board/bmi088.c firmware/board/spi/imu_bus_spi.c tests/test_bmi088_spi.c \
  -lm -o /tmp/bmi088-spi
/tmp/bmi088-spi
cc -std=c11 -pedantic -Wall -Wextra -Werror -O2 -Ifirmware/core -Ifirmware/board \
  firmware/board/bmi088.c tests/test_bmi088.c -lm -o /tmp/bmi088-registers
/tmp/bmi088-registers
```

The [SPI fixture](../tests/test_bmi088_spi.c) checks transaction bytes,
select sequencing, failure paths and acquisition through the shared driver.
It produced 200 intervals in 1,000,030 µs of simulated time. The
[register fixture](../tests/test_bmi088.c) exercises each channel losing a
conversion independently, timer wrap, skew, clipping and configuration
loss. Both fixtures run without devices. The SPI object also passed a
Cortex-M4 relocatable link with the register driver. A working SPI firmware
image still requires a board-specific port and electrical validation.
