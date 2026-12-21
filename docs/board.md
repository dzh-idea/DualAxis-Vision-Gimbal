# STM32G474RE board integration

The target is a NUCLEO-G474RE with an STM32G474RET6. The board code configures the peripherals directly through the STM32CubeG4 low-layer headers and CMSIS. The build uses GNU Make and the checked-in startup assembly. There is no CubeMX `.ioc` input or code generation step.

**The shipped profile keeps motor enable and position commands locked.** A powered board running it can still query both motor encoders. The offline tests and compiler use no physical interfaces.

## Compile and inspect the image

Run from the repository root. Use Python 3.10+, GNU Make and an Arm bare-metal toolchain with binutils and newlib-nano. Arm GCC 13.3 is the tested target version. On Windows, `mingw32-make` is supported.

```sh
python firmware/build.py
```

Windows x64 users without a cross-compiler can instead run

```powershell
python firmware/build.py --windows-gcc
```

This option uses `curl` to retrieve [xPack 13.3.1-1.1](https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/tag/v13.3.1-1.1) if the archive is missing. The script verifies the archive, compiler and selected hard-float libraries. It keeps the installation under `firmware/build/cache/`. To reuse an offline installation, pass the same `--cache` directory on each invocation. The Windows linker receives an ASCII relative path to the four required libraries.

The [build script](../firmware/build.py) checks the [SHA-256 manifest](../firmware/deps.sha256) and stages the [vendored sources](../firmware/vendor) into the build directory. `--prepare` stops after preparation. `--fetch` can recover absent files into the cache. A changed vendor file fails the check.

[GNU Make](../firmware/Makefile) compiles [main.c](../firmware/main.c), the board layer, portable core, ST system initialization and [startup assembly](../firmware/vendor/g4/Source/Templates/gcc/startup_stm32g474xx.s). It targets Cortex-M4, Thumb, FPv4-SP-D16 and hard-float ABI. The C build uses `-Wall -Wextra -Werror`. Linker warnings are fatal.

| Output in `firmware/build/arm/` | Check |
|---|---|
| `gimbal.elf` | 32-bit little-endian ARM, hard-float ABI and reset entry |
| `gimbal.map` | Link map and static allocation |
| `gimbal.bin` | Initial stack, reset vector, HardFault and three UART handlers |

The [linker script](../firmware/board/stm32g474re.ld) uses 512 KiB of flash at `0x08000000` and 96 KiB of SRAM at `0x20000000`. It reserves at least 16 KiB for the stack, starting the stack pointer at `0x20018000`. The 32 KiB CCM region is outside this layout. Check stack high-water marks and execution time on the actual controller, especially the software double-precision math.

## Candidate wiring

Check [board_config.h](../firmware/board/board_config.h), the [STM32G474RE datasheet](https://www.st.com/resource/en/datasheet/stm32g474re.pdf) and [UM2505, section 7.6.5](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf) against the exact board revision. The pin assignments below describe this build. Measure continuity before relying on any solder bridge configuration.

| Interface | MCU pins | Routing to verify |
|---|---|---|
| F32C, IDs 1 and 2 | USART1 PC4 TX, PC5 RX, AF7 | D1/D0, SB13 and SB19 closed, SB12 and SB20 open. Verify the drive-specific shared bus circuit. |
| Raspberry Pi 4B | USART3 PC10 TX, PC11 RX, AF7 | Dedicated Pi UART, crossed TX/RX, common logic reference, no Linux serial console on the selected port |
| ST-LINK VCP | LPUART1 PA2 TX, PA3 RX, AF12 | SB17 and SB23 closed, SB18 and SB22 open. Binary telemetry copy only. |
| Camera-side BMI088 | I²C1 PB8 SCL, PB9 SDA, AF4 | D15/D14. Verify pull-ups, PB8 boot strapping, I²C selection and sensor addresses. |

The UARTs are configured for 115200 baud, 8N1. Verify logic-level compatibility with the board's 3.3 V I/O. Check the drive supply rating independently. Keep motor power off signal pins and keep the Pi off the drive bus.

## Acquisition and timing

- HSI16 and the PLL produce an 80 MHz system clock. TIM2 is a free-running 1 MHz, 32-bit clock. Short intervals use unsigned subtraction across rollover.
- [BMI088 acquisition](../firmware/board/bmi088.c) checks IDs `0x1E` and `0x0F` at seven-bit addresses `0x19` and `0x69`. It sets the accelerometer to ±6 g and the gyro to ±250°/s, both at 200 Hz. It polls the accelerometer status and the gyro's untagged XYZ FIFO. A FIFO backlog or overrun invalidates the pair.
- The I²C state machine limits each transfer to 1.2 ms. Each pair must have at most 3 ms skew and 4 ms age. The timestamps represent observed data readiness. Sensor conversion delay and electrical timing still require measurement. The [BMI088 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) describes the register behavior.
- [Platform code](../firmware/board/platform.c) counts UART errors and uses an interrupt-driven receive ring with 255 usable bytes per port. TX accepts one complete frame of up to 128 bytes. The watchdog is refreshed on control-loop progress after initialization. Its nominal period is 500 ms.

## Before any powered motion

Support the payload mechanically and provide independent power isolation. A broken cable or a controller reset can prevent a disable command from reaching a drive. Confirm the response to loss of power and communications on the exact drive revision.

Check the IMU mounting matrix, encoder signs, zero references, angular travel, payload clearance, supply limits and camera calibration. Measure actual bus timing and sensor rates before selecting gains and limits. The direction, speed and travel fields in [hardware.h](../config/hardware.h) require measured values. The [host simulation settings](../config/simulation.h) are deliberately excluded from ARM builds.

The [controller reference](control.md) defines the interlocks. The repository does not supply a commissioned motion profile or a flashing utility.
