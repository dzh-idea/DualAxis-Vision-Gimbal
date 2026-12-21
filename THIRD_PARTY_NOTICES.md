# Source attribution and third-party notices

The application combines a standalone reference implementation of the F32C codec, two-axis controller, marker tracker, motion profiles and optical test fixtures with the STM32 board support and Raspberry Pi client. The reference implementation and project-specific changes carry no project-wide license grant. The terms below apply to the named components.

## Included embedded sources

The repository includes **only the 23 files** listed in [the dependency manifest](firmware/deps.sha256) from the upstream packages below. They include the three original license texts. Each file is stored byte-for-byte with its upstream copyright and attribution. The build verifies all 23 digests before compiling.

| Component and source | Use in this firmware | Local license |
|---|---|---|
| Arm Limited, [CMSIS_5 5.9.0](https://github.com/ARM-software/CMSIS_5/tree/5.9.0) | Cortex-M4 core and compiler headers | [Apache-2.0](firmware/vendor/core/LICENSE.txt) |
| STMicroelectronics, [CMSIS Device G4 v1.2.6](https://github.com/STMicroelectronics/cmsis-device-g4/tree/v1.2.6) | Device registers, system initialization and STM32G474 startup assembly | [Apache-2.0](firmware/vendor/g4/LICENSE.md) |
| STMicroelectronics, [STM32G4xx HAL driver v1.2.5](https://github.com/STMicroelectronics/stm32g4xx-hal-driver/tree/v1.2.5) | Low-layer (LL) peripheral headers | [BSD-3-Clause](firmware/vendor/hal/LICENSE.md) |

Keep these notices and license texts with the relevant sources. Anyone distributing a compiled image should also review the linked runtime libraries and the binary redistribution clauses in the component licenses.

## External dependencies

- [NumPy](https://numpy.org/doc/stable/license.html) supplies arrays and numerical routines under BSD terms. [OpenCV](https://opencv.org/license/) supplies image processing and calibration under Apache-2.0 for the supported versions from 4.5 onward. [pySerial](https://github.com/pyserial/pyserial/blob/master/LICENSE.txt) supplies serial I/O under BSD terms. Their binary distributions may carry additional component notices.
- GCC, GNU Make, binutils, newlib-nano and the optional Windows [xPack Arm GCC 13.3.1-1.1](https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/tag/v13.3.1-1.1) are separate tools and runtime libraries. Their archives and binaries are excluded from this repository.
- The [WHEELTEC F32C drives](https://www.wheeltec.net/news/html/?522.html=) provide the onboard field-oriented control. The host implements the serial interface using the F32C motor and gimbal protocol documentation from July 2026. The vendor's drive firmware, example projects, schematics and manuals are external.
- The BMI088 register interface follows the [Bosch Sensortec datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf). Board references are listed in the [integration guide](docs/board.md).

## Project records

The early assembly photograph and the [October bench data](examples/bench-steps.csv) are project records. The figures are generated from the supplied data and software experiments. No separate redistribution license is granted for the photograph or measurements.

## Optional animation tool

[Pillow](https://github.com/python-pillow/Pillow/blob/main/LICENSE) is an optional, separately installed dependency for rendering the simulation GIF from CSV. It is distributed under the MIT-CMU license. The renderer reads system fonts at runtime. No font files are included.
