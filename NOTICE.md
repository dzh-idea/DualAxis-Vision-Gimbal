# Sources and third-party software

The earlier `Gimbal-Codex-Kit` prototype provided the original F32C byte codec, attitude controller, target tracker, reference profiles, optical plant and regression fixtures. Their integrated versions remain in this source tree. The project is published for review. No open-source license is granted for the original project code.

Interface choices draw on the earlier G474RE UART diagnostics, the Pi camera and BMI088 scripts, and the WHEELTEC F32C motor and gimbal manuals dated July 21 and July 18, 2026. The repository excludes vendor archives, firmware binaries, machine-specific logs and calibration images. Third-party dependencies retain their own licenses.

- The [firmware build notes](docs/board.md) list exact ST and Arm dependency versions. The [digest manifest](firmware/deps.sha256) covers the required upstream files and their license texts. The build stages them under ignored build directories.
- The host and Pi applications import [NumPy](https://numpy.org/doc/stable/license.html) under its BSD terms, [OpenCV](https://opencv.org/license/) under Apache 2.0 for the supported 4.5+ versions, and [pySerial](https://github.com/pyserial/pyserial/blob/master/LICENSE.txt) under its BSD terms. Binary wheels may include additional components and notices. Refer to the installed distributions when redistributing binaries.
- GCC, GNU Make and the optional xPack cross-toolchain remain separate build tools. This repository does not include third-party installer archives. Local tool caches and generated binaries are excluded from Git.
