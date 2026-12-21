# STM32G474RE 板级接口与离线构建

目标为 NUCLEO-G474RE / STM32G474RET6。驱动代码使用 STM32CubeG4 LL 和 CMSIS，驱动模块保留 FOC。当前 [实机设置](../config/hardware.h) 禁止使能与运动。即便不开锁，固件仍可在启动等待后发起总角度查询。本次构建和主机测试均不打开设备。

## 构建

在工程根目录运行。所有命令只生成文件。Windows 需要 Python 3.10+、GNU Make（可用 MinGW 的 `mingw32-make`）及首次拉取时的 curl。下列首条命令可在 Windows x64 的工程缓存中展开固定版工具链，第二条适用于同一缓存的离线重建。

```powershell
python firmware/build.py --fetch --windows-gcc
python firmware/build.py
```

Linux 需要 GNU Make、curl、GNU Arm Embedded GCC、对应的 binutils 与 newlib-nano。链接脚本的 `READONLY` 需要较新的 GNU ld，推荐 GNU Arm 13.3。已有交叉工具链的 Windows 也可省略 `--windows-gcc`。

```sh
python3 firmware/build.py --fetch
make -C firmware PYTHON=python3
```

- 默认依赖缓存为 `firmware/build/cache/`。传 `--cache "路径"` 可指定独立缓存，后续调用使用同一目录。Windows 下本地 xPack 优先，四个必需的 M4F 运行库经校验后复制到 `firmware/build/arm/multilib/`，让链接器以 ASCII 相对路径取库。无需修改系统 PATH 或注册表。
- `--fetch` 获取 [锁定清单](../firmware/deps.sha256) 中的 23 项，逐文件验证 SHA-256，包括原始授权文件。可使用 `--fetch --prepare` 仅准备编译依赖。默认不联网，缺失或摘要不同会中止。无需复制整个 Cube 软件包。
- [Makefile](../firmware/Makefile) 对主程序、核心、板级驱动、ST 系统初始化与启动汇编做全量构建。输出为 `firmware/build/arm/gimbal.elf`、`gimbal.map`、`gimbal.bin`。构建及工具链缓存不纳入版本控制。
- 编译器设置包括 Cortex-M4、Thumb、FPv4-SP-D16、hard-float、C11、`-Wall -Wextra -Werror`。链接器将警告视为错误，使用 `-nostartfiles`、ST 的 `Reset_Handler`、newlib-nano 和 libm。程序没有依赖操作系统 I/O 的调用。控制器中的双精度计算由软件库支持，硬件运行时仍需测量最坏周期。
- [链接脚本](../firmware/board/stm32g474re.ld) 自 `0x08000000` 安排 512 KiB Flash，自 `0x20000000` 连续使用 80 KiB SRAM1 和 16 KiB SRAM2，留出至少 16 KiB 栈空间。未分配 32 KiB CCM。初始 SP 为 `0x20018000`。脚本检查 ELF 类型、入口、内存上限、初始栈和复位向量，以及 HardFault、USART1、USART3、LPUART1 的具体向量槽。静态空间余量无法替代实机栈水位测试。

### 构建来源

| 来源 | 版本与用途 | 许可 |
|---|---|---|
| [STM32G4xx LL](https://github.com/STMicroelectronics/stm32g4xx-hal-driver/tree/v1.2.5) | v1.2.5，外设头文件 | [BSD-3-Clause](https://github.com/STMicroelectronics/stm32g4xx-hal-driver/blob/v1.2.5/LICENSE.md) |
| [ST CMSIS Device G4](https://github.com/STMicroelectronics/cmsis-device-g4/tree/v1.2.6) | v1.2.6，`startup_stm32g474xx.s`、`system_stm32g4xx.c` 和器件头文件 | [Apache-2.0](https://github.com/STMicroelectronics/cmsis-device-g4/blob/v1.2.6/LICENSE.md) |
| [Arm CMSIS_5](https://github.com/ARM-software/CMSIS_5/tree/5.9.0) | 5.9.0，Cortex-M4 内核头文件 | [Apache-2.0](https://github.com/ARM-software/CMSIS_5/blob/5.9.0/LICENSE.txt) |
| [xPack GNU Arm Embedded GCC](https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/tag/v13.3.1-1.1) | 13.3.1-1.1，Windows x64 可选，校验发布包和编译器摘要 | 工具链和运行库各自许可见该发行包 |

## 接线和配置

设置集中在 [board_config.h](../firmware/board/board_config.h)。芯片复用功能依据 [STM32G474RE 数据手册表 13](https://www.st.com/resource/en/datasheet/stm32g474re.pdf)。板上 UART 路由与焊桥编号取自 [UM2505 第 7.6.5 节和焊桥表](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=25)。另对照了 [MB1367-G474RE-C05 原理图](https://www.st.com/resource/en/schematic_pack/mb1367-g474re-c05_schematic.pdf#page=3) 第 3、5 页的 MCU 信号与 CN7 引脚表。实际 PCB 版本、焊桥状态和引脚占用仍需对照板号、实物和连续性测量。

| 设备 | G474RE 端 | 核对事项 |
|---|---|---|
| WHEELTEC F32C，ID 1 / 2 | USART1 PC4 TX、PC5 RX，AF7 | 对应默认 Arduino D1、D0。检查 SB13、SB19 导通，SB12、SB20 断开，避免接入 ST-LINK VCP。只保留一个主站。按对应驱动器版本确认共线和回传电路。 |
| Raspberry Pi 4B | 候选 USART3 PC10 TX、PC11 RX，AF7，Morpho CN7-1、CN7-2 | 接 Pi 的独立 UART RX、TX 并共地。检查引脚占用、Linux 设备映射与控制台冲突。尚未在实物验证。 |
| ST-LINK 调试口 | LPUART1 PA2 TX、PA3 RX，AF12 | 保留 SB17、SB23 导通，SB18、SB22 断开。VCP 输出与 Pi 同格式的二进制遥测，不接收控制命令。 |
| 摄像头侧 BMI088 | I²C1 PB8 SCL、PB9 SDA，AF4，D15、D14 | 外部上拉至兼容的 3.3 V 逻辑电平，PS 选 I²C。复核 PB8 的 BOOT0 复用、板载电阻及器件地址。 |

UART 统一使用 115200、8N1、3.3 V TTL，TX、RX 交叉。电机参考 12 V 独立供电，先核实模块铭牌和回路，电机电源不得接到板上信号端。保留独立硬件断能手段。MCU 复位会中断串口，无法保证外部驱动器撤销先前目标。

早期原型通过 CH343 连接树莓派与电机驱动，树莓派同时采集 BMI088。当前架构由 G474RE 负责电机总线、IMU、姿态与外环，树莓派只接独立通信口。沿用原型的 7 位地址 `0x19/0x69` 与量程。

## 时钟、缓冲与故障

- HSI16 经 PLL ÷2 ×20 ÷2，HCLK、PCLK1、PCLK2 均为 80 MHz。TIM2 预分频 79，32 位 1 MHz 自由计数，约 71.58 分钟回绕。对短时差使用无符号减法。外环根据该时基调度，UART 使用独立中断。
- 每路 RX 使用单生产者环形缓冲，256 字节中可用 255 字节，溢出及线路差错有计数。TX 仅接收完整且不超过 128 字节的帧，中断发送，忙时立即返回失败。电机帧间空闲由硬件 TC 和总线状态机共同保证。调试口繁忙时允许丢弃遥测副本。
- 上电捕获 RCC_CSR 复位标志。IWDG 使用 LSI ÷32、重装 499，标称约 500 ms。只有主循环控制周期推进时才续期。CPU 异常处理停止服务，由看门狗复位。重启仍需重新检查传感器、握手和人工解锁。

## BMI088 采集

依据 [Bosch BMI088 数据手册 rev 1.9](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) 第 4.7、4.9.4、5.3、5.5 节及 [Bosch 驱动的 FIFO 定义](https://github.com/boschsensortec/BMI08x_SensorAPI/blob/master/bmi08_defs.h)。

| 通道 | 配置回读 | 新数据依据 |
|---|---|---|
| Accel，ID `0x1E` | 上电使能、激活，`ACC_CONF=0xA9`，Normal 200 Hz，`ACC_RANGE=0x01`，±6 g | 读 `0x03` bit 7 的锁存就绪位，再自 `0x12` 连读六字节，数据读取后清除就绪 |
| Gyro，ID `0x0F` | 正常模式，`GYRO_BANDWIDTH` 低三位 `0x04`，200 Hz、23 Hz 带宽，忽略固定高位，`GYRO_RANGE=0x03`，±250 °/s | 就绪中断仅维持 280–400 µs。使用 XYZ 无标签 FIFO，`0x3E=0x40`，读 `0x0E` 核对恰好一帧后从 `0x3F` 连读六字节。积压或溢出清 FIFO 并丢弃该组 |

I²C 的 `TIMINGR=0x70420A0D` 以 80 MHz 配置，实际速率取决于上拉、电容和同步延迟，需用逻辑分析仪确认。启动延时和寄存器回读仅在启用串口之前进行。运行期事务由主循环持续推进，单次事务超时 1.2 ms。每 50 ms 轮查一个身份或配置项，回读不符停止产出样本，重启后重新初始化。

时间戳取自 MCU 观察到各通道就绪的时刻，包含轮询误差。独立振荡器和滤波群延迟仍需实测。两次就绪最多相差 3 ms，合并时单样本年龄最大 4 ms，任一通道距离上次配对不足 2.5 ms、量程饱和或读失败时不提交。抖动为本次两通道相邻间隔偏离 5 ms 的较大值。漏样数按有效陀螺时间戳间隔估计，断流未恢复时结合数据年龄与错误计数判断。安装矩阵、静止零偏、重力修正和姿态失效处理位于 [fusion.c](../firmware/core/fusion.c)。

主机回归 `tests/test_bmi088.c` 以模拟寄存器运行同一采集模块，覆盖 ID、配置、200 Hz 输入、量程、时间回绕、时差、漏样、饱和、I²C 错误、FIFO 溢出与运行期配置失效。尚未测量真机电气时序、实际采样频率、外环最坏执行时间、看门狗超时或电机反馈频率。
