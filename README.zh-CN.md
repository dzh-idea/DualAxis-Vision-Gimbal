# 双轴 360° 视觉稳像云台

[English](README.md) · [控制原理](docs/control.md) · [双串口协议](protocol/README.md) · [实验与复算方法](docs/experiments.md)

树莓派 4B 跟踪红色或绿色标记，计算视线偏差。NUCLEO-G474RE 以 200 Hz 采集相机侧 BMI088 数据，结合编码器反馈运行 100 Hz 双轴外环及多圈轨迹。两只 WHEELTEC F32C 在驱动内部执行 FOC 与电机内环。两轴均采用滑环布线，机械结构支持连续旋转。

**无硬件即可复现仿真。** 主机和固件共用 C 控制核心及协议代码。STM32 固件已交叉编译，实机运动默认锁定。下表均为合成输入下的测试结果，现版固件仍需单独上板验收。原型的视觉、扫描、稳像和连续运行实验见[历史记录](README.md#prototype-measurements)。

![同一底座偏航扰动下的模拟开环与闭环视线误差](docs/images/yaw.svg)

在同一段 8 秒偏航扰动下，加入姿态反馈后，模拟视线偏差峰值从 13.50° 降至 1.04°。图中读数来自仿真器的独立相机朝向，未使用固件自身的姿态估计作为真值。

## 实验结果

| 任务 | 复现条件 | 仿真记录 |
|---|---|---|
| [跟踪](docs/images/vision.svg) | 640×480，虚拟 25 fps，200 帧中遮挡 7 帧 | 原始中心二维 RMSE 11.75 px，重捕获 0.28 s |
| [双层扫描](docs/images/scan.svg) | Yaw ±120°，Pitch ±25° | 预定位 2.12 s 另计。程序 7.10 s，末点反馈稳定确认 7.04 s |
| [偏航抗扰](docs/images/yaw.svg) | 同一底座输入，有无姿态补偿各 1,601 个样本 | 峰值 13.50° → 1.04°，RMS 8.55° → 0.77° |
| [连续往返](docs/images/endurance.svg) | ±30° / ±10°，虚拟时间 1,200 s | 按历史顺序和替代时刻表运行，416 个路点全部收到到位反馈 |

## 安装与测试

需要 Python 3.10+ 及原生 GCC 或 Clang。以下命令均从仓库根目录执行，不连接任何设备。

**Windows PowerShell**

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -B verify.py
.\.venv\Scripts\python.exe -m tools.experiments all
```

**Linux 或树莓派系统**

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
sh test.sh
.venv/bin/python -m tools.experiments all
```

`verify.py` 和 `test.sh` 运行 4 组 C 测试、70 项 Python 用例及独立的 150 帧光学回归。四项实验另写入 `runs/experiments/`，提供 CSV、JSON 与 SVG。将 `all` 换成 `vision`、`scan`、`yaw` 或 `endurance` 可单独运行，附加 `--out runs/trial2` 可保留不同批次。

在虚拟环境中运行 `python -m tools.paced` 可测主机实际耗时。节拍目标为 24 fps，实际结果随主机负载变化。该测试不包括真实相机、树莓派和物理串口延迟。

`python -m tools.imu_replay --demo --out runs/imu` 生成 1,000 组带时戳的加速度与角速度样本并运行固件姿态解算。用 `python -m tools.imu_replay --input runs/imu/input.csv --out runs/imu2` 从文件重复解算。两次 `attitude.csv` 应一致。输出目录必须是新路径。已有现场证据包括[独立的十行台架读数](examples/bench-steps.csv)，不能用它评估稳态误差或响应时间。

树莓派已有系统版 OpenCV、NumPy 和 pyserial 时也可直接用该解释器执行 `python3 -m vision --source synthetic --frames 150`。该命令只检验图像处理，不发送串口命令。预览需支持 GUI 的 OpenCV。真实相机、视频回放、棋盘标定、轴向检查和记录导出见 [视觉端说明](docs/vision.md)。

## 接线与固件

| 设备 | MCU 接口 | 需要复核 |
|---|---|---|
| F32C Yaw 1、Pitch 2 | USART1，PC4 TX / PC5 RX | MCU 为唯一主站，核对两台 ID、共线回传电路、驱动版本以及使能行为 |
| BMI088 | I²C1，PB8 SCL / PB9 SDA | 相机侧安装，7 位地址初值 0x19 和 0x69，需实测地址与安装方向 |
| Raspberry Pi 4B | USART3，PC10 TX / PC11 RX | 独立 3.3 V 串口，核对 PCB、焊桥、针脚占用和 Pi 控制台配置 |
| ST-LINK VCP | LPUART1，PA2 TX / PA3 RX | 二进制遥测，不接收运动指令 |

串口均为 115200 8N1，TX 接对端 RX，信号共地。驱动电源参考 12 V，按实际铭牌和接线复核，严禁接入逻辑引脚。断电后改线。详细焊桥、时钟、看门狗和 IMU 采样依据见 [板级说明](docs/board.md)。

Windows x64 需要 GNU Make 和 Python。仓库含构建所需的指定 ST 与 CMSIS 文件，首次下载经校验的 Arm 编译工具链后可离线重建。

```powershell
.\.venv\Scripts\python.exe firmware/build.py --windows-gcc
.\test.ps1 -Arm
```

若已准备外部缓存，直接使用 `.\test.ps1 -Arm -Cache '缓存目录'`。Linux 安装 GNU Arm Embedded GCC、newlib-nano、GNU Make 后执行 `python3 firmware/build.py`。输出位于 `firmware/build/arm/`，包含 ELF、MAP 和 BIN。构建不会烧录、连接调试器或发送串口命令。

## 调试与实物边界

- [实机参数](config/hardware.h) 默认 `commissioned=false`，未核实方向、增益、转速和行程均留为禁用值。[模拟参数](config/simulation.h) 仅限主机。固件上电后只会查询角度，在明确解锁前不会请求电机使能。
- [模式和保护](docs/control.md) 说明 DISARMED、DRY_RUN、HOLD、TRACK、SCAN、ENDURANCE、ROTATE、FAULT 和显式停机。每个视觉帧只锁存一次目标。短时丢失冻结积分，失联或故障后必须人为恢复。
- 先核实接线、电机行为、实际极限、IMU 和相机标定以及独立硬件断能，再由操作者另行调试。失能可能引起俯仰轴下落，串口故障也可能使驱动保留旧目标。不得把软件 STOP 或看门狗当作物理急停。
- [验收说明](docs/experiments.md) 给出实测日志格式、独立外部偏航基准、到位判据和反例测试。工程中未附厂商原包、个人标定、视频或任何远程仓库凭据。


## 目录

`vision/` 负责图像与通信，`firmware/` 存放主控程序，`config/` 提供示例标定和互锁参数。`protocol/` 说明线协议，`tools/` 用于复算，`tests/` 提供主机模型和测试，`docs/` 包含接线和实验说明。依赖与来源见 [第三方说明](THIRD_PARTY_NOTICES.md)。本仓库公开展示，原创项目代码未授予开源许可。
