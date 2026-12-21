# 树莓派采集与视觉会话

Pi 4B 使用 USB 相机和单独的 MCU 串口。代码沿用早期原型的 V4L2 优先策略、红绿标记、右下为正的像素坐标与形态学去噪，并扩展了起步包 `BlobTracker` 的关联和时间滤波。旧版 Python 工程直接操作 CH343 和 BMI088，当前程序把这两项交给 G474RE。**不要将 `--port` 指向电机总线。**

## 无硬件验证

从项目根目录运行，首次使用可在独立虚拟环境中安装 `python -m pip install -r requirements.txt`。无显示器是默认模式。

```sh
python -m vision --source synthetic --frames 150 --save-video --out runs/marker
python -m vision --source video --video runs/marker/capture.avi --fast --out runs/replay
python -B -m unittest discover -s tests -p test_vision.py -v
```

每次选一个新输出目录，或省略 `--out` 自动按时间命名。合成流默认 640×480、25 fps，含小噪点和连续 10 帧遮挡。此命令只检查开环检测与记录。图像不随电机反馈运动，不能据此评价闭环 RMSE。闭环、底座偏航、双层扫描和耐久实验见项目根目录说明。

录像回放默认逐帧按文件声明帧率播放，无有效帧率时采用 `--fps`。`--fast` 取消等待，滤波仍使用帧号除以源帧率。它未恢复变帧率视频的逐帧曝光时间。离线输入禁止打开实际串口，真实相机与录像拒绝仿真内参。录像如果没有独立标定文件，仍会报告像素误差并标记 `pixel_only`。

## 相机与轴向标定

仅采集，不连接串口。相机索引默认 0，可调整 `--width`、`--height`、`--fps`、`--color red|green` 和 `--aim U V`。默认瞄准点为宽高的一半。图像尺寸与配置不符时中止。

```sh
python -m vision --source camera --camera 0 --seconds 15 --save-video --out runs/camera
```

如需预览，使用带 GUI 的 OpenCV 和桌面，在以上命令添加 `--preview`，按 Q 或 Esc 结束。如果使用 pip，在该虚拟环境内用 `opencv-python` 替换 `opencv-python-headless`，避免同时安装两个提供 `cv2` 的包。还可使用自带 OpenCV、NumPy、pyserial 的树莓派系统 Python。

1. 固定实际焦距、对焦、分辨率与裁切。保存至少 8 张不同姿态、覆盖中心和四角的清晰棋盘图。以下示例采用 9×6 个内角点、25 mm 方格，替换为手头棋盘的数据。在 Bash 中运行以下命令。PowerShell 可将 `calib/*.png` 改为 `(Get-ChildItem calib -Filter *.png).FullName`。

   ```sh
   python -m vision.calibrate intrinsics --corners 9 6 --square-mm 25 --out config/intrinsics.local.json calib/*.png
   ```

2. 检查 `rms_px`、`per_view_rms_px` 和相机矩阵。剔除模糊、错序或重复采样后重新采集验证。单做内参标定只允许像素观测。仓库内的 `config/camera.example.json` 故意留空，不具备实机标定效力。

3. 保持远处标记固定，记录同一基准位中心 `(u0,v0)`，再分别从基准位做两次独立、已知有符号的小角度转动，记录偏航后的 `(uy,vy)` 与俯仰后的 `(up,vp)`。每次先回基准，两个实际角度须由独立基准确认。以下命令使用变量，需替换为真实记录。脚本只读图像和数字，不向电机发送动作。

   ```sh
   python -m vision.calibrate axes config/intrinsics.local.json --center "$u0" "$v0" --yaw "$uy" "$vy" --pitch "$up" "$vp" --steps "$yaw_deg" "$pitch_deg" --out config/camera.local.json
   ```

   `--steps` 两项依次为视线右转、抬头方向定义的有符号转角，单位度。只接收绝对值 0.2° 至 10° 的局部测量。脚本对像素去畸变，以 `[atan(x), atan2(-y, sqrt(1+x²))]` 构造水平和垂直视线角。令两次相对基准的角变化分别除以对应实测角度并取负，组成两列雅可比矩阵。其逆矩阵 `axis_map` 把局部光学误差映射到相机姿态修正，拒绝退化、近共线或异常尺度的结果。该近似适用于瞄准点附近，广角边缘、显著平移、近距离视差和俯仰奇异附近需另行评估。

4. 仍不接驱动，在真实相机上用 `--calibration config/camera.local.json` 复测。固定标记时向右转动相机，修正偏航应指向左侧。抬起相机，俯仰修正应朝下。记录零点、两轴方向和交叉耦合。电机方向和 IMU 安装矩阵由 MCU 单独核实，避免两处重复反号。

## 目标判定与串口

- 采用红色 HSV 双区间或绿色单区间、3×3 开闭运算和连通域面积筛选。可通过 `--min-area 250 --gate 65 --hold 0.25 --tau 0.045 --confidence 0.60` 配置面积、关联半径、短时记忆、滤波时间常数和最低质量。质量分等于 `min(1, 面积 / (1.25 × 最小面积)) × 短边 / 长边`，针对近圆形标记。低质量候选保留原始中心，不更新关联状态。丢失超过记忆时间后重新按面积捕获。自定义检测器实现 `update(bgr, t) -> vision.tracker.Measurement`，通过 `Pipeline(detector=...)` 注入。
- 采集线程只保留最新帧。帧号缺口意味着消费端跳帧。单调时间戳取自驱动返回图像时，未含曝光和驱动内部排队延迟。缺失、低质量、超龄、时序异常及未标定帧均无有效角修正。达到 120 ms 有效期时还须通过 MCU 时效检查。真实相机配合 DRY_RUN 或 TRACK 每帧最多发送一次，丢失发送无效标志。相机流停顿超过 240 ms，中止会话并尝试 STOP。
- 默认不打开串口。明确指定 `--port` 后先发 STOP，获取本次令牌，再发一次 MODE。每约 80 ms 发心跳。等待 ACK 超过 200 ms、遥测超过 240 ms、模式变化、故障或日志溢出会中止会话并尝试 STOP。连接断开时不能保证 STOP 送达，软件不自动重连、清故障或恢复运动。
- 只读调试可执行 `python -m vision --port "$MCU_PORT" --mode dry_run --seconds 15`，可追加 `--source camera --calibration config/camera.local.json` 以连通视觉目标协议。DRY_RUN 不发电机动作命令。启动会先停止旧会话。独立命令 `--mode stop` 和 `--mode clear` 分别请求显式停机和故障解除，后者保持静止。串口 STOP 的 ACK 仅表示 MCU 收到，不能作为电机已到位或已断电的证据。

| 模式参数 | 采集与终止条件 |
|---|---|
| `track` | 必须用 `--source camera` 和已完成轴向标定的实机相机。首帧通过检查后才请求模式，后续每幅图只更新一次。 |
| `hold` | 记录局部稳像遥测，可并行采集远处固定标记。偏航抗扰须另录独立外部真值。 |
| `scan` | MCU 执行预定位与双层扫描，收到完成阶段后结束。 |
| `endurance` | MCU 独立执行 416 点计划，收到完成阶段后结束。不要用 1200 s 进程计时截去预定位和末点确认。 |
| `rotate` | 单独的多圈模式，由 MCU 执行受约束轨迹。 |

以上运动模式均需操作者明确指定 `--arm`，且须先通过板级实机联锁。保持和跟踪可用 `--seconds` 限定会话时长。按 Ctrl+C 会先尝试停机。所有实际连线、独立急停与机械行程检查见板级说明。

## 日志

- `session.json` 记录来源、分辨率、算法参数、模式与所用标定。录像 `capture.avi` 为可选 MJPG，只包含实际处理的帧，封装帧率取参数值。测时应以日志为准。
- `vision.csv` 记录 `frame_id`、Pi 单调秒 `capture_s` 和 `processed_s`、瞄准点与原始/平滑中心、右下为正的 `du,dv` 及平滑误差、质量、有效位、拒绝原因、角度修正和处理毫秒。缺测留空。离线流另有 `media_s`。TRACK 首帧用于解锁前检查，也写入原始日志。
- `telemetry.csv` 单独记录 Pi 接收秒 `received_s` 和 MCU 毫秒 `time_ms`、实测与指令、姿态、各通道计数和故障。切勿把两个时钟直接相减。列定义见 `vision/wire.py`。
- `link.jsonl` 按 ACK 序号记录往返时延和解析错误。半个 RTT 只是上下行近似对称时的单向估计，包含 Pi 轮询与 MCU 排队。
- 后台线程按顺序写盘。实时会话的 64 条队列满时中止，离线回放容许等待写盘。监控真实运行时，请使用新的日志目录并保留完整首尾。

### 输入和退出检查

标定时重复的同一组棋盘角点只计一次。相机矩阵须符合 OpenCV 的标准针孔形式，图像尺寸使用正整数。任一轴投影修正超过 MCU 的 ±60° 范围时，标记为 `outside_mcu_range` 且无有效修正，不通过跟踪启动检查。扫描、耐久和整圈模式若因帧数、时长或预览提前结束，程序会尝试 STOP 并返回非零。完成仍须以独立遥测复算确认。
