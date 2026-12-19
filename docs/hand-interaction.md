# Orbbec 手部交互与无标记外参标定

> 版本迁移：本文保留早期部署与故障记录。持久动作锁、手输验证码、验收标志/摘要门禁和自定单段幅度限制已移除；额外 CAN 健康分析改为独立诊断。当前运行方式与保留约束以 [Jetson 桌面程序](jetson-desktop.md) 为准，下面旧版 lock/unlock 和验证码步骤已不适用。

基线为 Jetson AGX Orin、固定在工位外侧的 Gemini 336L 或 Femto Mega、B601-RS 和 ROS 2 Humble。本文的 `handeye capture` 全程不发送机械臂控制命令。手掌匹配只推进屏幕里的虚拟目标。

想让实体腕轴回应手势，可先做[单次挥手互动](rs-wave.md)，不需要手眼外参。需要实际运动的标定动作组，请另看[自动展开、采样与折叠](rs-auto-capture.md)。该入口单独验收路径。若已登记展开路径，按 `a` 即会展开和张爪。点选指尖后按 `s` 开始采样，正常完成后会空载闭爪和折叠。

## 坠落风险与停机处理

**若发生意外失能、坠落或碰撞，已停机的设备请保持停机。** 隔离机械臂及夹爪可能扫过或落下的区域，勿伸手接臂。让合格人员检查机械结构、驱动、供电和线缆，核实零位，并完成独立防坠、急停和安全联锁验收后，再考虑真机操作。不要为了查看状态启动控制器。停机期间可[用合成数据测试](#4-硬件断开时先验收算法)，也可离线核对已有样本。

若工位缺少独立安全联锁，请保持停机，在 Jetson 的仓库目录下使用日常操作账号离线锁定后续动作。此命令无需 ROS 或硬件。

```bash
python -m bayhack.rs lock
```

动作锁保存在 `~/.config/bayhack/b601-rs.inhibit`。监测采样或回位异常中断后，锁也会保留。锁的作用范围仅限本机同用户的后续 BayHack 动作。它不会停止正在运行的控制器或约束其他客户端，不能用作急停。请勿手动删除锁文件。

旧参数 `--gravity-assist` 会被拒绝。请勿切回旧版或直接调用重力补偿服务。以下是本项目固定版本的控制器行为，具体事故原因仍需现场排查。

- [启动重力补偿](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L454-L486)时，控制器会停止原控制循环，依次执行 `disable_all()`、`time.sleep(0.1)`、`enable_all()`，随后才开始补偿。失能期间可能失去支撑。事后检查角度或反馈无法防止这段时间发生的坠落。
- 对带夹爪的 B601-RS，[控制器的 `safe_home()`](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L295-L328) 先下发闭爪目标，再调用 [SDK 的六轴回零轨迹](https://github.com/Seeed-Projects/reBotArm_control_py/blob/8e185f1225c3e7f2f95a74673aec2a4875088ad0/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L235-L285)。它不会恢复此前姿态，也不提供防坠保护。
- [正常关闭官方控制器](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L207-L221)可能触发上述回位流程并失能。不要用终止控制器进程、重启或自动回零处理故障。退出 BayHack 采样窗口只停止采集，无法停止机械臂。

## 视觉与标定入口

| 入口 | 当前能力 |
| --- | --- |
| [`python3 -m bayhack.calibrate`](auto-calibration.md) | 图形化虚拟标定、已有彩深与位姿录制回放，或只读相机双指尖跟踪 |
| `python -m bayhack.handeye capture` | 只读彩深和 TF，点选两个指尖后自动跟踪、停稳保存。可选 `--rs-monitor can2` 只读监测机械臂反馈 |
| `python -m bayhack.handeye solve` | 离线估计 `base_from_camera` 和指尖中点相对 `gripper_end` 的偏移，列出剔除点和独立验证误差 |
| `python -m bayhack.handeye verify` | 离线读取原外参和另一轮样本，复验当前工位 |
| `python -m bayhack.hand_view --depth-mm …` | 随机呈现虚拟夹爪，手掌满足像素半径、光学 Z 深度差和持续时间后切换目标 |
| `python -m bayhack.hand_view --tool-match …` | 用 TF 推算的实体夹爪中心做只读匹配，显示像素误差和深度差 |
| `python -m bayhack.hand_view --lift-mm …` | 识别腕点并画出沿机器人基座 Z 轴抬高指定距离的目标 |

## 两个演示怎么安排

- **随机目标交互**在旁侧互动区展示。虚拟夹爪按随机顺序出现在预定区域。夹爪中心进入手掌半径圆、光学 Z 差在 10 mm 以内并持续多帧时切换。用 `--tool-match` 可以单独核对实体夹爪叠加的位置和误差。
- **桌面手腕**用真人展示非接触腕部识别和抬升目标。实体夹取演示另用假手或软质道具，在隔离工位完成示教和路径验收后进行。

10 mm 是画面匹配的深度容差。真机运动仍通过独立的工位控制执行。手部漏检、遮挡、多手、无效深度或过期帧会让交互等待新的可靠帧。

## 1. Jetson 环境

首次在 Jetson 上使用时先安装系统依赖，再运行 `hand-setup`。脚本用系统 Python 3.10 创建 `.runtime/hand-venv`、安装视觉依赖并校验手部模型。`.runtime/` 是板端本地目录，每个新克隆都需要执行这一步。安装中断后可以重跑同一条命令。

```bash
cd ~/ws/BayHack-Agent-Robot-Assistant
sudo apt-get update
sudo apt-get install -y --no-install-recommends python3-venv curl ca-certificates \
  libgl1 libglib2.0-0 libportaudio2
bash scripts/jetson.sh hand-setup
```

安装完成后，在每个用于标定的终端加载 ROS 2 工作区并激活环境。

```bash
source /opt/ros/humble/setup.bash
source ~/rebotarm_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42
source .runtime/hand-venv/bin/activate
python -c 'import cv2, pyorbbecsdk, rclpy, tf2_ros; print("Orbbec and ROS OK")'
```

在 Jetson 桌面终端打开标定窗口。若已有 Viewer 或颠球视觉进程在读相机，先释放相机。程序默认选择单台 USB Orbbec，相机彩色与深度由 SDK 同步并软件对齐到原彩色分辨率。两台 USB 相机同时接入时，在下文所有现场相机命令后添加 `--orbbec-serial` 和目标序列号。Femto Mega 走网口时，改用 `--orbbec-ip` 和实际地址。[Gemini 336L 排障](debug.md#orbbec-gemini-336l) · [Femto Mega 接入](debug.md#orbbec-femto-mega) · [Orbbec 软件 D2C 示例](https://github.com/orbbec/pyorbbecsdk/blob/v2-main/examples/beginner/03_color_and_depth_aligned.py)

换相机时先跑 `python -m bayhack rgbd-check` 看彩深模式是否有效。这一步无需启动机械臂。以下是 Femto Mega 网口示例。后续采样和预览继续带同一个 IP 参数。使用单台 USB 相机时省略 IP 参数。

```bash
camera_ip=192.168.1.10  # 换成 Femto Mega 的实际地址
python -m bayhack rgbd-check --orbbec-ip "$camera_ip"
```

若 Python 找不到 `tf2_ros`，可通过 APT 补上 `ros-humble-tf2-ros-py`。采样依赖 `robot_state_publisher` 发布的 TF。让采样终端与已有发布者使用相同的 ROS 域。离线求解和复验无需 TF 或控制器。

仅采样时，也可用已有能同时导入 `pyorbbecsdk`、`cv2`、`rclpy` 和 `tf2_ros` 的环境。`hand-setup` 为手部预览安装支持 Python 3.10 和 Linux aarch64 的 MediaPipe 1.4.0，保留 `opencv-python` 作为 `cv2` 的唯一来源。MediaPipe 包元数据中的 `opencv-contrib-python` 依赖会让此环境的 `pip check` 报缺项。

手部使用 MediaPipe Hand Landmarker，深度使用 Orbbec 对齐到彩色图的深度流。先测手部 CPU 延迟，再分别加入 Face Landmarker 的 blendshape 系数和 Pose Landmarker 的人体关键点。若需要表情类别，可按展示场景在 blendshape 上做分类。YOLO-Pose 适合有标注数据时训练定制关键点。通用人体姿态权重不提供手掌的 21 个关键点。[MediaPipe Python 安装支持](https://ai.google.dev/edge/mediapipe/solutions/setup_python) · [Hand Landmarker API](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker/python)

## 2. 无标记采样与求解

### 选择采样方式

以下现场采样步骤只适用于已完成防护验收的工位。单台 USB 相机可直接使用示例。为每轮采样指定新的 `--out` 文件，程序拒绝覆盖旧文件。

- **默认采样**只读取彩深图像与 `base_link → gripper_end` 的 TF，不判断电机状态。

```bash
python -m bayhack.handeye capture --out runs/handeye-points.json
```

- **附加 RS 状态监测**会核对已有官方控制器的实际通道、`IDLE`、六轴及夹爪的七路状态和编码器反馈。下方以 `can2` 为例。两种采样方式选一种即可。

```bash
python -m bayhack.handeye capture --rs-monitor can2 --out runs/handeye-points.json
```

监测模式下，未暂停记录时机械臂须保持 `IDLE`。任一臂关节相对开始采集或最近一次恢复时的角度漂移超过 0.025 rad，程序会报告故障。夹爪开度始终以本次会话的初始读数为基准，变化超过 0.08 rad 也会报告故障，暂停期间仍检查。

监测异常时本轮采样退出，已写入的样本保留，后续 BayHack 动作锁定。程序不会接管控制器、制动、回位或重新使能。即使 ROS 状态正常，也无法凭此确认机械臂有足够的支撑力。不要通过去掉监测参数绕过告警。

### 采集一组有效样本

1. 固定相机与机械臂底座。夹爪保持空载且开度一致。在画面中找到两只柔性指尖内侧各一处纹理明显、深度连续的固定表面点，避开边缘、反光和遮挡。
2. 机械臂停稳后，用鼠标在画面中依次点击两个点。程序跟踪这两个物理点，将它们的三维中点与时间相近的末端位姿配对。至少 6 组有效位姿跨度达到 0.35 秒且指尖和位姿稳定后，程序自动保存。等终端显示样本已保存、计数增加。
3. **监测模式下换姿态前，先在窗口按小写 p，等窗口显示 `PAUSED`。** 暂停期间不记样本。程序继续监测该通道控制器的反馈来源和七路反馈，允许控制器处于 `TRAJ_RUNNING` 或 `IDLE`。按键不会启动、停止或改变机械臂控制模式。
4. 只通过经现场验收的独立工位流程换姿态。**不要用手掰动处于 `IDLE` 位置保持状态的机械臂。** 没有经过验收的换姿态流程时，停止真机采样。
5. 确认控制器已回到 `IDLE` 且机械臂实际停稳后，在监测窗口再按小写 **p**，恢复本次会话的采集。程序重新核对通道和状态，以新姿态为本段起点。**每次恢复后需重新点选相同的两个物理点。** 跟踪丢失时也可按小写 **r** 重选。夹爪变形、换爪或改变开度后，需要复核指尖中点与末端的相对位置。
6. 重复上述过程，在同一文件中采集不同姿态。窗口中的 **T** 和 **V** 只选择后续样本的用途。按小写 **t** 选拟合组，建议 16 至 24 个姿态，覆盖左右、不同高度和深度，穿插绕两个不同轴的末端朝向。按小写 **v** 选验证组，另采 6 至 8 个姿态，覆盖近、中、远位置。已保存的相近姿态不会因切换分组再次保存。
7. 监测正常、未暂停时按小写 **q** 正常退出。暂停期间退出时，程序无法确认位置保持，会保留动作锁。出现异常时优先按现场安全流程处理，切勿为解除锁定而强行恢复采样。

### 文件里为什么有 0 个样本

采样窗口打开时即创建 JSON 文件。只看到文件名或“采样保存到”不能说明已有有效点。停机后也可以运行以下命令，文件名替换为实际路径。

```bash
python - runs/handeye-points.json <<'PY'
import json, sys
from pathlib import Path
rows = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))["samples"]
print("总数", len(rows), "拟合", sum(r["split"] == "fit" for r in rows),
      "验证", sum(r["split"] == "validation" for r in rows))
PY
```

0 个样本的文件无法求解。若现场发生坠落，先保持停机，保存日志和数据。只有工位重新验收后，才可按下表排查现场采样。

| 窗口提示或现象 | 如何排查 |
| --- | --- |
| 等待有效 RGB-D | 退出采样，确认没有其他进程占用相机，单独运行 `python -m bayhack rgbd-check`。网口相机附上同一 IP 参数。 |
| `Click both tips`、`Click second tip` 或 `Tips lost` | 检查两处纹理点是否都在画面内，两点各点一次。跟踪丢失后重新选择。 |
| `depth invalid` 或 `depths invalid` | 按点击顺序检查提示的第一个或第二个点，避开深度空洞和背景交界。 |
| 暂停采集或 `Waiting for arm` | 暂停期间不会记录样本。只有独立工位流程已结束、控制器恢复 `IDLE` 且现场确认停稳，才可按 **P** 恢复已暂停的采集。恢复后还需等待新的稳定反馈。 |
| `Waiting for fresh TF` 或 `Waiting for new TF` | 在与已有发布者相同的 ROS 域运行 `ros2 run tf2_ros tf2_echo base_link gripper_end`，核对坐标系和持续更新的时间戳。 |
| `Checking` 或 `Depth or pose unstable` | 对照组数和时间跨度，检查相机是否抖动、TF 是否重复、指尖深度是否跳变。 |
| `Pose already recorded` | 相近姿态已保存。反复点选同一姿态或切换分组都不会增加样本。 |
| RS 监测异常退出 | 保留终端报错和已写入文件。只在已验收、控制器仍正常运行的工位使用 `python -m bayhack.rs status` 读取状态，勿为了排障重启设备。 |

连续超过 6 秒未收到有效 RGB-D 或与图像同步的 TF 时，采样会中止。监测模式下这也会留下动作锁。

### 离线求解

同一轮文件中至少要有 10 个拟合点。独立验证至少需要 4 个验证点。`solve` 使用相机光学坐标和机器人基座坐标，长度单位为米。每条记录满足 `R_base_cam * p_cam + t_base_cam = R_base_tool * tip_offset + t_base_tool`。独立验证点只用于测误差。若姿态一直同向，外参平移和工具偏移会混在一起。可增加末端朝向变化，或在已知真实指尖中点偏移时用 `--tip-offset-m X Y Z`。

```bash
python -m bayhack.handeye solve runs/handeye-points.json --out runs/handeye-calibration.json
```

报告列出被排除的拟合行、验证逐点误差、验证 P95 和最大误差。默认用独立验证 P95 ≤ 6 mm、最大 ≤ 10 mm 作为演示前的项目门槛，至少四个独立验证点。拟合点的空间分布和末端朝向也必须提供足够信息。验证通过后仍需实测机械臂到点、RGB-D 延迟和手掌深度抖动。端到端误差来自相机、外参、工具几何和控制等多处。

### 路演前快速复验

相机、底座、指尖和开度都保持不动时，另采至少四个工作区域的点，复用同一外参。移动了相机或换了工具就重做拟合。

```bash
python -m bayhack.handeye capture --out runs/stage-check-points.json
python -m bayhack.handeye verify runs/handeye-calibration.json runs/stage-check-points.json \
  --out runs/stage-calibration.json
```

`verify` 固定原变换，报告新会话的误差。校验未通过时需检查机位、指尖、深度和 TF，再重新采样。新文件和旧文件都留在 `runs/`。重新运行可换文件名。

### 独立复检与回位

**无独立防护、已发生坠落尚未完成检修，或仍有故障时，禁止解锁和回位。** 当前无安全联锁的工位请停留在[离线锁定](#坠落风险与停机处理)阶段。下表仅适用于已完成检修、防坠和安全联锁验收，且官方控制器已按独立工位流程启动的场合。所有操作均与采样分开。

| 入口 | 操作员与程序各自做什么 |
| --- | --- |
| `python -m bayhack.rs unlock --channel can2` | 存在动作锁时，由现场人员确认检修和防护已验收，手输当次验证码。程序只读检查通道、控制器和七路停稳反馈。通过后移除本机动作锁，不请求运动。 |
| `python -m bayhack.rs safe-home --channel can2` | 默认只读预检。核对 PCAN-USB 通道与通信、唯一官方控制器、MIT 模式、`IDLE`、七路状态码均为 2、无故障、关节限位和静止反馈。夹爪当前读数必须在 `[0, 0.08] rad` 内。最后一组七路速度的绝对值均须 ≤ 0.05 rad/s。 |
| 在上述 `safe-home` 命令后单独加 `--execute` | **会请求真实的闭爪和六轴回零。** 现场人员须确认空载、闭爪区域与整段回位路径净空、人员隔离及急停可用，手输本次验证码。程序复检通道和姿态与确认前一致后，仅请求一次官方服务。 |

监测采样可读取 `[-0.5, 5] rad` 的夹爪反馈。回位流程会下发闭爪目标，因此对夹爪反馈的要求更严格。负值或大于 0.08 rad 时，请停止回位并核查零位和夹爪状态。即使肉眼看起来已经停稳，速度读数波动也可能让预检拒绝执行。请核查读数，勿强行掰动关节、修改限位或反复试到通过。

**预检被拒绝时，先看哪一项触发。** 夹爪超差时会显示六位小数，如 `-0.001150 rad`。复检位置偏移时会列出电机名、相对参考位置的带符号偏差及容差。末次速度超限时会列出所有超限电机和当时的带符号速度。判断使用未舍入的原始值，报告不追加读数。夹爪检查先于末次速度检查，遇到夹爪超差时不能据此判断速度是否正常。

若控制器正常在线且工位已隔离，用 `python -m bayhack.auto_capture observe-fold --channel can2 --seconds 10` 做一次[只读联合统计](rs-auto-capture.md#折叠位不符时单独观察静止反馈)。位置稳定但速度频繁超限时，先核实控制器的速度反馈及机械臂实际状态。观测不会申请回位，也不会挑选合格的读数用于执行。

软件无法验证工位联锁或回零路径是否安全。固定版驱动的 [error_codes](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L166) 可能始终为空。七路模式码、ROS 时间戳和总线流量也无法独立排除单电机故障或过温。现场须先检查驱动告警和温度。

**一旦请求发出，关闭客户端不能取消回位。** 预检只返回 `mode=preview`。实际请求后还要收到服务成功、新的 `IDLE` 状态和七路稳定反馈，确认六轴均在零位 0.01 rad 以内才会报告 `verified: true`。回位中断、超时或结果不明时，控制器仍可能在运动。请按现场安全流程处理，保留动作锁，不要重试。

## 3. 手掌命中与腕部预览

先在人手可安全进入的旁侧区域测出光学 Z 深度。下面的 650 mm 是命令示例，使用现场测得的值。虚拟目标从图像中央网格抽取，种子固定时顺序可复现。RGB 和深度同步，深度用对齐图的小邻域统计，拒绝零深度或前后景混合。手掌中心由腕部和四个掌指点估计，腕点使用编号 0。

```bash
python -m bayhack.hand_view --model .runtime/hand-models/hand_landmarker.task \
  --depth-mm 650 --radius-px 32 --tolerance-mm 10 --count 6 --seed 42
```

单手识别有效时同时计算二维像素距离与 Z 深度差。两者同时满足约 180 ms 才推进，遮挡或断帧会重新计时。相机斜看桌面时，各图像目标的深度不同。此时可添加 `--calibration runs/stage-calibration.json`，把 `--depth-mm` 换成 `--plane-base-z-mm` 加上实测的手掌平面基座 Z 高度。程序会计算像素射线与该平面的交点。虚拟模式加载外参时也会叠加 TF 推算的夹爪位置。

### 核对实体夹爪投影

在夹爪静止时核对画面十字与实体夹爪中心。保留 ROS 2 TF 发布和现场隔离。手出现在画面时可以同时观察像素误差和光学 Z 差。

```bash
python -m bayhack.hand_view --model .runtime/hand-models/hand_landmarker.task \
  --calibration runs/stage-calibration.json --tool-match --radius-px 32 --tolerance-mm 10
```

### 预览腕部抬升

真人手掌平放在桌面时，画面显示腕点和设定的抬升终点。高度指相对于检测到的腕点，沿基座 Z 增加的毫米数。此模式靠外参投影，运行时无需启动机械臂控制器。

```bash
python -m bayhack.hand_view --model .runtime/hand-models/hand_landmarker.task \
  --calibration runs/stage-calibration.json --lift-mm 50
```

MediaPipe 的图像关键点提供像素位置。米制 Z 和基座坐标来自对齐的深度与外参。程序显示从帧收到到手部处理完成的滚动 P95，退出窗口时打印 P50、P95 和无效取帧或超龄次数。可以用同一机位分别测独立运行与并跑 Qwen 各 60 秒，记录耗时和无效帧。标定通过后，再用实际手掌在演示位置测试遮挡和深度抖动。

## 4. 硬件断开时先验收算法

```bash
python -m bayhack.handeye synthetic --out runs/synthetic-handeye.json
python -m bayhack.handeye solve runs/synthetic-handeye.json --out runs/synthetic-handeye-result.json
python -m unittest discover -s tests -p 'test_hand*.py' -v
```

合成数据用来验证旋转、平移、工具偏移、剔除离群点以及独立验证。最后一组测试验证深度空洞、遮挡重置和同时满足像素与深度条件。实机还需核对彩深对齐、指尖跟踪和 TF 时间。夹爪的运动配置仍按原来的 Seeed 校准流程管理。
