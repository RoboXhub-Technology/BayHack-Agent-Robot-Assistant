# Orbbec 手部交互与无标记外参标定

基线为 Jetson AGX Orin、固定在工位外侧的 Gemini 336L 或 Femto Mega、B601-RS 和 ROS 2 Humble。默认采样只获取图像与 TF。B601-RS 可由现场操作员在采样窗口切换 Seeed 重力补偿和位置保持。手掌匹配结果只推进屏幕里的虚拟目标。

| 入口 | 当前能力 |
| --- | --- |
| `python -m bayhack.handeye capture` | 双指尖初次点选后自动跟踪。彩深与 TF 有效、停稳且姿态有变化时自动保存样本。可选 `--gravity-assist can2` 进行手导采样 |
| `python -m bayhack.handeye solve` | 从配对样本估计 `base_from_camera` 和指尖中点相对 `gripper_end` 的偏移。保留拟合剔除点，并报告独立验证误差 |
| `python -m bayhack.handeye verify` | 保留已有外参，用新采的点复验当前工位 |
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

换相机时先跑 `python -m bayhack rgbd-check` 看彩深模式有效，再为新相机采独立标定。以下是 Femto Mega 网口示例。后续预览和复验取样继续带同一个 IP 参数。

```bash
camera_ip=192.168.1.10  # 换成 Femto Mega 的实际地址
python -m bayhack rgbd-check --orbbec-ip "$camera_ip"
python -m bayhack.handeye capture --orbbec-ip "$camera_ip" --out runs/femto-points.json
python -m bayhack.handeye solve runs/femto-points.json --out runs/femto-calibration.json
```

若 Python 找不到 `tf2_ros`，可通过 APT 补上 `ros-humble-tf2-ros-py`。标定需要 Seeed 控制器通过 `robot_state_publisher` 发布 TF。沿用已经调通的 `model:=rs channel:=can2`，控制器终端和标定终端都设置 `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42`。若窗口显示 TF 无效，在同一 ROS 域运行 `ros2 run tf2_ros tf2_echo base_link gripper_end` 检查位姿发布，并核对工具坐标系。[Seeed 工位接线和启动](../skills/rebot-b601-rs/references/operator.md)

仅采样时，也可用已有能同时导入 `pyorbbecsdk`、`cv2`、`rclpy` 和 `tf2_ros` 的环境。`hand-setup` 为手部预览安装支持 Python 3.10 和 Linux aarch64 的 MediaPipe 1.4.0，保留 `opencv-python` 作为 `cv2` 的唯一来源。MediaPipe 包元数据中的 `opencv-contrib-python` 依赖会让此环境的 `pip check` 报缺项。

手部使用 MediaPipe Hand Landmarker，深度使用 Orbbec 对齐到彩色图的深度流。先测手部 CPU 延迟，再分别加入 Face Landmarker 的 blendshape 系数和 Pose Landmarker 的人体关键点。若需要表情类别，可按展示场景在 blendshape 上做分类。YOLO-Pose 适合有标注数据时训练定制关键点。通用人体姿态权重不提供手掌的 21 个关键点。[MediaPipe Python 安装支持](https://ai.google.dev/edge/mediapipe/solutions/setup_python) · [Hand Landmarker API](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker/python)

## 2. 无标记采样与求解

1. 固定相机与机械臂底座，夹爪保持同一开度和空载。选两只指尖内侧可见、有纹理、深度连续的固定表面点。光流跟踪需要保持这两个物理点可见。柔性指受压变形、换爪或改变开度后，指尖中点偏移需要复核。
2. 用已验收的人工操作让机械臂停在多个姿态。程序只订阅 `base_link → gripper_end` 的 TF。保持与 Seeed 驱动一样的 ROS 域。取样期间先停稳，再改变姿态。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42
mkdir -p runs
python -m bayhack.handeye capture --out runs/handeye-points.json
```

3. 依次点击两个指尖。采样窗口会在深度和 TF 有效并稳定约 0.35 秒后自动保存。移动后跟踪丢失可按 **R** 重新点选同两个位置。用 **T** 采拟合点，建议 16 至 24 个，分布在左右、不同高度和深度，穿插绕两个不同轴改变末端朝向。用 **V** 另采 6 至 8 个验证点，覆盖演示使用的近、中、远位置。按 **Q** 退出。
4. 拟合使用相机光学坐标和机器人基座坐标，长度单位为米。每条记录满足 `R_base_cam * p_cam + t_base_cam = R_base_tool * tip_offset + t_base_tool`。独立验证点只用于测误差。若姿态一直同向，外参平移和工具偏移会混在一起。可增加末端朝向变化，或在已知真实指尖中点偏移时用 `--tip-offset-m X Y Z`。

```bash
python -m bayhack.handeye solve runs/handeye-points.json --out runs/handeye-calibration.json
```

报告列出被排除的拟合行、验证逐点误差、验证 P95 和最大误差。默认用独立验证 P95 ≤ 6 mm、最大 ≤ 10 mm 作为演示前的项目门槛，至少四个独立验证点。拟合点的空间分布和末端朝向也必须提供足够信息。验证通过后仍需实测机械臂到点、RGB-D 延迟和手掌深度抖动。端到端误差来自相机、外参、工具几何和控制等多处。

### 用重力补偿手动换姿态

Seeed 的控制器提供重力补偿启动和停止服务。停止后，B601-RS 按最后读到的关节位置恢复保持。启动的实现会短暂重新使能电机，首次使用前请按 Seeed 流程在空载、固定底座、净空的工位验证补偿和急停，并核对当前夹爪开度、零位和工具配置。切换模式时先让机械臂停稳，把手移开。[Seeed 重力补偿接口](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/API_zh.md#rebotarmgravity_compensationstart) · [Seeed 官方手动标定说明](https://wiki.seeedstudio.com/cn/rebot_arm_b601_rs_grasping_demo/)

保持此前已启动的 `model:=rs channel:=can2` 控制器。在已加载 ROS 工作区和相机环境的桌面终端中运行。下面以 Femto Mega 网口为例，单台 USB 相机时省略 IP 参数。

```bash
camera_ip=192.168.1.10  # 换成 Femto Mega 的实际地址
python -m bayhack.handeye capture --orbbec-ip "$camera_ip" \
  --gravity-assist can2 --out runs/femto-hand-guided.json
```

1. 在保持状态下点选两处指尖表面。按小写 **g**，等终端确认进入重力补偿后，再轻推机械臂到目标姿态。拖动期间继续追踪指尖。
2. 手离开机械臂，停稳后按小写 **h**。待终端确认位置保持，程序继续用原有彩深、TF 和稳定性条件自动保存。若手遮挡造成跟踪丢失，按 **r** 后重新点同两处指尖。
3. 看到 `fit` 或 `validation` 样本已保存后再按 **g** 去下一点。保持同一夹爪开度，用 **t** 和 **v** 选择拟合点或验证点。
4. 完成后先按 **h** 确认位置保持，再按 **q** 退出。用 `python -m bayhack.handeye solve runs/femto-hand-guided.json --out runs/femto-hand-guided-calibration.json` 求解。

模式切换会核对当前官方驱动、七路正常反馈和夹爪开度。手导采样接受夹爪反馈 `[-0.5, 5] rad`，本轮开度仍以启动时读数为基准。夹爪动作目标使用官方 RS 配置的 `[0, 5] rad`。

按 G 或 H 时，程序在切换前后分别检查至少三组新鲜的七路编码器读数，确认连续停稳至少 0.35 秒。等待 ROS 回复时，相机持续取帧，预览保留最新一对彩深帧。

#### 按 G 后出现 joint2 越界怎么办

`positions` 第 2 项是肩关节 `joint2`，第 7 项才是夹爪。按 [Seeed RS 关节模型](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarm_bringup/description/RS/urdf/ReBot_Arm_RS.urdf)，`joint2` 的范围为 `[0, 3.14] rad`。[官方控制器启动补偿时会短暂失能再使能](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L454-L502)。事后查到的角度可能与切换瞬间不同。

| 终端或窗口显示 | 操作 |
| --- | --- |
| 切换前检查失败，未发送请求 | 本次按键没有发出切换请求。先核对状态、实际角度和零位。保持时不要用力掰动关节。 |
| 已丢弃该读数 | 请保持净空，等待程序复核。只有看到“重力补偿已确认”后才可手导。 |
| 切换后位置复核失败、请求超时或 `G/H locked` | 立即停止手导和采样。控制器可能仍在补偿。按下方流程核查，不要反复按键。 |

仅在 G 收到 `GRAVITY_COMP` 后的首个 0.35 秒内，若只有 `joint2` 短暂落在 `[-0.008, 0) rad`，且相对切换前的位移、开度和健康检查均合格，程序丢弃该读数。这里沿用本项目的静止判断阈值。七路数据全部更新并重新在限位内停稳至少 0.35 秒后才可通过。持续越界、更大的负值、超上限或其他关节越界都会中止复核。H、示教目标和运动限位保持原样。

#### 采样退出后核对位置保持

重力补偿在控制器里运行。关闭窗口只会退出采样。保持控制器终端运行，在同一 ROS 域执行只读检查。

```bash
python -m bayhack.rs status
```

- 看 `state` 判断是否还在补偿。两种状态下 `mode` 都可能是 `mit`。若已是 `IDLE`，无需再发停止请求。
- 若仍为 `GRAVITY_COMP`，核对是同一工位、`enabled` 和 `active` 均为 `true`、七路状态码均为 2、`errors` 为空且关节处于限位内。单次读数不能证明已停稳。仅在现场确认完全停稳、人员离开、工作区净空和急停可用后，由操作员执行下方停止服务一次。该服务会按最后读取的姿态恢复位置保持。
- 若仍越界、状态未知、出现漂移或故障，按现场安全流程处理。不要靠重启控制器或反复调用服务恢复。

```bash
# 仅在上面的 GRAVITY_COMP 条件全部满足时使用
ros2 service call /rebotarm/gravity_compensation/stop std_srvs/srv/Trigger '{}'
python -m bayhack.rs status
```

确认服务返回 `success=True`、状态变为 `IDLE`、无故障且实际保持稳定，再使用新的 `--out` 文件名重新采样。若服务超时或失败，停止操作并现场核查。退出时程序会显示已保存的样本数。若显示 0 个样本，该文件不能用于求解。Seeed 的独立 [GravityCompensation 示例](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/examples/gravity_compensation.py) 退出时会回位和失能，恢复位置保持时请勿启动该示例。

### 路演前快速复验

相机、底座、指尖和开度都保持不动时，另采至少四个工作区域的点，复用同一外参。移动了相机或换了工具就重做拟合。

```bash
python -m bayhack.handeye capture --out runs/stage-check-points.json
python -m bayhack.handeye verify runs/handeye-calibration.json runs/stage-check-points.json \
  --out runs/stage-calibration.json
```

`verify` 固定原变换，报告新会话的误差。校验未通过时需检查机位、指尖、深度和 TF，再重新采样。新文件和旧文件都留在 `runs/`。重新运行可换文件名。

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
