# Gemini 336L 手部交互与无标记外参标定

基线为 Jetson AGX Orin、固定在工位外侧的 Gemini 336L、B601-RS 和 ROS 2 Humble。标定与手部交互程序以只读方式获取图像或 TF。手掌匹配结果只推进屏幕里的虚拟目标。

| 入口 | 当前能力 |
| --- | --- |
| `python -m bayhack.handeye capture` | 双指尖初次点选后自动跟踪。彩深与 TF 有效、停稳且姿态有变化时自动保存样本 |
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

先用现有 Gemini 环境。标定采样还需要在同一 Python ABI 下导入 ROS 2 的 `rclpy` 和 `tf2_ros`。建议使用基于系统 Python 3.10 的专用环境，方便同时使用 APT ROS 包与 SDK。已有满足这些条件的环境可以直接使用。

```bash
cd ~/ws/BayHack-Agent-Robot-Assistant
source /opt/ros/humble/setup.bash
source ~/rebotarm_ros2/install/setup.bash
/usr/bin/python3 -m venv --system-site-packages .runtime/hand-venv
source .runtime/hand-venv/bin/activate
python -m pip install "numpy==1.26.4" "opencv-python==4.11.0.86" "pyorbbecsdk2==2.1.3"
python -c 'import cv2, pyorbbecsdk, rclpy, tf2_ros; print(cv2.__version__)'
```

在 Jetson 桌面终端打开标定窗口。若已有 Viewer 或颠球视觉进程在读相机，先释放相机。默认 USB 单相机，彩色与深度用 SDK 同步并软件对齐到原彩色分辨率。设备权限和驱动按之前的配置处理。[Gemini 相机排障](debug.md#orbbec-gemini-336l) · [Orbbec 软件 D2C 示例](https://orbbec.github.io/pyorbbecsdk/en/source/3_QuickStarts/QuickStart.html)

若 Python 找不到 `tf2_ros`，可通过 APT 补上 `ros-humble-tf2-ros-py`。标定需要 Seeed 控制器通过 `robot_state_publisher` 发布 TF。沿用已经调通的 `model:=rs channel:=can2`，控制器终端和标定终端都设置 `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42`。若窗口显示 TF 无效，在同一 ROS 域运行 `ros2 run tf2_ros tf2_echo base_link gripper_end` 检查位姿发布，并核对工具坐标系。[Seeed 工位接线和启动](../skills/rebot-b601-rs/references/operator.md)

MediaPipe 只在手部预览时安装。官方索引有与 Python 3.10、Linux aarch64 兼容的 1.4.0。当前预览使用标准 OpenCV 接口。下面保留 Gemini 已使用的 `opencv-python`，并单独安装 MediaPipe 需要的其它包。MediaPipe 元数据中的 `opencv-contrib-python` 会让 `pip check` 报缺项，两种 OpenCV 发行包会写入同一个 `cv2` 目录。

```bash
python -m pip install "numpy==1.26.4" "absl-py~=2.3" certifi "flatbuffers~=25.9" "sounddevice~=0.5" matplotlib
python -m pip install --only-binary=:all: --no-deps "mediapipe==1.4.0"
python -c 'from mediapipe.tasks.python import vision; print(vision.HandLandmarker)'
mkdir -p .runtime/hand-models
curl -fL https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task \
  -o .runtime/hand-models/hand_landmarker.task
```

缺系统音频共享库时，Ubuntu 包名为 `libportaudio2`。手部使用 MediaPipe Hand Landmarker，深度使用 Gemini。先测手部 CPU 延迟，再分别加入 Face Landmarker 的 blendshape 系数和 Pose Landmarker 的人体关键点。若需要表情类别，可按展示场景在 blendshape 上做分类。YOLO-Pose 适合有标注数据时训练定制关键点。通用人体姿态权重不提供手掌的 21 个关键点。[MediaPipe Python 安装支持](https://ai.google.dev/edge/mediapipe/solutions/setup_python) · [Hand Landmarker API](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker/python)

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

MediaPipe 的图像关键点提供像素位置。米制 Z 和基座坐标来自对齐的 Gemini 深度与外参。程序显示从帧收到到手部处理完成的滚动 P95，退出窗口时打印 P50、P95 和无效取帧或超龄次数。可以用同一机位分别测独立运行与并跑 Qwen 各 60 秒，记录耗时和无效帧。标定通过后，再用实际手掌在演示位置测试遮挡和深度抖动。

## 4. 硬件断开时先验收算法

```bash
python -m bayhack.handeye synthetic --out runs/synthetic-handeye.json
python -m bayhack.handeye solve runs/synthetic-handeye.json --out runs/synthetic-handeye-result.json
python -m unittest discover -s tests -p 'test_hand*.py' -v
```

合成数据用来验证旋转、平移、工具偏移、剔除离群点以及独立验证。最后一组测试验证深度空洞、遮挡重置和同时满足像素与深度条件。实机还需核对彩深对齐、指尖跟踪和 TF 时间。夹爪的运动配置仍按原来的 Seeed 校准流程管理。
