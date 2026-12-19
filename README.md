# BayHack Agent Robot Assistant

在 **Jetson AGX Orin 64GB + 256GB SSD** 上，用中文询问图片内容、定位桌面物品、预览取放步骤，再让模拟机械臂执行。默认使用 **Qwen3-VL-8B-Instruct Q4_K_M + F16 mmproj**，两文件合计 6.19 GB。普通 Qwen3-8B 只接收文本。

视觉入口 `python3 -m bayhack plan` 始终只预览或模拟。另有独立的 **Seeed reBot Arm B601-RS 控制 Skill**，通过官方 ROS 2 驱动支持现场空载单步调试。彩色取帧支持普通 USB 相机、Orbbec Gemini 336L 和 Femto Mega。图片和模型请求留在本机。首次安装依赖、源码和模型需要联网。

- [B601-RS 控制 Skill](skills/rebot-b601-rs/SKILL.md) · [Jetson 现场接入与动作约定](skills/rebot-b601-rs/references/operator.md)
- [模型选择、官方基准、内存和 SSD 预算](docs/models.md)
- [板端排障、离线搬运、跑分方法和真机接入条件](docs/debug.md)
- [权重版本和 SHA-256](bayhack/models.lock.json)

## 比赛演示

**[真机六轴单段调试](docs/rs-move.md)** 已有官方 RS 控制器时，在独立终端运行 `bash scripts/rs_move.sh --execute`。按提示输入六个绝对角度（度），用 `=` 保留某轴实测角度。核对各轴变化和预计末端路径，现场确认后只执行一段。无需相机、标定、回零或路线文件。不加 `--execute` 只读预览。

**[语音关卡和 WebSocket 联调](docs/robot-arm-comm.md)** 在 Jetson 运行 `bash scripts/rehab.sh --ws-url ws://PC_IP:8000/ws/arm` 体验网页下发关卡和真实相机计分。加 `--mirror can2` 可单独同步实测六轴角度。另有 PC 测试服务和需现场确认的真机联动模式。

**[腕载 Gemini 336L 掌心对准游戏](docs/rehab.md)** 运行 `bash scripts/rehab.sh`，默认让单手掌心黄点在中心白圈内停留 0.12 秒得一分。对准时按 `1` 可改为进圈即得分，按 `2` 恢复轻松档，按 `3` 切到标准档。无需选点或手眼标定，掌心深度丢失也能计分。支持 ROS 2 语音“停止”。真机模式从已验收路线随机选六轴目标，操作员每次确认撤手后点击 `NEXT` 换姿。

**在 Jetson 桌面运行 `bash scripts/roadshow.sh` 即可让观众体验真实 RGB-D 互动。** 脚本使用已安装的手部环境。机械臂停机隔离后，在工作区外固定相机，清空桌面，浏览器按 `S`。掌心依次对准 3 个随机目标，手腕平放后自行抬高 30 mm。完成后可导出实测曲线图，原始数据保存在 `runs/`。[桌面采样步骤](docs/stage.md#只用相机采集掌心和抬腕样本)

**要先回到官方零位再交互，请用[启动与回零流程](docs/rs-wave.md#先回零再挥手)。** 在已验收的空载工位，终端 A 用 `bash scripts/rs_start.sh controller` 启动官方驱动。已有控制器时跳过这一步。终端 B 用 `bash scripts/rs_start.sh interact` 完成健康复检、手动确认回零、使能检查和单次挥手。交互结束后保持终端 A 运行。

**要让实体腕轴回应挥手，请先看[单次挥手互动](docs/rs-wave.md)。** 在已验收的隔离工位，操作员确认一次空载路径后，体验者在工作区外用单手从左圈移到右圈，J6 按确认的目标转约 6.9°。从当前静止姿态起步，无需回零或手眼标定。`bash scripts/rs_wave.sh` 默认只预览，真机另需显式授权。

**复检被中止时**，可在停机时用 `python3 -m bayhack.rs_health review 报告目录/health.json` [逐轴复核历史数据](docs/rs-motor-health.md#用已有记录复核静止判定)。相机路演可独立运行。

在仓库根目录运行 `python3 -m bayhack.stage`，浏览器会打开 24 点手掌互动演示。可自动播放、用鼠标或触屏体验，也可切换到双指尖标定回放。Jetson 接好 Orbbec 并激活手部环境后，加 `--camera` 即可用真实手掌参与。**所有 `bayhack.stage` 演示都只显示虚拟机械臂，无需启动控制器或完成手眼标定。** 机械臂有异常嗡鸣或发热时，请按工位安全流程停机并保持停机。

[离线分享、现场相机演示与检修后的只读快速标定](docs/stage.md)

## B601-RS 离线图形示教器

在仓库根目录运行 `python3 -m bayhack.teach`，浏览器会打开三维示教器。可以调节六个关节和夹爪、保存点位、播放序列并导出 JSON。无桌面时加 `--no-open`，将生成的 `runs/b601-teach.html` 复制到另一台电脑即可打开。

**请保持机械臂停机和动作锁定。** 示教器不连接真机，不启动服务，无需 ROS、CAN、相机、手眼标定或模型权重。[图文操作指南与点位格式](docs/teach.md)

在桌面终端运行 `python3 -m bayhack.calibrate`，可用内置点位或示教器导出的 JSON 演练双指尖跟踪、自动采样和独立验证。[图形化标定与录制回放](docs/auto-calibration.md)

**[B601-RS 自动展开、采样与折叠](docs/rs-auto-capture.md)** 支持先离线演练原 24 点，再生成分段草案。真机要求工位验收和现场值守。使用 `bayhack.auto_capture run --execute` 和含展开段的工位文件时，按 `a` 会从闭爪折叠位自动展开和张爪。停稳后点击两指尖，按 `s` 开始自动采样、空载闭爪和六轴折叠。原 `handeye capture --rs-monitor` 仍然只读。

## 1. 在 Jetson 准备仓库

目标基线为 JetPack 6.2.3、Jetson Linux 36.5.2、Ubuntu 22.04、CUDA 12.6、系统 Python 3.10。已有配套的 JetPack 6.x 环境可先检查。不要在 Jetson 上混装桌面版显卡驱动。首次调试无需机械臂供电。

先用 `lsblk -o NAME,SIZE,MODEL,MOUNTPOINTS`、`findmnt -T "$HOME"` 确认安装位置。以下假设家目录在 SSD 上。若 SSD 另挂载，先进入那个盘上可写的项目目录。建议预留至少 30 GiB 给默认配置和编译过程。

```bash
sudo apt-get update
sudo apt-get install -y git ca-certificates
git clone https://github.com/RoboXhub-Technology/BayHack-Agent-Robot-Assistant.git
cd BayHack-Agent-Robot-Assistant
bash scripts/jetson.sh doctor
```

检查架构为 `aarch64`，能看到 L4T、内存、SSD 挂载点、CUDA 编译器版本。首次安装前缺少 OpenCV 可以继续。若缺 `nvcc`，先参照[环境排障](docs/debug.md)补齐 JetPack CUDA Toolkit。

## 2. 安装并启动模型

**终端 A** 在仓库根目录执行。`setup` 会用 sudo 安装 APT 依赖，以当前用户运行测试，编译固定版本的 llama.cpp，然后下载并校验所选模型。不要用 sudo 运行整个脚本。

```bash
bash scripts/jetson.sh setup 8b-q4
bash scripts/jetson.sh serve 8b-q4
```

- 构建目标为 Orin SM 8.7。启动日志应列出 CUDA 设备、GPU 卸载层数与已加载的视觉模块。确认看到 GPU 卸载，不能仅凭服务能回答就判定 GPU 生效。
- 服务只监听 `127.0.0.1:8080`，单并发、8192 tokens 总上下文，前台运行，按 Ctrl+C 停止。再次开机直接运行 `serve` 即可。
- `.runtime/` 中的依赖源码、编译结果、模型和 `runs/` 中的输出都由 Git 忽略。文件下载中断后执行 `bash scripts/jetson.sh pull 8b-q4` 续传。
- 已有同一配套环境时，切换模型只需停服、使用 `pull` 和 `serve`。可选 `4b-q4`、`8b-q4`、`8b-q8`、`30b-a3b-q4`、`32b-q4`。用 `bash scripts/jetson.sh list` 查看大小。

## 3. 先跑一张已知答案的图

**终端 B** 进入同一仓库。所有 `python3 -m bayhack` 命令都从仓库根目录执行。

```bash
python3 -m bayhack health
python3 -m bayhack smoke
python3 -m bayhack ask --sample --question "从左到右各有什么形状和颜色？"
python3 -m bayhack plan --sample --target "红色方块" --simulate --out runs/red.jpg
```

| 检查 | 预期结果 |
| --- | --- |
| `health` | 返回模型名和 `"vision": true`。同时检查服务、图像能力、加载的模型 |
| `smoke` | 调用真实模型两次。红色方块框与参考框的交并比 ≥ 0.5，黄色五角星返回 `missing`，总结果 `passed: true` |
| `ask` | 左侧红色方块、中间绿色圆形、右侧蓝色三角形。自由回答不进入动作计划 |
| `plan` | 检查 `runs/red.jpg` 中的目标框和中心点。接受时 `trace` 最后一项为 `pose=home`、`gripper=open`、`item=tray` |

尚未下载权重时，装好 OpenCV 和 NumPy 后可运行 `python3 -m bayhack demo --out runs/offline.png`。这是预设框的离线演示，输出含 `mock_observation_no_model`，仅验证图像标注与模拟状态机。

## 4. 换成实际图片或 USB 相机

```bash
v4l2-ctl --list-devices
python3 -m bayhack capture --camera 0 --out runs/table.jpg
python3 -m bayhack ask --image runs/table.jpg --question "列出桌面上能看到的物品，指出被遮挡的物品。"
python3 -m bayhack plan --image runs/table.jpg --target "蓝色杯子" --out runs/cup.jpg
python3 -m bayhack plan --image runs/table.jpg --target "蓝色杯子" --simulate
python3 -m bayhack ask --camera 0 --question "桌面左侧是什么？"
```

把 `0` 换成彩色节点编号，把物品名换成画面中的实际目标。`--image` 可指向本地 JPG 或 PNG。各输入来源选一项。每次相机调用只取一帧，会先丢弃预热帧。要比较同一画面，先 `capture` 再反复用 `--image`。`--out` 拒绝覆盖已有文件，重跑时换文件名。

**Gemini 336L 和 Femto Mega** 可以用 Orbbec SDK v2 读取彩色流。单台 USB 相机用 `--orbbec`，多台 USB 相机用 `--orbbec-serial` 选序列号，Femto Mega 网口用 `--orbbec-ip` 指定相机地址。以下 `192.168.1.10` 是示例，使用现场地址替换。[Gemini 336L 安装与排障](docs/debug.md#orbbec-gemini-336l) · [Femto Mega 接入](docs/debug.md#orbbec-femto-mega)

```bash
python3 -m bayhack capture --orbbec --out runs/gemini-rgb.jpg
python3 -m bayhack ask --image runs/gemini-rgb.jpg --question "桌面上有哪些物品？"
python3 -m bayhack capture --orbbec-ip 192.168.1.10 --out runs/femto-rgb.jpg
```

默认等比缩小到长边最多 960 像素，`--max-side 1280` 适合小目标。`frame_wh` 和 `bbox_pixels` 都基于处理后的图片。`bbox_2d` 是相对宽高分别归一化的 0 至 1000 坐标，顺序为左、上、右、下。框中心只用于检查图像。

### 程序怎样决定是否模拟

1. `plan` 只接受一个目标名称，固定任务为取到虚拟托盘。模型仅返回状态、框和说明。工具名、关节角、轨迹、附加 JSON 字段一律不接受。
2. `missing`、`ambiguous`、`blocked` 不生成步骤。越界、反向框、截断或重复字段导致请求失败。过小、过大或靠近画面边缘的框也会被拒绝。这些是演示用检查，模型可能漏判人体和遮挡。
3. 默认只预览，显式加 `--simulate` 才生成状态轨迹。轨迹记录接近、夹取、抬升、移到托盘、松开和回位。它不计算动力学、可达性或避碰。
4. 退出码 `0` 表示命令成功，`1` 表示输入、推理或文件错误，`2` 表示参数错误，`3` 表示计划拒绝或 `smoke` 未达标。

## 5. 测量板端时延

```bash
mkdir -p runs
python3 -m bayhack bench --sample --target "红色方块" --runs 20 > runs/8b-q4.json
```

另一个终端运行 `sudo tegrastats --interval 1000` 观察内存、GR3D 和温度。`bench` 先预热一次，再对同一 JPEG 发指定次数的请求，报告请求 P50、P95、服务端解码速度（若服务返回）和被接受的次数。相机采集、JPEG 编码和服务启动时间单独计算。接受次数不代表识别准确率。

## 6. Seeed Studio reBot Arm B601-RS

> **坠落风险**　发生坠落、碰撞或缺少独立防坠与安全联锁时，请保持停机，隔离运动范围，不要用手接臂、重新使能或尝试回零。由合格人员检查设备并验收防护后，才可恢复真机操作。停机期间可用下方离线测试和[合成标定数据](docs/hand-interaction.md#4-硬件断开时先验收算法)。

在 Jetson 上以日常运行 BayHack 的用户执行以下离线锁定命令。无需启动 ROS 或给机械臂上电。

```bash
python -m bayhack.rs lock
```

锁文件 `~/.config/bayhack/b601-rs.inhibit` 会在重启后保留。它只限制本机同一用户后续的 BayHack 动作，不能中断已有运动、阻止其他客户端发令或代替急停。监测采样或回位异常中断后也会保留锁。不要手动删除锁文件。

使用 [Seeed 官方 RS 机械模型](https://github.com/Seeed-Projects/reBot-DevArm)和[官方 ROS 2 控制器](https://github.com/Seeed-Projects/reBotArmController_ROS2)。适用 **RobStride 六轴、原装电动夹爪、SocketCAN**。以下命令无须启动 ROS 或接入机械臂。

```bash
bash scripts/test_rs_arm.sh
bash scripts/test_rs_gripper.sh open
python3 -m bayhack.rs_health demo --scenario heat --out runs/health-heat-01
python3 -m unittest discover -s tests -p 'test_rs*.py' -v
```

打开 `runs/health-heat-01/index.html` 查看 J3 **模拟**升温和七路电机曲线。出现嗡鸣、发热或异常振动时保持停机，勿为采集数据上电。参见[电机健康监测与故障记录](docs/rs-motor-health.md)。真机动作和自动标定会自动检查七路 CAN 反馈，监测异常会锁定后续 BayHack 操作。此功能不能替代硬件急停和防坠。

| 操作 | 入口与边界 |
| --- | --- |
| 智能体使用 | 指定 [skills/rebot-b601-rs/SKILL.md](skills/rebot-b601-rs/SKILL.md)。支持 Skill 的客户端可按其加载方式引入。Qwen 推理服务不会自动加载文档或获得 ROS 权限 |
| 看已有驱动状态 | `bash scripts/test_rs_status.sh` 读取七路反馈，核对两个 ROS 2 Action 和 SocketCAN |
| 排查 PCAN-USB 与七路反馈 | `bash scripts/check_rs_can.sh` 识别实际 CAN 接口，检查收发增量和 ROS。拔插后加 `--recover` 激活 DOWN 接口 |
| 看本机示教动作 | `python3 -m bayhack.rs preview` 读取 `~/.config/bayhack/b601-rs.json`，缺少工位时拒绝 |
| 空载单步测试 | `test_rs_arm.sh` 支持观察位和退回，`test_rs_gripper.sh` 支持微开和微闭。用 `--preview` 检查本机示教值，现场操作员确认后用 `--execute` 测到位 |

上游驱动启动会使能，正常退出可能先闭爪、回到六轴零位再失能。不要通过重启驱动排障或用 Ctrl+C 代替急停。[控制器行为与坠落风险](docs/hand-interaction.md#坠落风险与停机处理)中列出了固定版本的实现。参考配置仅供离线预览，现场须独立示教并确认限位、路径、工区、急停和夹爪。按[现场手册](skills/rebot-b601-rs/references/operator.md#5-运行机械臂测试脚本)核对每段的起止状态。

### 检修和防护验收后的独立回位

**当前无联锁工位禁止解锁和回位。** 以下仅供已完成检修、独立防坠和安全联锁验收的工位使用。现场操作员须确认已启动的是同一台官方控制器，夹爪空载、人员已隔离、整段回位路径无碰撞。软件无法自行核实这些条件。

| 操作 | 限制 |
| --- | --- |
| `python -m bayhack.rs unlock --channel can2` | 操作员在现场手输本次验证码。只读复检状态和静止反馈，通过后解除本机动作锁，不发运动指令。 |
| `python -m bayhack.auto_capture observe-fold --channel can2 --seconds 10` | [只读排查](docs/rs-auto-capture.md#折叠位不符时单独观察静止反馈)。按电机统计速度超限次数，检查夹爪超差和速度超限是否在同一组反馈中出现。无需相机。 |
| `python -m bayhack.rs safe-home --channel can2` | 默认只读预检。核对 PCAN、MIT 模式、`IDLE`、七路状态码均为 2、夹爪反馈在 `[0, 0.08] rad` 内及关节停稳。最后一组七路速度绝对值均须 ≤ 0.05 rad/s，静止时读数波动也可能导致拒绝。 |
| 经现场单独授权才可为上述 `safe-home` 命令加 `--execute` | 操作员确认本次闭爪和六轴回零，复检与确认前一致后，仅请求一次官方服务。超时或异常不得重试。 |

回零目标为六个关节的零位。它不会还原上次采样姿态。请求发出后，退出客户端无法取消回位。关于夹爪读数和异常锁定，见[现场复检说明](docs/hand-interaction.md#独立复检与回位)。

### 两个内置空载演示

在已启动官方 B601-RS 控制器并加载同一套 ROS 2 环境的终端运行。默认通道为 `can2`。演示从实时关节角计算目标，可以直接预览和执行。

```bash
python3 -m bayhack.rs demo wrist
python3 -m bayhack.rs demo gripper
```

前一条预览腕轴转动 `0.12 rad`，后一条预览夹爪电机调整 `0.30 rad`。执行时给所选命令加 `--execute`，现场核对净空与目标方向，再手输确认码。每次动作结束后保持该次目标姿态。[演示运行步骤](skills/rebot-b601-rs/references/operator.md#6-运行内置空载演示)

## 7. 手部交互与手眼标定

Gemini 336L 和 Femto Mega 均可用于彩深对齐、双指尖标定采集和 MediaPipe 手掌与腕部预览。用 `python -m bayhack rgbd-check` 先验证彩深输入。虚拟交互目标支持像素半径和深度容差。

**手眼采样只读。** `python -m bayhack.handeye capture` 读取彩深图像与 TF。旧参数 `--gravity-assist` 已禁用。`solve` 和 `verify` 均可离线运行。

在已验收工位可加 `--rs-monitor can2` 核对已有控制器的通道、`IDLE` 及七路反馈。切勿在位置保持时掰动关节。

1. 换姿态前先按小写 **p**，确认窗口显示 `PAUSED` 后，由已验收的独立工位流程换姿态。暂停期间继续监测该通道控制器的反馈来源及七路反馈，允许 `TRAJ_RUNNING` 或 `IDLE`。
2. 确认已回到 `IDLE`、实际停稳后，再按小写 **p** 复核通道并在同一会话恢复采集，重新点选两处指尖。暂停期间退出会保留动作锁。

未暂停时任一臂关节相对本段起点漂移超过 0.025 rad，或全程夹爪开度相对初始值变化超过 0.08 rad，都会触发监测故障并退出采样。已写入样本保留。程序无法制动或托住机械臂。[Jetson 标定与手部交互步骤](docs/hand-interaction.md)

## 开发和回归

```bash
python3 -m unittest discover -s tests -v
```

测试使用本机模拟 HTTP 服务、虚拟相机和小文件。无需真正的模型、GPU 或机械臂。实际板端的 CUDA 编译、权重下载、图像识别和 UVC 设备需要按上面各节验证。

Windows 上可用 Python 3.10 至 3.13 先体验离线演示。已有 NumPy 和 OpenCV 的环境可跳过安装。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-pc.txt
.\.venv\Scripts\python.exe -m bayhack demo --out runs/pc.png
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```
