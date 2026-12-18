# 分段调试与排障

以下命令默认在仓库根目录执行。按“环境 → 图片 → 模型 → 定位 → 模拟 → 测时”的顺序检查，可以把输入问题和推理问题分开。

## Jetson 环境

```bash
bash scripts/jetson.sh doctor
sudo nvpmodel -q
findmnt -T "$PWD"
df -h .
/usr/local/cuda/bin/nvcc --version
```

- **磁盘**　如果 `findmnt` 显示 `mmcblk`，通常还在 eMMC。用 `lsblk -o NAME,SIZE,MODEL,MOUNTPOINTS` 确认 SSD 的实际挂载点，再把仓库放到那个盘。示例脚本没有分区、格式化、刷机、提频或修改功耗操作。
- **缺 nvcc**　确认板卡、载板 BSP 和 NVIDIA 软件源配套。若已有别处的编译器，先 `export CUDACXX=/实际路径/bin/nvcc`。否则用 SDK Manager 补装对应版本的 CUDA Toolkit。官方 JetPack 环境可用 `apt-cache policy nvidia-jetpack` 检查匹配的候选版本，再按需 `sudo apt-get install nvidia-jetpack`。第三方载板遵循厂商 BSP 说明。
- **OpenCV 无法导入**　退出 Conda 或 venv，检查 `which python3` 和 `/usr/bin/python3 -c 'import cv2,numpy'`。脚本用 APT 安装系统 Python 依赖。不要在 Jetson 上使用 Windows 的 requirements 文件。
- **编译中断或内存紧张**　用 `JOBS=2 bash scripts/jetson.sh build` 重试。只编译和下载的一次性入口是 `setup`，单独 `build` 需要已装好编译依赖。源码锁在 `.runtime/llama.cpp-b8157` 的 `2943210c1eaa3fc9cc4f0ac6f0ae5f2ce2350f98`。遇到版本不符，先检查本地修改和未完成的 clone。
- **CUDA 是否生效**　运行 `.runtime/build-b8157/bin/llama-server --list-devices`，检查启动日志是否卸载到 GPU。若仅有 CPU，核对 CMake 输出中的 `GGML_CUDA`、`87`、`nvcc` 和运行时 CUDA 库。用 `tegrastats` 复核推理期间的 GR3D 负载。

## 权重和服务

```bash
bash scripts/jetson.sh list
bash scripts/jetson.sh pull 8b-q4
bash scripts/jetson.sh verify 8b-q4
bash scripts/jetson.sh serve 8b-q4
```

每次 `serve` 会重算 SHA-256。模型文件保存在 `.runtime/models/`。`.part` 长度小于目标大小时继续传输。完整文件校验失败时，检查网络、固定版本与磁盘，把出错的文件移到别处，单独重跑 `pull`。不要同时对同一个目录运行多个下载进程。

### Jetson 访问 Hugging Face 较慢

在能连接 Hugging Face 的 Windows 电脑上，从仓库根目录运行以下命令。仅使用 Python 标准库和系统 `curl.exe`。这一步不需要 OpenCV。

```powershell
python -m bayhack.weights pull 8b-q4
python -m bayhack.weights verify 8b-q4
```

用移动盘或 SCP 把下列文件原样拷到 Jetson 仓库的 `.runtime/models/`。该目录不存在时先执行 `mkdir -p .runtime/models`。

- `Qwen3VL-8B-Instruct-Q4_K_M.gguf`
- `mmproj-Qwen3VL-8B-Instruct-F16.gguf`

Jetson 运行 `bash scripts/jetson.sh verify 8b-q4`。如果还没有构建环境，执行 `setup 8b-q4` 会校验和复用已有文件。APT 和首次获取 llama.cpp 源码仍需要网络。模型服务本身使用本地 GGUF。

### 服务状态

在另一终端执行以下命令。

```bash
python3 -m bayhack health
curl -fsS http://127.0.0.1:8080/health
curl -fsS http://127.0.0.1:8080/v1/models
python3 -m bayhack smoke
```

| 现象 | 检查方法 |
| --- | --- |
| 连接被拒绝 | 确认终端 A 仍在运行。初始校验与加载需时间。端口占用可在两个终端分别执行 `export BAYHACK_PORT=18080` 后重启服务，手工 curl 也改端口 |
| HTTP 503 | 等模型加载完成。持续失败时查看终端 A 的 CUDA 和内存日志 |
| 视觉能力缺失 | 确认服务端启动时传了配套的 `--mmproj`。`health` 会检查 `/props` 的 `modalities.vision` |
| HTTP 400、超时或被截断 | 先跑 `ask --sample`，再用 `--max-side 640` 尝试较小输入。检查模型、服务版本和上下文。不要把截断输出补全后执行 |
| `smoke` 返回 3 | 对比红色方块框与 `[125,333,325,667]`，检查是否把不存在的黄色五角星误报成目标。分别用 `plan --sample --target "红色方块" --out runs/check.png` 和 `plan --sample --target "黄色五角星"` 复核，命令前加 `python3 -m bayhack` |

## USB 彩色相机

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
ls -l /dev/video*
id
python3 -m bayhack capture --camera 0 --out runs/cam0.jpg
```

`--camera N` 在 Jetson 上打开 `/dev/videoN`。用 `v4l2-ctl --list-devices` 找相机实际对应的编号，再检查候选节点是否提供 MJPG、YUYV 等彩色格式。跳过深度、红外和元数据节点。检查其他应用是否占用设备。若设备归 `video` 组且当前用户没有权限，可运行 `sudo usermod -aG video "$USER"` 并重新登录。已能从 Viewer 导出 RGB 图片时，可以用 `--image` 先测试识别。

### Orbbec Gemini 336L

`lsusb -d 2bc5:0807` 显示相机时，说明 USB 已枚举。`lsusb -t` 可以核对实际链路速率。遇到 `can't open camera by index` 时，可以直接用 `--orbbec`，在 Linux 上通过 Orbbec SDK v2 的 LibUVC 后端读取彩色流。测试前关闭 Orbbec Viewer、其他相机节点以及正在取流的颠球程序。尽量用 USB 3 数据线直连 Jetson，以排除扩展坞或线材问题。

如果同一台 Jetson 上已装过 Gemini 颠球项目，可以在 BayHack 仓库根目录直接复用其环境。下例使用复现文档里的安装路径。

```bash
source ~/ws/reBot-Arm-pingpong-gemini336l/.venv-gemini/bin/activate
python -c 'import cv2, pyorbbecsdk as ob; print(cv2.__version__, ob.__version__)'
```

首次安装可在 Ubuntu 22.04、Python 3.10 上为相机单建环境。安装包叫 `pyorbbecsdk2`，模块名为 `pyorbbecsdk`。以下版本与 Gemini 复现环境一致。[Orbbec SDK 2.1.3](https://pypi.org/project/pyorbbecsdk2/2.1.3/)

```bash
sudo apt-get install -y python3-venv libgl1 libglib2.0-0
python3 -m venv .runtime/orbbec-venv
source .runtime/orbbec-venv/bin/activate
python -m pip install "numpy==1.26.4" "opencv-python==4.11.0.86" "pyorbbecsdk2==2.1.3"
python -m pip check
```

单台 USB Orbbec 直接用 `--orbbec`。连接多台时，改用 `--orbbec-serial` 并填写目标相机的序列号。`capture` 单独验证设备和 RGB 输出。后续可以对同一帧问答，或直接用 `ask --orbbec` 取一张新图。

```bash
frame="runs/gemini-$(date +%Y%m%d-%H%M%S).jpg"
python -m bayhack capture --orbbec --out "$frame" &&
  python -m bayhack ask --image "$frame" --question "桌面上有哪些物品？"
```

若 USB 已枚举但 SDK 仍找不到相机，先检查 SDK 自带的 udev 配置。只有缺规则时才执行安装，再拔插相机并用普通用户重试。[Orbbec Linux 安装说明](https://github.com/orbbec/pyorbbecsdk/tree/v2-main#getting-started)

```bash
orbbec_setup="$(python -c 'from importlib.util import find_spec; from pathlib import Path; print(Path(find_spec("pyorbbecsdk").origin).parent / "shared/setup_env.py")')"
python "$orbbec_setup" --check
# 如果检查显示规则缺失，运行厂商配置程序
python "$orbbec_setup"
```

若仍失败，保留 `capture` 的完整报错，并记录 `lsusb -t`、`v4l2-ctl --list-devices` 和 SDK 版本。若能打开设备但彩色帧超时，用 Orbbec Viewer 单开 Color 流检查出图，再关闭 Viewer 重试。

### Orbbec Femto Mega

复用 `bash scripts/jetson.sh hand-setup` 创建的环境。Femto Mega 的 SDK v2 固件要求为 1.3.0 或以上。Linux USB 连接时，SDK 会为 Femto Mega 选 V4L2，为 Gemini 336L 选 LibUVC。网口连接时，先用 Orbbec Viewer 确认相机的 IPv4 地址以及 Jetson 可达性，关闭 Viewer 后再取流。[SDK v2 设备和固件兼容性](https://orbbec.github.io/pyorbbecsdk/source/1_overview/Introduction.html#v2-main-branch) · [Orbbec 网口代码示例](https://github.com/orbbec/pyorbbecsdk/blob/v2-main/examples/beginner/08_net_device.py)

```bash
source .runtime/hand-venv/bin/activate

# 单台 USB 相机
python -m bayhack rgbd-check
python -m bayhack capture --orbbec --out runs/femto-usb.jpg

# 网口相机。示例 IP 换成实测地址
python -m bayhack rgbd-check --orbbec-ip 192.168.1.10
python -m bayhack capture --orbbec-ip 192.168.1.10 --out runs/femto-net.jpg
```

`rgbd-check` 输出设备名、序列号、实际彩色和深度模式、对齐后有效深度像素比例以及深度中位数（mm）。检查时让桌面和物体落在深度相机视野内。若 RGB 正常而彩深对齐超时，用 Viewer 核对 Color 与 Depth 能否同时出图，再记录相机固件和连接方式。网口压缩彩色流的解码由 SDK 的 PyAV 依赖提供。

## PCAN-USB 与 RS 七路反馈排查

遇到 `未收到 RS 七路电机及状态反馈` 时，在 Jetson 的 BayHack 仓库运行以下只读检查。脚本识别 PEAK PCAN-USB `0c72:000c`，从 `peak_usb` 的绑定关系查找实际 `canN`，测量约一秒的收发增量，再检查所选 ROS 域内的官方控制器、配置通道和反馈 topic。脚本沿用终端的 ROS 域，未设置时使用工位默认的 `42` 和本机通信。

```bash
bash scripts/check_rs_can.sh
```

| 检查结果 | 现场操作 |
| --- | --- |
| CAN 为 `UP`、`ERROR-ACTIVE`、1 Mbps，且 RX 增长 | 对照 `[ROS]` 检查控制器是否在运行、域设置、`model:=rs`、`channel` 和缺失的 topic。`ERROR-ACTIVE` 是正常 CAN 状态名 |
| `peak_usb` 尚未注册 | 停机后使用恢复模式加载已安装的内核模块。Jetson 上若只保留了以前编译的文件，用 `--module` 指定它 |
| USB 未枚举，或驱动已注册但无绑定接口 | 按工位流程停机后重新拔插 PCAN-USB，再运行恢复命令 |
| CAN 有发送未见接收，或错误计数持续增长 | 核对机械臂供电、CAN-H/CAN-L 和终端电阻。确认软件配置后，可停机重插 PCAN-USB 复查 |

若普通 `ros2 node list` 能看到控制器，但采样仍报告节点发现错误，在同一采样终端运行 `ros2 node list --no-daemon --spin-time 3`。该命令用新节点查看实时图。若实时图没有控制器，核对两个终端的 ROS 域和本机通信设置。若出现多个同名 `/reBotArmController`，在控制器终端按工位停机流程处理重复实例。采样和 CAN 排障均按实时发现结果校验控制器。

恢复前请按工位流程停机并停止占用 CAN 的程序。Seeed 控制器正常退出可能回位，请先确认回位区净空。恢复模式只激活已识别的 PCAN-USB DOWN 接口并设置 1 Mbps，保留已经 UP 的接口。若接了多只转接器，用 `--channel` 指定实际接口。恢复成功后，按工位流程用脚本报告的 `channel:=canN` 启动官方控制器，再运行只读检查确认 ROS 反馈。

```bash
bash scripts/check_rs_can.sh --recover

# 当前内核没有已安装的模块时，使用本机已编译且与 uname -r 匹配的模块
bash scripts/check_rs_can.sh --recover --module /home/nvidia/peak-build.mN6VFjob/peak_usb.ko
```

模块路径请换成本机实际路径。恢复脚本会核对模块名、当前内核版本和 PCAN-USB 设备别名。需要重建 `5.15.148-tegra` 对应模块时，可参考之前的构建脚本。[peak_usb 构建脚本](https://github.com/RoboXhub-Technology/reBot-Arm-pingpong-gemini336l/blob/12e1b47990a95ba39f7604477e7610ed9faf0a54/tools/build_peak_usb_5_15_148.sh)

## 可重复的时延与质量对比

1. 固定一张照片、目标、输入长边、功耗模式和散热条件，记录 `git rev-parse HEAD`、`bash scripts/jetson.sh doctor` 与 `python3 -m bayhack health`。记录空载状态和模型加载后内存。
2. 终端 C 执行 `mkdir -p runs` 和 `sudo tegrastats --interval 1000 | tee runs/tegrastats-8b.log`。测完按 Ctrl+C。关注 RAM、SWAP、GR3D_FREQ、EMC、温度和降频。
3. 终端 B 运行下列命令。`bench` 每次发送相同的图像和任务，关闭提示缓存请求，预热一轮不计入 P50 和 P95。有服务失败或非法响应时整组返回错误，避免只统计成功请求。

```bash
mkdir -p runs
python3 -m bayhack bench --sample --target "红色方块" --runs 20 > runs/bench-8b.json
python3 -m bayhack bench --image runs/table.jpg --target "蓝色杯子" --runs 20 > runs/table-8b.json
```

4. 终端 A 停服后执行 `bash scripts/jetson.sh pull 4b-q4` 和 `bash scripts/jetson.sh serve 4b-q4`。在终端 B 用同样参数复测，更换报告文件名。对比 `request_p50_ms`、`request_p95_ms`、`median_decode_tok_s` 和每轮目标框。P95 用升序第 `ceil(0.95 × N)` 项，样本太少时波动会很大。
5. 用不同画面做独立验收。把误报空桌、同物多件选错、遮挡仍接受等错误单独计数。`smoke` 只检查两个简单案例，`bench` 的重复成功次数无法替代多场景准确率。

## 模拟臂的边界

`bayhack/planning.py` 从可信的固定步骤生成离散状态。模型返回的 `reason` 只是展示文字，永远不解析为命令。模拟通过不表示实物可抓取。相机可能漏检人手，且推理返回时场景可能已经改变。

标准 B601-RS 六轴和电动夹爪使用[独立控制 Skill](../skills/rebot-b601-rs/SKILL.md)。按[现场手册](../skills/rebot-b601-rs/references/operator.md)先验证拒绝条件，再由现场人员验收空载示教动作。启动和关闭官方驱动均可能引发动作。若驱动未启动，`status` 会失败，程序不会自动启动它。

自由抓取还需深度或其他定位手段、相机内参、手眼外参、工具中心点、抓取姿态与误差验证。独立检查工作区、限位、碰撞、速度、最新一帧与反馈时效、物理急停和人工确认。禁止把归一化框、像素或模型文字直接交给电机。
