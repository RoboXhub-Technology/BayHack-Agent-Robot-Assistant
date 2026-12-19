# Jetson 桌面机械臂程序

当前真机入口不再使用 `.inhibit` 持久动作锁、`RS/CHECK/HOME/ENABLE/ACCEPT` 验证码、交互终端校验或确认有效期。旧版 `~/.config/bayhack/b601-rs.inhibit` 不再参与执行判断，无需手工删除。路线文件中的 `commissioned` 和 `accepted_sha256` 仅兼容旧数据，不再作为运行许可。

保留的控制约束有明确分工：

| 内容 | 当前行为与来源 |
| --- | --- |
| 六轴角度 | Seeed [RS URDF](https://github.com/Seeed-Projects/reBot-DevArm/blob/2ee1ab7526ef9ca1efc143666f9bc5298108d0e0/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf) 的 J1 ±2.8、J2/J3 0…3.14、J4/J5 ±1.57、J6 ±3.14 rad |
| 速度、加速度 | Seeed [joint_limits_rs.yaml](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarm_moveit_config/config/joint_limits_rs.yaml) 的六轴 1 rad/s、1 rad/s²。旧的 0.30 rad 单段门槛已取消；以五次多项式轨迹校验峰值，50 Hz 采样后交给官方 Action |
| MIT 控制 | 必须使能、控制循环有效，处于 MIT / IDLE，无控制器故障；执行期间允许 TRAJ_RUNNING |
| 运动学 | 使用官方 URDF 的连杆变换；检查有限数值、刚体变换、沿关节路径每 0.01 rad 的连杆和工具原点高度，不允许低于基座安装面 |
| 通信与任务结果 | 校验控制器型号、CAN 通道、反馈来源、反馈时效与 Action 结果；异常结束当前任务，不持久锁定、不自动重试 |
| 并发 | 保留操作系统互斥，防止两个本地程序同时发令；进程退出即释放，无需解锁 |
| 额外 CAN 分析 | 默认不启动原频 CAN 温度、振动、转矩窗口分析；保留 `rs_health` 独立诊断，开发时可用 `Driver(raw_health=True)` 显式启用 |

运动学检查不包含实体自碰撞、线缆和工位障碍物。上游电机故障、温度保护和物理急停保持由官方驱动与硬件处理。

## 在 Jetson 编译、安装

前提是已经安装 ROS 2 Humble 和 Seeed 官方工作区，默认位置为 `/opt/ros/humble`、`~/rebotarm_ros2`，CAN 已由工位配置好。

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake python3-tk python3-numpy python3-yaml zenity
cd /你的路径/BayHack-Agent-Robot-Assistant
bash scripts/build_desktop.sh --install
```

构建输出 `.runtime/desktop-build/bayhack-arm` 是本机架构的原生 Linux 可执行程序。安装步骤会添加应用菜单项和 `BayHack Arm.desktop` 桌面快捷方式。Ubuntu 若首次显示为普通文件，右键选择一次“允许启动”。以后点击图标即可打开程序，不需要终端或验证码。

1080×720 显示器默认打开 960×600 窗口，为桌面面板和标题栏留出空间。开始、停止、读取状态按钮固定显示；任务参数和日志分别滚动，中间分隔条可拖动。六轴目标只在选择对应任务时显示，缩窄窗口会自动换行。

这是调用可编辑 Python 源码的原生启动器，运行时需要保留仓库及上述环境。它没有把 ROS、驱动和整个 Python 环境打包进一个独立文件。仓库移动后重新执行安装，或通过 `BAYHACK_ROOT` 指定新路径。

## 验证自主运动

1. 打开 BayHack Arm，填写官方控制器实际使用的通道，例如 `can2`。
2. 点击“连接 / 启动控制器”。已有实例会被复用；没有实例才启动。程序等待实际 ROS 反馈与 Action 就绪，日志在 `~/.local/state/bayhack/controller.log`。
3. 选择“自主往返验证（J6）”，点击“开始任务”。默认从实测姿态出发，J6 移动约 7 度再返回，每段 4 秒，共 3 轮；靠近上限时自动向内移动。其他五轴与夹爪保持不变。
4. 也可选择“执行六轴目标”，输入 J1…J6 的绝对角度，用“用实测姿态填入六轴目标”复制刚读到的角度。“读取状态”始终可独立使用，不检查运动参数，也不要求控制器已使能。界面输入为度，驱动接口统一使用 rad。

“停止任务”会停止后续目标并请求取消本程序当前轨迹；软件取消不等同于物理急停。关闭窗口同样先结束本程序任务，保持官方控制器运行，避免上游关闭流程中的闭爪、回零、失能。桌面程序启动时不自动回零。

如果要让掌心对准游戏控制换姿，在任务下拉菜单选择“自主康复训练”，然后点击“开始任务”。该项会连接控制器，先到官方折叠零位，再生成第一个随机姿态。之后每新增一分并撤手、身体仍留在相机画面时切换一次。首次使用该模式的现有手部环境运行 `bash scripts/jetson.sh hand-setup --pose-only`。 [自主康复训练](rehab.md#自主康复训练)

模拟模式不导入 ROS，不连接 CAN，适合开发界面和新增功能：

```bash
python3 -m bayhack.desktop --simulate
python3 -m bayhack.desktop --self-test
```

编译后的程序也接受这两个参数。ROS 环境路径可通过 `BAYHACK_ROS_SETUP`、`BAYHACK_ARM_SETUP` 覆盖，Python 解释器可通过 `BAYHACK_PYTHON` 覆盖。新控制器默认 ROS 域 42、仅本机，允许用已有环境变量覆盖。检测到唯一可读取环境的本地控制器时，客户端会先对齐其 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY` 和 `RMW_IMPLEMENTATION`，再创建 ROS 节点；日志会显示修改。桌面参数保存于 `~/.config/bayhack/desktop.json`。

## 更新及 CAN 发送队列故障

本次修复修改的是 Python 与启动脚本。已有快捷方式的用户拉取代码并重新打开应用即可，无需重新编译 C++ 启动器。

控制器进程存在、启动锁被持有，不代表驱动已就绪。不要删除 `controller.lock`；删除文件会让另一个进程绕过现有互斥。`scripts/rs_start.sh controller` 在启动槽占用时会尝试连接已有控制器，连接失败会保留进程并显示原因。

旧版启动器可能把锁传给 `robot_state_publisher`。若控制器已经退出，可用 `sudo fuser -v "$HOME/.config/bayhack/controller.lock"` 和 `ps -p PID -o pid,ppid,args` 核对剩下的 PID。确认它是旧启动留下的状态发布器后，只结束该进程，再启动控制器。新版由外层 `flock` 持锁，ROS 子进程不会继承锁。

若日志同时出现“已使能电机缺少新鲜温度反馈”和 `socketcan write failed: No buffer space available (os error 105)`，说明官方保护未收到足够新鲜的温度反馈，而且其失能请求也可能无法发送。这不是已确认温度超标。CAN 的累计 RX/TX 数量大、错误计数为零，也不能证明当前反馈正常。先按工位急停、防坠和停机流程处理，妥善支撑机械臂并退出旧控制器，随后再配置和启动。

新启动配置从当前安装的官方 `rebotarm_hardware.yaml` 复制生成，只将 RS `overrides.rate` 从默认 500 Hz 调整为 100 Hz；ROS 状态发布采用 30 Hz。原始配置不修改，MIT 增益、SDK 配置、限位、温度保护继续沿用原值。生成文件为 `~/.config/bayhack/rs-desktop-hardware.json`，通过官方 `hardware_config` 启动参数加载。

在 **机械臂已妥善停机且旧控制器已退出** 后，于 Jetson 仓库执行：

```bash
cd ~/ws/BayHack-Agent-Robot-Assistant
git pull --ff-only origin main
sudo apt-get install -y python3-yaml
sudo /usr/bin/python3 -m bayhack.rs_launch prepare-can --channel can2
```

准备命令仅把小于 128 的 CAN 发送队列提高到 128，并复查结果；不重置接口，不改 1 Mbps 位时序，不发电机命令。有控制器进程或启动槽占用时拒绝修改。该设置在接口重建或系统重启后可能恢复默认值；可在工位原有 CAN 初始化配置中设置 `txqueuelen 128`。应用新启动前会检查链路、速率及队列，并给出具体修正命令。

恢复工位运行条件后，打开原有快捷方式，点击“连接 / 启动控制器”，再点“读取状态”。先确认新鲜七路反馈、使能、MIT 模式及无故障，再运行自主往返。应用不会自动重启故障控制器、自动回零或移除官方温度保护。

如果 ROS 状态码仍是全零，读取状态会显示原值。运动时，仅在控制器本身已就绪、实际 CAN 类型 2 反馈持续确认七路运行模式均为 2 且无故障时，才兼容官方 ROS getter 的零占位值。实际 RESET/未使能、缺帧、故障或失效反馈仍会中止；类型 24 主动报告不用于证明运行模式。

## 后续扩展

界面在 `bayhack/desktop.py`，可复用的运动服务和功能列表在 `bayhack/motion_runtime.py`。新增函数并放入 `FEATURES` 即可出现在桌面任务列表：

```python
def my_feature(context):
    q = list(context.state().positions[:6])
    q[5] += 0.1
    context.move_to(q)

# 添加到 FEATURES：
Feature("my-feature", "我的新功能", my_feature)
```

`context.move_to()` 会读取实测起点，执行限位、速度、加速度和运动学检查，并沿用停止处理。Python 功能代码修改后重启应用即可生效；只有改动 C++ 启动器时才需重新编译。

命令行仍支持直接调试：

```bash
bash scripts/rs_move.sh --deg = = = = = 8 --seconds 4 --execute
python3 -m bayhack.rs demo wrist --channel can2 --execute
```

这些入口不再弹出验证码；显式执行参数仍用于区分预览与实际发令。
