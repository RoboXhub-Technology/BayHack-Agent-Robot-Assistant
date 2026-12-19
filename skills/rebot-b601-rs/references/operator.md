# B601-RS 现场接入与动作约定

> 版本迁移：本文保留早期部署与故障记录。持久动作锁、手输验证码、验收标志/摘要门禁和自定单段幅度限制已移除；额外 CAN 健康分析改为独立诊断。当前运行方式与保留约束以 [Jetson 桌面程序](../../../docs/jetson-desktop.md) 为准，下面旧版 lock/unlock 和验证码步骤已不适用。

适用 Seeed Studio reBot Arm B601-RS、标准 RobStride 六轴和电动夹爪、Linux SocketCAN、官方 ROS 2 驱动。当前版本用于隔离工作区内的**空载、单段、有人值守调试**。没有接入真机完成验收，不能保证避碰、停止距离或抓取成功。无夹爪、已换球拍或吸盘的六轴配置缺少第七路反馈，当前版本会拒绝连接。

## 1. 不接硬件也能验证

从 BayHack 仓库根目录运行，Python 3.10+，离线预览不依赖 ROS、OpenCV 或模型。

```bash
bash scripts/test_rs_arm.sh inspect_pose
bash scripts/test_rs_arm.sh retreat
bash scripts/test_rs_gripper.sh open
bash scripts/test_rs_gripper.sh close
python3 -m unittest discover -s tests -p 'test_rs*.py' -v
```

[example.json](example.json) 展示检查姿态、微开夹爪、微闭夹爪和退回四个独立示例。`commissioned=false`，全部数值仅用于验证代码。预览不向机械臂发命令。

## 2. 准备 Jetson 的 ROS 2 环境

参考 [Seeed RS 快速开始](https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/) 和 [官方 RS ROS 2 接入指南](https://wiki.seeedstudio.com/rebot_arm_b601_rs_ros2_integration/)。官方指南主要环境为 Jazzy，以下按 BayHack 的 Ubuntu 22.04 + [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 编写。先装配套的 ROS 2，退出 Conda。仅使用系统 Python。可先在断开机械臂时构建。

```bash
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y git python3-pip python3-colcon-common-extensions \
  ros-humble-control-msgs ros-humble-trajectory-msgs ros-humble-tf-transformations \
  ros-humble-robot-state-publisher ros-humble-rviz2 ros-humble-pinocchio
python3 -m pip install --user --index-url https://pypi.org/simple motorbridge
git clone https://github.com/Seeed-Projects/reBotArmController_ROS2.git ~/rebotarm_ros2
cd ~/rebotarm_ros2
git checkout --detach 4a2b31b569d7856ea310b90f24f7de82374dbc75
mkdir -p third_party
git clone https://github.com/Seeed-Projects/reBotArm_control_py.git third_party/reBotArm_control_py
git -C third_party/reBotArm_control_py checkout --detach 8e185f1225c3e7f2f95a74673aec2a4875088ad0
colcon build --symlink-install --packages-up-to rebotarm_bringup
source install/setup.bash
python3 -c 'import pinocchio, rclpy, motorbridge, rebotarm_msgs.msg'
python3 -m pip show motorbridge
```

首次部署记录下载的 motorbridge 版本、载板 BSP、固件、机械臂编号及零位。已有 ROS 工作区时先检查本地修改和依赖版本，勿覆盖现场配置。若 ARM64 没有匹配的 motorbridge 包，先按 Seeed 支持的 Python 和系统版本处理，暂时只做离线预览。

## 3. 现场人员启动唯一控制器

先固定底座，验收布线、末端、零位、电源、机械限位、急停和断电防坠措施。清空运动与回位区域，隔离人员，确保无负载。禁止同时运行直连 SDK、MotorBridge 调试器、其他轨迹客户端或颠球控制程序。ROS 2 域应只包含该工位可信节点，通信留在本机。以下 export 要在两个终端分别执行。

```bash
source /opt/ros/humble/setup.bash
source ~/rebotarm_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=42
ip -br link
ip -details link show can0
```

通过设备序列号和布线确认接口，本例为 `can0`，速率 1 Mbps。仅在未被占用、设备已隔离且通道确为 DOWN 时由现场人员配置 `sudo ip link set can0 up type can bitrate 1000000`。已在线的总线不要反复 down/up。排除 BUS-OFF、硬件告警和接线问题后再进入下一步。

**以下命令会启动真实硬件。** 上游 `HardwareManager.connect()` 启动控制循环并使能。正常退出路径 `shutdown()` 会调用 `safe_home()`，可能引发运动和夹爪闭合。Ctrl+C、取消 Action 和终止客户端都不能替代物理急停。保持回位路径畅通，提前按现场流程验证启停和断联。

```bash
# 仅现场人员在上述条件齐备时使用，终端 A
ros2 launch rebotarm_bringup bringup.launch.py model:=rs channel:=can0
```

终端 B 进入 BayHack 根目录，加载与终端 A 相同的 ROS 环境和域，只检查已有驱动。

```bash
ros2 node list
ros2 param get /reBotArmController model
ros2 param get /reBotArmController channel
ros2 action list -t
python3 -m bayhack.rs status
```

`status` 不启动、使能、失能或关闭控制器。需要根命名空间中唯一的 `/reBotArmController`、显式 `rs` 和 `rebotarm` 命名空间。读取 `positions`、`velocities`、`codes`、`enabled`、`active`、`state` 和 `errors`。七路顺序始终为 `joint1 … joint6, gripper`，单位为 rad 和 rad/s。实际状态码的含义按 SDK 与固件核实，不能照抄示例。

PEAK PCAN-USB 工位若找不到接口或七路反馈，先运行 `bash scripts/check_rs_can.sh`。脚本核对 USB 绑定、SocketCAN 收发增量、当前 ROS 域与实际发布者。拔插后，按现场停机流程运行 `bash scripts/check_rs_can.sh --recover` 激活识别出的 DOWN 接口，然后用新的 `channel:=canN` 启动控制器。[PCAN-USB 排查与恢复](../../../docs/debug.md#pcan-usb-与-rs-七路反馈排查)

## 4. 配置经过示教的工位

只从现场人员维护的 `~/.config/bayhack/b601-rs.json` 读取真机动作。使用 `mkdir -p ~/.config/bayhack` 创建目录，按示例结构重新编写数据，限制写权限。不要把现场文件提交入库。必须先用厂商流程验证零位、静止点、点间插值路径、工装净空、失联停止和每个夹爪动作。检查独立急停和防夹措施。只有现场负责人验收完毕才能把本机 `commissioned` 置为 `true`。该标志是操作约定，无法代替硬件安全联锁。

| 字段 | 约定 |
| --- | --- |
| `model` / `channel` | `B601-RS` 与实际 `canN`，执行前比对驱动参数 |
| `healthy_codes` | 现场按规格核实的七个健康码，实时反馈必须逐一匹配。驱动可能把缺失底层状态映射为 0，数字匹配本身不能证明电机在线 |
| `poses` | 命名点，每个点含 7 个弧度值。六轴 URDF 范围依次为 ±2.8、0…3.14、0…3.14、±1.57、±1.57、±3.14。第七项为 RS 夹爪电机 0…5 rad，正方向打开。不要使用手指 URDF 的 0…0.05 m |
| `skills` | 可只登记需要的动作，每个动作指定 `from`、`to`。手臂另填整数 `seconds`，夹爪不填时长。每个名字只允许一段 |
| 手臂动作名 | `inspect_pose`、`approach_target`、`lift`、`move_to_tray`、`return_home`、`retreat`。第七项保持不变，目标由本地点位定义，`return_home` 不调用驱动的自动回位服务 |
| 夹爪动作名 | `open_gripper` 和 `close_gripper`。六轴姿态保持不变，使用独立夹爪 Action，名称代表方向，不保证完全开合 |

本项目的空载调试限值为单段每轴位移 ≤ 0.30 rad，时长 2 至 30 秒，平均指令速度 ≤ 0.10 rad/s，单次夹爪电机变化 ≤ 0.5 rad。它们是应用约束，不能代替实际速度、扭矩和碰撞保护。上游夹爪的 `max_effort` 参与堵转判定，未提供可靠的限力或调速保证。不能拿这条命令做带载夹取或人手交接。

## 5. 运行机械臂测试脚本

测试使用已启动的官方控制器。在 Jetson 上打开另一个终端，进入 BayHack 仓库根目录，加载与控制器相同的 ROS 环境和域。以下命令使用第 3 节的示例路径和域。

```bash
source /opt/ros/humble/setup.bash
source ~/rebotarm_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=42
bash scripts/test_rs_status.sh
```

状态脚本读取 `arm_status` 和七路电机反馈，核对官方节点公布的六轴轨迹与夹爪 Action，然后显示该驱动实际使用的 SocketCAN 通道和统计。开始运动测试前，确认 `enabled`、`active` 为 `true`，`state` 为 `IDLE`，`errors` 为空，CAN 速率为 1 Mbps 且总线没有报错。

先对下表所选的动作运行 `--preview`，核对本机示教起点、终点和时长。以观察位为例。

```bash
bash scripts/test_rs_arm.sh inspect_pose --preview
```

确认当前姿态符合起点并清空工作区后，逐条执行所需动作。每条只发送一个 Goal，按终端提示手输一次性确认码。完成并核对下一段的示教起点后再执行下一条。

| 动作 | 命令 | 官方接口 |
| --- | --- | --- |
| 到观察位 | `bash scripts/test_rs_arm.sh inspect_pose --execute` | `/rebotarm/follow_joint_trajectory` |
| 微开夹爪 | `bash scripts/test_rs_gripper.sh open --execute` | `/rebotarm/gripper/command` |
| 微闭夹爪 | `bash scripts/test_rs_gripper.sh close --execute` | `/rebotarm/gripper/command` |
| 退回示教位 | `bash scripts/test_rs_arm.sh retreat --execute` | `/rebotarm/follow_joint_trajectory` |

程序再次核对驱动、起点、静止状态和传感器数据。操作期间不得修改工位文件或启动第二个控制客户端。六轴到位容差为 0.025 rad，夹爪为 0.08 rad，静止速度绝对值 ≤ 0.05 rad/s。测试要求至少一个计划移动的轴在开始时处于到位容差之外。连续三组新反馈、IDLE、无错误及 Action 结果全部通过后，打印 `verified: true`、`start_rad` 和 `final_rad`，供现场对比实测起止角度。真实位移和人员安全仍由现场核对。

- 若机器未到起点，按厂商流程处理，不用临时改写点位或任意回零绕过检查。
- 若发现异常运动，按现场急停流程处置。反馈超过 300 ms、越出检查区间、状态异常或请求超时会终止本次流程。未完成的动作尝试按唯一目标 ID 取消。取消可能失败，且夹爪目标可能持续有效。禁止自动重试。
- 若硬件无响应，即使 ROS 消息时间戳仍更新也要停止使用。上游 `arm_status` 在固定版本为事件型、保留最后值。七路电机消息是 ROS 层的反馈，无法独立证实底层 CAN 数据年龄。
- 停机前确认夹爪和回位空间，按设备和工位验收的停止流程操作。

## 6. 运行内置空载演示

这两个动作直接从当前实测姿态计算目标。运行前使用第 3 节的官方驱动、原装电动夹爪与相同的 ROS 域。默认使用 `can2`，接口名变化时给命令加上 `--channel` 和实际名称。先用第 5 节的状态脚本检查连接，再任选一条预览命令。

| 演示 | 动作 | 只读预览 | 执行 |
| --- | --- | --- | --- |
| 腕轴 | 仅改变 `joint6` 的目标角度，4 秒内转动 `0.12 rad` | `python3 -m bayhack.rs demo wrist` | `python3 -m bayhack.rs demo wrist --execute` |
| 夹爪 | 仅发夹爪电机目标，调整 `0.30 rad` | `python3 -m bayhack.rs demo gripper` | `python3 -m bayhack.rs demo gripper --execute` |

动作优先沿正方向。接近上限时沿负方向微调，夹爪这时会微闭。预览和执行确认都会显示方向、起点和终点。保持空载并清空运动范围，特别是指尖附近。每条命令独立确认，只发送一次 Action，到位后保持目标姿态。

腕轴轨迹只发送六轴目标。夹爪角度按实际反馈显示，执行期间继续检查夹爪是否保持原位。夹爪动作要求夹爪反馈和目标均处于 RS 配置区间 `[0, 5] rad`。如果夹爪回读越界，先按厂家流程核对夹爪零位和限位配置。

预览中的 `stationary_now` 基于当前一组反馈。为 `false` 时可查看 `velocities_rad_s`。执行前会另外检查连续三组反馈，速度绝对值须 ≤ 0.05 rad/s。

演示要求七路 RobStride 电机状态码为 `2`、控制器处于 `IDLE` 且反馈有效。操作员确认后，程序重新订阅反馈并核对刚才显示的起点。`verified: true` 和 `final_rad` 表示软件收到成功结果与到位反馈。RobStride 状态码描述电机模式，故障码由 MotorBridge 单独维护。[MotorBridge 状态与故障码映射](https://github.com/motorbridge/motorbridge/blob/v0.6.1/motor_abi/src/state_ffi.rs)

## 接口依据

- [reBot-DevArm 的 RS 机械模型与关节范围](https://github.com/Seeed-Projects/reBot-DevArm/blob/2ee1ab7526ef9ca1efc143666f9bc5298108d0e0/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf) 和 [RS SDK 配置](https://github.com/Seeed-Projects/reBotArm_control_py/blob/8e185f1225c3e7f2f95a74673aec2a4875088ad0/config/rebotarm_rs.yaml)
- [官方 ROS 2 机型选择与夹爪参数](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarm_bringup/config/rebotarm_hardware.yaml) 和 [驱动启停实现](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py)
- [状态发布](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/ros_publishers.py) 使用 `/rebotarm/arm_status`、`/rebotarm/joints/jointN/state`、`/rebotarm/gripper/state`。`/rebotarm/joint_states` 的手指位移不作为电机角度。
- [动作实现](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/ros_actions.py) 使用 `/rebotarm/follow_joint_trajectory` 和 `/rebotarm/gripper/command`。上游轨迹取消时错误码可能为 0，夹爪未到位时也可能返回成功状态，因此同时校验终态、业务结果与实测反馈。
