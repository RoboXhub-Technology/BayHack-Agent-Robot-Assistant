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
sudo apt-get install -y build-essential cmake python3-tk python3-numpy zenity
cd /你的路径/BayHack-Agent-Robot-Assistant
bash scripts/build_desktop.sh --install
```

构建输出 `.runtime/desktop-build/bayhack-arm` 是本机架构的原生 Linux 可执行程序。安装步骤会添加应用菜单项和 `BayHack Arm.desktop` 桌面快捷方式。Ubuntu 若首次显示为普通文件，右键选择一次“允许启动”。以后点击图标即可打开程序，不需要终端或验证码。

这是调用可编辑 Python 源码的原生启动器，运行时需要保留仓库及上述环境。它没有把 ROS、驱动和整个 Python 环境打包进一个独立文件。仓库移动后重新执行安装，或通过 `BAYHACK_ROOT` 指定新路径。

## 验证自主运动

1. 打开 BayHack Arm，填写官方控制器实际使用的通道，例如 `can2`。
2. 如果控制器已经运行，直接使用；否则点击“启动官方控制器”，等其就绪。日志在 `~/.local/state/bayhack/controller.log`。
3. 选择“自主往返验证（J6）”，点击“开始任务”。默认从实测姿态出发，J6 移动约 7 度再返回，每段 4 秒，共 3 轮；靠近上限时自动向内移动。其他五轴与夹爪保持不变。
4. 也可选择“执行六轴目标”，输入 J1…J6 的绝对角度，或选择“读取机械臂状态”。输入单位为度，驱动接口统一使用 rad。

“停止任务”会停止后续目标并请求取消本程序当前轨迹；软件取消不等同于物理急停。关闭窗口同样先结束本程序任务，保持官方控制器运行，避免上游关闭流程中的闭爪、回零、失能。桌面程序启动时不自动回零。

模拟模式不导入 ROS，不连接 CAN，适合开发界面和新增功能：

```bash
python3 -m bayhack.desktop --simulate
python3 -m bayhack.desktop --self-test
```

编译后的程序也接受这两个参数。ROS 环境路径可通过 `BAYHACK_ROS_SETUP`、`BAYHACK_ARM_SETUP` 覆盖，Python 解释器可通过 `BAYHACK_PYTHON` 覆盖。ROS 域默认 42、仅本机，允许用已有环境变量覆盖。桌面参数保存于 `~/.config/bayhack/desktop.json`。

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
