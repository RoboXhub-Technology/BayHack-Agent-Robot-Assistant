# B601-RS 自动手眼标定与折叠

在 Jetson 仓库根目录运行 `python -m bayhack.auto_capture`。离线演练用[这组 24 个示教点](../examples/b601-virtual-teach-24.json)。真机按现场验收的工位文件运行，操作员在首点选好两个指尖后，**按一次小写 `s` 即确认整轮运动，包括最后的空载闭爪和六轴折叠**。

**若机械臂曾坠落且尚未完成检修，或缺少独立防坠、安全联锁和急停，请保持停机，只做第 1、2 步。** 保留已有动作锁。[坠落风险与停机处理](hand-interaction.md#坠落风险与停机处理)

## 1. 离线演练

```bash
cd ~/ws/BayHack-Agent-Robot-Assistant
python -m bayhack.auto_capture simulate \
  --plan examples/b601-virtual-teach-24.json --fit-count 18 \
  --out runs/rs-sim.json
```

没有桌面时，在命令末尾追加 `--check`。核对采样次序和计数，前 18 个点用于拟合，后 6 个点单独验证。仿真使用合成图像与位姿，结果只适用于虚拟相机。每轮使用新的输出文件名。

## 2. 离线生成待验收草案

```bash
python -m bayhack.auto_capture draft \
  --plan examples/b601-virtual-teach-24.json --fit-count 18 \
  --channel can2 --camera-serial YOUR_CAMERA_SERIAL --official-fold \
  --out runs/rs-draft.json
```

请按实际 PCAN 接口和固定相机序列号填写。草案保留 24 个采样姿态及原顺序，插入过渡点，重新计算运动时间。过渡点和收尾点不采样。`--official-fold` 将空载闭爪和六轴回零列入收尾计划。生成草案不会驱动设备。

核对这份示例的草案摘要。23 次换姿拆成 120 段，六轴计划运动共 360 秒。收尾另有 11 段闭爪和 9 段折臂。闭爪估时 33 秒，折臂计划运动 27 秒。合计约 7 分钟，另需预留逐段停稳和各点采样的时间。

草案中 `commissioned` 为 `false`。即使原 24 点、起点、闭爪和折叠已验收，也要由现场负责人逐段核对**新增过渡点、每段运动和停稳时间、最后一个采样点到闭爪再到折叠的完整路径**。确认连杆、指尖和线缆全程有足够空间，人员与工作区隔离。虚拟示教器无法验证碰撞和承载能力。

`points` 是采样点。`via[i]` 位于 `points[i]` 与 `points[i+1]` 之间。`return_to_fold` 记录完整收尾路径。角度均为弧度，每个点的 `seconds` 表示从该点出发到下一点的六轴轨迹时长。夹爪段的此值只用于估时。目标位置、分段停顿和时长都要与现场验收记录逐一核对。

**仅在上述实际分段路径已独立验收后**，由现场负责人在交互终端登记这份文件。确认码与草案内容绑定。登记只记录现场负责人的确认，不做碰撞检测、不接入硬件、不解除动作锁，也不会覆盖已登记文件。

```bash
python -m bayhack.auto_capture register --channel can2 --draft runs/rs-draft.json
```

真机只读取当前操作账号的 `~/.config/bayhack/b601-rs-calibration.json`。预检和执行都会复核登记时保存的 SHA-256，避免误改点位、顺序或时长。此校验不能证明设备或路径安全。若要换路线，须在停机时归档旧工位文件，对新草案重新验收登记。未验收时请保留草案状态，不要直接复制示教文件或用仿真结果控制真机。

## 3. 在已验收工位做只读预检

只在官方控制器和 TF 发布器已按工位流程正常运行时继续。以下示例假定已装好 [Jetson 采样环境](hand-interaction.md#1-jetson-环境)，ROS 域与控制器一致。先关闭占用相机的 Viewer。

```bash
source /opt/ros/humble/setup.bash
source ~/rebotarm_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42
source .runtime/hand-venv/bin/activate
python -m bayhack.auto_capture preflight --channel can2
```

**机械臂必须已经在第一个采样姿态。** 示例首点名为「点位 07」，六轴依次约为 0°、68°、58°、−32°、0°、85°，夹爪电机为 3.6 rad。程序会拒绝不匹配的起点，不会从任意姿态自动移到首点。若不匹配，停止本轮，按独立验收过的工位流程处理。不要手掰处于位置保持的机械臂。

预检不请求运动。现场仍须检查驱动告警、温度和急停，核对底座与相机位置固定、夹爪空载、路径净空。禁止其他客户端同时控制机械臂。

本入口要求同一台已登记的 USB Orbbec 相机。真实动作全程保留关节与夹爪反馈限位，J2、J3 和夹爪电机下限均为 0 rad。如零位附近出现负反馈，本轮可能被拒绝或中止。请复核现场零位和驱动状态，禁止强推关节或放宽保护。

## 4. 现场执行

**以下入口会请求真实运动。** 请在 Jetson 桌面终端运行，操作员全程值守并能立即使用独立急停。

```bash
python -m bayhack.auto_capture run --channel can2 --execute --out runs/rs-real.json
```

1. 在 OpenCV 窗口依次点击两个指尖内侧各一处纹理清晰、深度连续的固定表面点。避开轮廓、反光和两指之间的空隙。
2. 看到 `Both tips locked - S to start` 后，确认两个标记都落在预期纹理上，复核整个工作区和闭爪区域无人、无障碍物。启动前按 `r` 可以重选。让窗口取得焦点，再按小写 `s` 确认本轮及收尾。窗口进入 `SAMPLE` 后，无需逐点按键。如果终端提示「未启动」，按键不会保留，需等画面和七路反馈重新就绪后由操作员重新确认。
3. 观察采样计数。每个运动子段有 10 秒完成运动并停稳。两采样点之间可包含多个子段，因此一次换姿可能超过 10 秒。到达采样姿态且实测停稳后，另有 10 秒获取一个新样本。程序用实时七路反馈核对姿态，用与彩深图像同步的 `base_link → gripper_end` TF 记录末端位姿。跟踪中断时不会猜测指尖或用指令值补样。
4. 正常完成采样后，按本轮确认的计划回到官方初始折叠姿态。先保持六轴不动，分步将空载夹爪电机目标降至 0 rad，逐段检查从实测位置到目标的闭合量不超过 0.40 rad。再保持闭爪，分段将六轴移至全零。每个闭爪或折臂子段同样限时 10 秒，含到位和停稳。这个时限不能限制夹爪速度或夹持力。收尾依据电机反馈推进，不依赖视觉跟踪。保持隔离，等待实测到位确认。

程序不启动或关闭官方控制器，不切换模式，不主动使能或失能，也不调用不可取消的 `safe_home` 服务。目标依据官方的[先闭爪再回位](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L295-L328)和[六轴零角](https://github.com/Seeed-Projects/reBotArm_control_py/blob/8e185f1225c3e7f2f95a74673aec2a4875088ad0/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L235-L285)，具体路径采用已登记的逐段 Action。折叠后控制器仍在运行，仍有夹伤和失能坠落风险。不要为结束采样而关闭驱动。

停稳后需要至少 6 组不重复的同步 TF，跨度至少 0.35 秒。相机和 TF 计时不因重复帧而重新开始。停稳期间短时深度无效可在本点 10 秒内重试原纹理位置。运动期间持续跟踪，超过 180 ms 缺帧、光流或外观失配等会中止。实际视角、遮挡与柔性指尖变形可能使跟踪提前结束，仿真不能预测实机成功率。

## 5. 离线核对本轮结果

在 `runs/rs-real.json` 中确认 `sequence_complete` 为 `true`、`synthetic` 为 `false`，并核对 18 个拟合样本和 6 个独立验证样本。只看到文件或采样计数达到 24，仍需核对折叠复检是否完成。正常结束后自动求解到 `runs/rs-real-calibration.json` 并退出。仿真报告单独写入 `runs/rs-sim-simulation.json`。如需离线复算，可运行下方命令。

```bash
python -m bayhack.handeye solve runs/rs-real.json --out runs/rs-extrinsics.json
```

查看 `validation_passed` 和[独立验证误差](hand-interaction.md#离线求解)。折叠到位本身不能证明外参精度合格。指尖中点的标定偏移对应采样时的 3.6 rad 开度，换爪、改变开度或移动相机后须复核。

## 取消或故障

- 在 OpenCV 窗口按 `q` 或 `Esc` 请求取消。**有危险时立即按现场急停流程处置。** 软件取消、关闭窗口和终止客户端都不能保证机械臂停止或保持支撑。[夹爪 Action 接受取消](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/ros_actions.py#L248-L271)后，夹爪仍可能继续闭合，不能据此判断它已停止或松开。
- 执行中取消、跟踪丢失、反馈异常或超时，程序不会追加折叠动作。若已经开始折叠，已发出的指令仍可能在执行。不要伸手接臂、直接重试或另发回零命令。
- 保留终端信息、已写入的文件和动作锁。动作锁仅限制本机同账号的后续 BayHack 动作。按[现场复检流程](hand-interaction.md#独立复检与回位)核对设备与防护，勿手动删除锁文件。
