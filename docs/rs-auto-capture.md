# B601-RS 自动手眼标定与折叠

> 版本迁移：本文保留早期部署与故障记录。持久动作锁、手输验证码、验收标志/摘要门禁和自定单段幅度限制已移除；额外 CAN 健康分析改为独立诊断。当前运行方式与保留约束以 [Jetson 桌面程序](jetson-desktop.md) 为准，下面旧版 lock/unlock 和验证码步骤已不适用。

在 Jetson 仓库根目录运行 `python -m bayhack.auto_capture`。离线演练用[这组 24 个示教点](../examples/b601-virtual-teach-24.json)。含展开路径的工位从**闭爪折叠位**启动，首个采样姿态仍为「点位 07」。**真机上按小写 `a` 会开始运动并张爪。** 到位后再点两个指尖，按小写 `s` 授权整轮采样，包含最后的空载闭爪和折叠。

**若机械臂曾坠落且尚未完成检修，或缺少独立防坠、安全联锁和急停，请保持停机，只做第 1、2 步。** 保留已有动作锁。[坠落风险与停机处理](hand-interaction.md#坠落风险与停机处理)

## 1. 离线演练

有异常发热或异响时请保持停机。可先查看[电机健康监测与故障记录](rs-motor-health.md)中的离线演示。真机预检和执行都会自动监听七路 RobStride 反馈，先确认至少 2.2 秒的连续数据，发生监测故障时中止并保留动作锁。无需另开独立监测。

```bash
cd ~/ws/BayHack-Agent-Robot-Assistant
source .runtime/hand-venv/bin/activate
python -m bayhack.auto_capture simulate \
  --plan examples/b601-virtual-teach-24.json --fit-count 18 --from-fold \
  --out runs/rs-sim.json
```

画面出现 `Folded - A to unfold and open` 后按 `a`，等待展开和张爪。进入 `SELECT` 后，分别点击两个橙圈内部。仿真只在初次选点时将点击吸附到圈心，忽略圈外点击或重复选同一指。按 `s` 后由光流跟踪。真机保留实际点击像素，不使用虚拟指尖的位置。

没有桌面时，在命令末尾追加 `--check`，自动完成仿真按键和选点。核对采样次序和计数，前 18 个点用于拟合，后 6 个点单独验证。仿真使用合成图像与位姿，结果只适用于虚拟相机。中途退出也可能留下文件，每轮使用新的输出文件名。

## 2. 离线生成待验收草案

### 已经登记过旧版 24 点路线

在原工位账号下运行以下命令，复用已经登记的相机、CAN、采样点、过渡点和收尾动作。只生成增加了 `approach` 的草案，不改当前工位。

```bash
python -m bayhack.auto_capture add-approach --channel can2 --out runs/rs-fold-draft.json
```

**现场逐段验收新增的闭爪展开和空载张爪路径后**，由负责人在交互终端执行升级。首段和末段是两条不同路径，原先验收过的收尾不能证明展开也安全。

```bash
python -m bayhack.auto_capture register --upgrade --channel can2 --draft runs/rs-fold-draft.json
```

升级只接受原登记数据未变、仅增加展开段的草案。确认后会先在原配置目录保留 `b601-rs-calibration.before-approach.json`，再替换工位文件。完成后跳到第 3 步。普通 `git pull` 不会修改本机登记文件，旧登记继续要求从点位 07 启动。

### 首次登记

```bash
python -m bayhack.auto_capture draft \
  --plan examples/b601-virtual-teach-24.json --fit-count 18 \
  --channel can2 --camera-serial YOUR_CAMERA_SERIAL --from-fold --official-fold \
  --out runs/rs-draft.json
```

请按实际 PCAN 接口和固定相机序列号填写。`--from-fold` 添加启动展开段，`--official-fold` 添加收尾段。草案保留 24 个采样姿态及原顺序，插入过渡点，重新计算运动时间。展开、过渡和收尾阶段不采样。生成草案不会驱动设备。

### 核对示例路径和时间

| 阶段 | 分段 | 计划运动或估计时间 |
|---|---:|---:|
| 闭爪保持，六轴从零位展开到点位 07 | 7 | 21 秒 |
| 六轴保持，空载张爪至 3.6 rad | 12 | 约 36 秒 |
| 24 点间的 23 次换姿 | 120 | 360 秒 |
| 空载闭爪 | 11 | 约 33 秒 |
| 六轴折叠 | 9 | 27 秒 |

共 159 段，另需预留逐段停稳、人工点选和各点采样时间。夹爪 Action 的速度和夹持力不能靠分段估时限制。展开和收尾都必须检查连杆、指尖、线缆与桌面之间的净空。

草案中 `commissioned` 为 `false`。即使原 24 点、起点、闭爪和折叠已验收，也要由现场负责人逐段核对**新增过渡点、每段运动和停稳时间、最后一个采样点到闭爪再到折叠的完整路径**。确认连杆、指尖和线缆全程有足够空间，人员与工作区隔离。虚拟示教器无法验证碰撞和承载能力。

`approach` 从七轴全零开始，到首采点前一个过渡点为止。`points` 是采样点。`via[i]` 位于 `points[i]` 与 `points[i+1]` 之间。`return_to_fold` 记录完整收尾路径。角度均为弧度，每个点的 `seconds` 表示从该点出发到下一点的六轴轨迹时长。夹爪段的此值只用于估时。目标位置、分段停顿和时长都要与现场验收记录逐一核对。

**首次登记仅在上述实际分段路径已独立验收后**，由现场负责人在交互终端登记这份文件。确认码与草案内容绑定。登记只记录现场负责人的确认，不做碰撞检测、不接入硬件、不解除动作锁，普通登记不会覆盖已登记文件。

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

**含展开段时，必须已在闭爪折叠位。** 预检要求六轴绝对值均小于 0.01 rad，J2、J3 不得为负，夹爪反馈为 0 至 0.08 rad。预检不替你把机械臂移到起点。如仍显示「不含自动展开」，当前工位仍是直接从点位 07 开始的旧路线。示例中点位 07 为 0°、68°、58°、−32°、0°、85°，夹爪电机 3.6 rad。

姿态不符且能读取完整反馈时，查看逐轴对照表。偏差为实测减目标，不可直接用作运动指令。若同时出现相机 `Wait for frame timeout` 警告，先看程序中止的具体错误。姿态或开度不符时停止本轮，按独立验收过的工位流程核对零位和反馈。不要手掰处于位置保持的机械臂。

预检不请求运动。现场仍须检查驱动告警、温度和急停，核对底座与相机位置固定、夹爪空载、路径净空。禁止其他客户端同时控制机械臂。

本入口要求同一台已登记的 USB Orbbec 相机。真实动作全程保留关节与夹爪反馈限位，J2、J3 和夹爪电机下限均为 0 rad。如零位附近出现负反馈，本轮可能被拒绝或中止。请复核现场零位和驱动状态，禁止强推关节或放宽保护。

### 折叠位不符时，单独观察静止反馈

仅在控制器已经正常在线、工位已隔离且机械臂处于 MIT / IDLE 时运行。已停机的设备无需为此上电。观测期间不要调整夹爪、触碰机械臂或发送动作。不同手动调整后的快照无法反映同一姿态下的波动。

```bash
python -m bayhack.auto_capture observe-fold --channel can2 --seconds 10
```

默认观察 5 秒，支持 1 至 30 整秒。默认不写文件。需要保留报告时追加 `--out runs/fold-observation-01.json`，请选择新文件名。这条命令读取官方节点参数及七路反馈，无需相机、TF 或已登记的路径，不请求运动，不修改动作锁和工位配置。若已有工位文件，会核对文件与通道。有展开路径时还会对照第一段目标检查起步方向。

| 报告字段 | 读法 |
|---|---|
| 最小值、中位数、最大值、极差 | 保留正负原始反馈，逐轴按新时间戳计数。极差是整个观察期的最大值减最小值。 |
| 速度绝对峰值、速度超限次数 | 每个电机单独统计全程速度绝对值大于 0.05 rad/s 的次数。正负 0.05 rad/s 均在范围内。各轴峰值可能来自不同时间。 |
| 末尾静止条件 | 至少 3 组新反馈，跨度至少 0.35 秒。窗口内六轴各自波动最多 0.008 rad，夹爪最多 0.01 rad。前面发生过变化而末尾已静止时，仍可能出现较大的全程极差。 |
| 折叠位超差次数 | 比较每次读数与原始折叠位要求。若极差很小却持续超差，应核查实际姿态、控制器保持目标及机械零位。 |
| 首段方向 | 实测已越过目标时，直接从该位置发往首段目标会反向。保持停用自动展开，现场复核零位和实际路径。 |

**如何看回位前的联合统计**（JSON 中的 `home_feedback`）

1. 初始读数用于建立时间基准。此后七路时间戳相对上一组都更新才计一组。各路消息可能先后到达，同组不保证在同一时刻采样。只有部分电机更新时，逐轴统计仍会计入新读数。
2. 在位置稳定的组中，程序分别检查该组的夹爪反馈是否超出 `[0, 0.08] rad`、任一路速度绝对值是否超过 0.05 rad/s。仅夹爪超差、仅速度超限、两者同组出现、两者均未出现这四项之和等于位置稳定组数。若没有稳定组，不能判断静止时的情况。
3. 再看连续静止且整个窗口内六轴和夹爪均在回位前允许范围内的组数。哪怕只有一次局部更新显示越界，也要重新积累窗口。这里统计的是回位前的关节限位，六轴可以尚未归零。程序列出这些组中速度超限的组数及对应电机。同组多个电机超限时，组数只加一，相关电机各记一次。

例如，夹爪一直在 `-0.001150 rad` 附近，即使位置很稳定，符合回位前范围的窗口也可能为零。先核对夹爪零位与控制器限位。若夹爪和六轴持续在允许范围内，速度仍频繁超限，请核查相应电机的速度反馈和实际运动情况。观测不能替代[独立回位预检](hand-interaction.md#独立复检与回位)或展开前的折叠位检查。

[Seeed 六轴回零](https://github.com/Seeed-Projects/reBotArm_control_py/blob/8e185f1225c3e7f2f95a74673aec2a4875088ad0/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L235-L285)默认使用 0.01 rad 的停稳阈值。[Seeed 夹爪到位比较](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L608-L612)使用与请求目标的绝对误差。报告以 0 rad 为参照，单独统计落在该版本 `(-0.12, 0.12) rad` 内的读数。控制器当前是否实际请求过闭爪，要另行核实。

**命令成功只表示统计已完成。** 位置稳定与正确回零是两项独立检查。观测报告始终记录 `motion_authorized: false`，不应以统计中位数重设零位或根据报告自动启动。若有反馈中断、状态异常或错误码，停止排查并按现场安全流程处理。

## 4. 现场执行

**以下入口会请求真实运动。** 请在 Jetson 桌面终端运行，操作员全程值守并能立即使用独立急停。

```bash
python -m bayhack.auto_capture run --channel can2 --execute --out runs/rs-real.json
```

1. 已登记展开段时，在 OpenCV 窗口等到 `Folded - A to unfold and open`。核对空载、隔离、急停和路径后按小写 `a`，机械臂立即开始自动分段展开。六轴到达首采点姿态后，夹爪才会分步张开。每段含停稳限时 10 秒。期间不选点、不采样，提前按 `s` 不会排队。
2. 等待 `SELECT`，依次点击两个指尖内侧各一处纹理清晰、深度连续的固定表面点。避开轮廓、反光和两指之间的空隙。等待人工选点的时间不计入单点采样的 10 秒。
3. 看到 `Both tips locked - S to start` 后，确认两个标记都落在预期纹理上，复核整个工作区和闭爪区域无人、无障碍物。启动前按 `r` 可以重选。让窗口取得焦点，再按小写 `s` 确认本轮及收尾。窗口进入 `SAMPLE` 后，无需逐点按键。如果终端提示「未启动」，按键不会保留，需等画面和七路反馈重新就绪后由操作员重新确认。
4. 观察采样计数。每个运动子段有 10 秒完成运动并停稳。两采样点之间可包含多个子段，因此一次换姿可能超过 10 秒。到达采样姿态且实测停稳后，另有 10 秒获取一个新样本。程序用实时七路反馈核对姿态，用与彩深图像同步的 `base_link → gripper_end` TF 记录末端位姿。跟踪中断时不会猜测指尖或用指令值补样。
5. 正常完成采样后，按本轮确认的计划回到官方初始折叠姿态。先保持六轴不动，分步将空载夹爪电机目标降至 0 rad，逐段检查从实测位置到目标的闭合量不超过 0.40 rad。再保持闭爪，分段将六轴移至全零。每个闭爪或折臂子段同样限时 10 秒，含到位和停稳。这个时限不能限制夹爪速度或夹持力。收尾依据电机反馈推进，不依赖视觉跟踪。保持隔离，等待实测到位确认。

程序不启动或关闭官方控制器，不切换模式，不主动使能或失能，也不调用不可取消的 `safe_home` 服务。目标依据官方的[先闭爪再回位](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/hardware_manager.py#L295-L328)和[六轴零角](https://github.com/Seeed-Projects/reBotArm_control_py/blob/8e185f1225c3e7f2f95a74673aec2a4875088ad0/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L235-L285)，具体路径采用已登记的逐段 Action。折叠后控制器仍在运行，仍有夹伤和失能坠落风险。不要为结束采样而关闭驱动。

停稳后需要至少 6 组不重复的同步 TF，跨度至少 0.35 秒。相机和 TF 计时不因重复帧而重新开始。停稳期间短时深度无效可在本点 10 秒内重试原纹理位置。采样点之间换姿时持续跟踪，超过 180 ms 缺帧、光流或外观失配等会中止。实际视角、遮挡与柔性指尖变形可能使跟踪提前结束，仿真不能预测实机成功率。

## 5. 离线核对本轮结果

在 `runs/rs-real.json` 中确认 `sequence_complete` 为 `true`、`synthetic` 为 `false`，并核对 18 个拟合样本和 6 个独立验证样本。只看到文件或采样计数达到 24，仍需核对折叠复检是否完成。正常结束后自动求解到 `runs/rs-real-calibration.json` 并退出。仿真报告单独写入 `runs/rs-sim-simulation.json`。如需离线复算，可运行下方命令。

```bash
python -m bayhack.handeye solve runs/rs-real.json --out runs/rs-extrinsics.json
```

查看 `validation_passed` 和[独立验证误差](hand-interaction.md#离线求解)。折叠到位本身不能证明外参精度合格。指尖中点的标定偏移对应采样时的 3.6 rad 开度，换爪、改变开度或移动相机后须复核。

## 取消或故障

- 在 OpenCV 窗口按 `q` 或 `Esc` 请求取消。**有危险时立即按现场急停流程处置。** 软件取消、关闭窗口和终止客户端都不能保证机械臂停止或保持支撑。[夹爪 Action 接受取消](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarmcontroller/rebotarmcontroller/ros_actions.py#L248-L271)后，夹爪仍可能继续开合，不能据此判断它已停止或松开。
- 按 `a` 后，即使在等待选点时退出，也会保留动作锁。执行中取消、跟踪丢失、反馈异常或超时，程序不会追加折叠动作。若已经开始折叠，已发出的指令仍可能在执行。不要伸手接臂、直接重试或另发回零命令。
- 保留终端信息、已写入的文件和动作锁。动作锁仅限制本机同账号的后续 BayHack 动作。按[现场复检流程](hand-interaction.md#独立复检与回位)核对设备与防护，勿手动删除锁文件。
