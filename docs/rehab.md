# 腕载 Gemini 336L 掌心对准游戏

> 版本迁移：本文保留早期部署与故障记录。持久动作锁、手输验证码、验收标志/摘要门禁和自定单段幅度限制已移除；额外 CAN 健康分析改为独立诊断。当前运行方式与保留约束以 [Jetson 桌面程序](jetson-desktop.md) 为准，下面旧版 lock/unlock 和验证码步骤已不适用。

连接队友的语音模块和网页请看[WebSocket 联调指南](robot-arm-comm.md)。加 `--ws-url` 后，每个目标都等 PC 发来点号。下文介绍不连接网页的独立模式。

B601-RS 保持夹爪开度，六轴换姿并停稳。体验者在机械臂工作区外移动一只手，让**掌心黄点进入画面中心白圈**。默认停留 0.12 秒得一分。难以保持姿势时，按 `1` 切到即时档。登记路线模式由现场操作员点击 `NEXT` 换姿。自主模式按下述规则自动换姿。两种模式都没有固定轮数。

这是非接触的视觉对准游戏。**不要把手伸到夹爪旁。** 腕部相机、语音和画面里检测不到手都无法保证人员安全。真机只用于有独立防护、急停、防坠和操作员值守的已验收工位。程序没有接入硬件联锁信号，也不判断康复疗效。

## 自主康复训练

已有手部环境的 Jetson 先执行 `bash scripts/jetson.sh hand-setup --pose-only`，为现有环境补装人体模型。首次安装运行 `bash scripts/jetson.sh hand-setup`。从空载闭爪、接近折叠位（六轴各 ±8° 内）的姿态启动，体验者留在物理隔离区外。

打开 BayHack Arm，选择 **自主康复训练**，点击 **开始任务**。程序连接或启动控制器，然后打开现有掌心对准小游戏。也可以在控制器已经启动后，从仓库运行 `bash scripts/rehab.sh --autonomous --channel can2`。

1. 程序确认当前反馈及新鲜、同步的无手彩深帧，将六轴移动到 Seeed `home` 的 `[0, 0, 0, 0, 0, 0]`，核验实际到位。夹爪启动前应已闭合，训练期间保持原开度。 [Seeed RS SRDF](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarm_moveit_config/config/rebotarm_rs.srdf)
2. 取得当前视角的新一组无手帧后，生成第一个六轴随机目标。采样范围取官方限位与紧凑训练角度的交集，依次为 J1 ±25°、J2 12–32°、J3 18–45°、J4 ±25°、J5 ±20°、J6 ±35°。程序检查官方速度、加速度和整段轨迹约每 0.01 rad 样点的刚体变换与连杆、末端原点高度，在发令前使用最新实测起点复核。到位后由 MIT 控制器保持。
3. 每次新得一分，收起双手并留在相机画面中。连续至少 0.6 秒、至少四帧检测到一人、无手且彩深同步后，程序才换到下一个目标。新姿态经反馈核验到位后，游戏才开始计下一分。

自主模式跳过额外的停稳等待。发令依据控制器的 MIT / `IDLE` 状态、新鲜反馈和通过检查的轨迹。动作结束后用本次新的 `IDLE` 事件和连续三组七路实际位置确认到位。J2、J3 在 `(-0.01, 0)` rad 的近零反馈按 Seeed 回零判据处理，轨迹命令的下限仍是 0 rad。 [Seeed RS 回零实现](https://github.com/Seeed-Projects/reBotArm_control_py/blob/8e185f1225c3e7f2f95a74673aec2a4875088ad0/reBotArm_control_py/controllers/rebotarm_endpose_controller.py#L235-L285)

相机输入仍须在 150 毫秒内。自主模式按原始采集时间计算识别结果，发令前限 300 毫秒。发令准备期间遇到断帧会重新确认撤手并重新规划。运动中必须持续收到新鲜相机输入和合格的彩深识别，最近一次合格结果距采集最多 450 毫秒。识别到手重新出现时立即中止。

训练区间与正运动学检查覆盖安装面约束。实体外形、线缆、工位障碍和人员位置由现场防护保障。手部重新出现、相机反馈超时、电机或 Action 异常会终止当前训练。可按 Q、Esc，使用桌面“停止任务”，或发送原有语音停止指令。

## 先试真实相机和语音

在 Jetson 桌面进入仓库。关闭其他占用相机的程序。机械臂保持停机并可靠支撑，或按现场流程隔离。首次缺少手部环境时执行 `bash scripts/jetson.sh hand-setup`。之后只需运行

```bash
bash scripts/rehab.sh
```

这会打开 `CAMERA ONLY` 窗口，使用真实 RGB-D 和 ROS 2 语音消息，不访问机械臂。终端会显示相机序列号。多台相机时加 `--orbbec-serial 实际序列号`。脚本默认本机 ROS 域 42，已有环境变量优先。

1. 等画面中央出现白圈和十字。在隔离区外正对相机摊开一只手，保持手腕和四个指根入镜。画面上的黄点指示检测到的掌心，右侧显示掌心距画面中心的像素偏差。
2. 把黄点移入白圈。轻松和标准档用绿色进度弧提示停留进度，即时档进圈就得分。一直不撤手只计一次。手离开画面至少 0.6 秒，等白圈重新出现再开始下一轮。
3. 在另一个终端模拟语音模块，测试窗口能否退出。实际模块应使用同一 ROS 域和网络设置，在游戏已开始监听后发布可靠、非持久的 `std_msgs/msg/String` 消息。发布器若在另一台主机，两端需使用同一个已配置的隔离 ROS 网络。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42
ros2 topic pub --once /bayhack/voice_text std_msgs/msg/String "{data: '停止'}"
```

去掉首尾空白后仅匹配完整的“停止”。“不要停止”“开始”和“下一步”都不会触发操作。窗口内按 `Q`、`Esc`、点击退出或关闭窗口也能结束。语音监听独立于图像推理，但不能保证消息一定送达。**遇到危险使用工位急停。**

### 调整计分难度

看到中心白圈时，可以点击窗口左下角的按钮或按数字键切换。切档保留得分，清空当前停留进度，从切档后拍到的新画面开始判断。该设置在本次运行中有效，包括联机关卡。若经常无意中扫过白圈得分，可选轻松档。

| 按键 | 档位 | 半径占原图短边 | 720p 半径 | 得分条件 |
| --- | --- | --- | --- | --- |
| `1` | 即时 `instant` | 14% | 100.8 像素 | 一帧有效命中 |
| `2` | 轻松 `easy`（默认） | 10% | 72 像素 | 停留 0.12 秒 |
| `3` | 标准 `standard` | 6% | 43.2 像素 | 停留 0.35 秒 |

如果希望每次都从即时档开始，运行 `bash scripts/rehab.sh --difficulty instant`。也可以单独调节停留时间和半径。以下命令使用 0.08 秒和 12%。

```bash
bash scripts/rehab.sh --hold-seconds 0.08 --radius-percent 12
```

`--hold-seconds` 范围为 0 至 5 秒，设为 0 就无需保持。`--radius-percent` 范围为 1 至 40，越大越容易对准。单独指定一项时，另一项沿用所选档位。两项可与 `--ws-url` 和真机参数一起使用。它们只改变计分，手部检测置信度、真机撤手检查和 `NEXT` 确认条件保持不变。

### 中心圈、深度和画面刷新

程序取 MediaPipe 检出的手腕和四个指根的平均位置作为掌心。白圈固定在彩色图像的几何中心。只计算单手，黄点落在圈内或边界上均算命中。手背也可能被识别。

停留时间大于零时，至少需要两帧有效命中。短暂漏检会暂停计时，距上次有效命中不超过 0.30 秒时可以接着累计，漏检时间不计入进度。黄点出圈、检测到两只手或间隔过长会重置进度。每次撤手仍需至少四帧新检测结果。

现场实测手掌距相机约 12 厘米以内可能丢失深度。参考深度低于 12 厘米、缺失或不可靠时显示 `--`，仍可用彩色图计分。若连黄点也消失，请稍微后退，让整只手入镜。中心对准只表示二维位置重合，无法据此推算手到夹爪的间隙。

预览默认最多每秒刷新 20 帧。短暂断帧会保留上一张画面，旧帧不参与计分。可用 `bash scripts/rehab.sh --display-fps 15` 调低刷新上限，允许范围为 10 至 30，不改变识别、计分和运动监测频率。系统有 Pillow 和支持的中文字体（如 Noto Sans CJK）时显示中文提示，否则自动使用英文。

## 用已知工位姿态准备真机路线

**已经有验收好的互动路线文件可直接看下一节。** 仓库中的 [示例 JSON](../examples/rehab-route.draft.json) 只说明格式，不能执行。旧的 24 点标定文件、单独一条 J6 测试记录都不能证明装上相机后能安全走完整条路线。

每个点按 `joint1 … joint6, gripper` 记录七个 rad 读数，最后一项只用于核对。六轴采用项目依据 [Seeed RS URDF](https://github.com/Seeed-Projects/reBot-DevArm/blob/2ee1ab7526ef9ca1efc143666f9bc5298108d0e0/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf) 登记的范围。

| 电机 | 角度范围，rad |
| --- | --- |
| J1 | −2.8 至 2.8 |
| J2、J3 | 0 至 3.14 |
| J4、J5 | −1.57 至 1.57 |
| J6 | −3.14 至 3.14 |

每轮只从当前点已登记的出发方向中等概率选一条，输出六轴目标数组。每段 2 至 30 整秒，各轴单段位移不超过 0.30 rad，单段平均速度不超过 0.10 rad/s。实际起点也要通过检查。限位和平均速度无法覆盖沿途碰撞、瞬时速度、负载、相机支架或线缆的风险，因此不在六个关节的完整区间内独立抽数。

### 从实测快照起草

可以直接使用已有的 `bayhack.rs status` JSON。若由操作员在已验收的独立工位流程中记录姿态，在控制器正常、当前点停稳时运行以下只读命令。每次只记录当前位置。分别在三个点保存为 `center.json`、`left.json`、`right.json`。不要徒手推拉使能中的机械臂。

```bash
source /opt/ros/humble/setup.bash
source ~/rebotarm_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42
mkdir -p runs/rehab
python3 -m bayhack.rs status > runs/rehab/center.json
```

以下示范有三个点，中心能随机去左或右，左右都只回中心。若希望每一轮都能随机选择，需要为每个起点登记多条已核验的出发路径。每个方向、时长都要独立指定。将 `SERIAL` 换成实际相机序列号，方向与时长按本机记录填写。

```bash
python3 -m bayhack.rehab_plan draft \
  --channel can2 --camera-serial SERIAL --start center \
  --status center runs/rehab/center.json \
  --status left runs/rehab/left.json \
  --status right runs/rehab/right.json \
  --edge center left 4 --edge left center 4 \
  --edge center right 4 --edge right center 4 \
  --out runs/rehab/route.draft.json
python3 -m bayhack.rehab_plan validate --plan runs/rehab/route.draft.json
```

`draft` 不覆盖原文件。也可用 `--pose 名称 J1 J2 J3 J4 J5 J6 夹爪`。导入快照时，夹爪反馈须在 −0.5 至 5 rad 内，且与起点相差不超过 0.08 rad，统一登记为起点夹爪值。六轴保留原始读数。至少两个互不混淆的点，任意点间都要有可达的有向路径。

草案固定为 `commissioned: false`。校验工具只检查文件内容。现场负责人需核实相机序列号、通道、载荷、所有起点和终点、每段方向和时长、全程净空、手撤离流程与独立防护。在同一安装状态下完成逐段验收后，方可把对应的正式文件标为 `"commissioned": true` 并放在 `~/.config/bayhack/b601-rs-rehab.json`。不要直接改示例的标记。改变支架、相机、夹爪开度或线缆走向后需要重新核对。

## 运行真机

已有且唯一的官方控制器须在线，七路健康、使能、处于 `mit / IDLE`、无故障锁，实际位置须与登记起点一致。脚本不会启动驱动、解锁、自动靠近起点、动夹爪或回零。保持控制器终端独立运行。

```bash
python3 -m bayhack.rehab_plan validate --plan ~/.config/bayhack/b601-rs-rehab.json
bash scripts/rehab.sh --execute --plan ~/.config/bayhack/b601-rs-rehab.json
```

1. 打开 `LIVE ARM` 窗口后等待检查完成，终端输出下一段的起终点、六轴目标及秒数。
2. 手完全撤离画面与机械臂运动区。彩色和深度图同步有效且连续未检测到手 0.6 秒后才显示 `NEXT`。若提示等待同步深度，请保持净空，等待恢复。操作员亲眼核实人员已隔离、路径和工位净空后点击一次。不能用键盘、手势或语音发起运动。
3. 等待动作成功、控制器返回新的 `IDLE` 且实测停稳，看到对准提示后再让体验者在隔离区外对准。得分后自动选择下一段，再次等待撤手和点击。每次点击只管一段。
4. 收到“停止”即结束游戏，不再发新目标。若有在途动作，只请求取消该动作。取消请求无法保证机械臂已停住。动作结果未确认或出现故障时，后续动作会被锁定，按工位流程处理。不要通过停止控制器终端来退出游戏。
5. 正常停在已登记的点位后，可在下次启动命令末尾添加 `--resume-at left` 等实际点位名。会重新核对当前位置，不会自动去该点，也不会恢复上次得分。

出现“BayHack 动作已锁定”或电机健康复检异常时，游戏不会发令。可对已有报告运行 `python3 -m bayhack.rs_health review 报告目录/health.json` 并按[电机检查说明](rs-motor-health.md)处理。在途发现手、同步彩深超时或控制器异常时，先按现场防护流程确认人员和机械臂状态。
