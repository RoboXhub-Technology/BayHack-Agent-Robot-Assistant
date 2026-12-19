# 腕载 Gemini 336L 掌心对准游戏

连接队友的语音模块和网页请看[WebSocket 联调指南](robot-arm-comm.md)。加 `--ws-url` 后，每个目标都等 PC 发来点号。下文介绍不连接网页的独立模式。

B601-RS 保持夹爪开度，六轴换姿并停稳。体验者在机械臂工作区外移动一只手，把画面里**直径 20 mm 的掌心圆**对准绿色夹爪尖端。连续命中 0.35 秒得一分。手撤离后，由现场操作员点击一次 `NEXT`，机械臂才会去下一个随机目标。第一段也需要确认。没有固定轮数。

这是非接触的视觉对准游戏。**不要把手伸到夹爪旁。** 腕部相机、语音和画面里检测不到手都无法保证人员安全。真机只用于有独立防护、急停、防坠和操作员值守的已验收工位。程序没有接入硬件联锁信号，也不判断康复疗效。

## 先试真实相机和语音

在 Jetson 桌面进入仓库。关闭其他占用相机的程序。机械臂保持停机并可靠支撑，或按现场流程隔离。首次缺少手部环境时执行 `bash scripts/jetson.sh hand-setup`。之后只需运行

```bash
bash scripts/rehab.sh
```

这会打开 `CAMERA ONLY` 窗口，使用真实 RGB-D 和 ROS 2 语音消息，不访问机械臂。终端会显示相机序列号。多台相机时加 `--orbbec-serial 实际序列号`。脚本默认本机 ROS 域 42，已有环境变量优先。

1. 让夹爪最远处的绿色尖端始终完整出现在原图内，背景尽量避开其他绿色物体。点击想追踪的那根手指最外端、轮廓鲜明的绿色像素。黄色十字应落在所选位置。发生遮挡或匹配不唯一时按提示重选。
2. 在隔离区外正对相机摊开手，移动掌心圆对准十字。右侧显示 `PROJECTED OFFSET` 投影误差和 `PALM DEPTH` 掌心深度。圆变绿并保持至进度条走满，`SCORE` 增加。一直不撤手只计一次。手离开画面至少 0.6 秒后，相机模式可再得分。
3. 在另一个终端模拟语音模块，测试窗口能否退出。实际模块应使用同一 ROS 域和网络设置，在游戏已开始监听后发布可靠、非持久的 `std_msgs/msg/String` 消息。发布器若在另一台主机，两端需使用同一个已配置的隔离 ROS 网络。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42
ros2 topic pub --once /bayhack/voice_text std_msgs/msg/String "{data: '停止'}"
```

去掉首尾空白后仅匹配完整的“停止”。“不要停止”“开始”和“下一步”都不会触发操作。窗口内按 `Q`、`Esc`、点击退出或关闭窗口也能结束。语音监听独立于图像推理，但不能保证消息一定送达。**遇到危险使用工位急停。**

### 圆的尺寸怎么定

程序读取相机内参、畸变和对齐的深度图。用 MediaPipe 的手腕与四个指根关键点估计掌心，避开绿色遮挡，至少三个位置的有效深度一致时才显示圆。把尖端像素和掌心像素分别投影到同一个掌心深度平面，两者相距不超过 **10 mm** 算单帧命中。计分和撤手均要求至少四帧新数据。

这个距离只描述画面对齐，无需相机到基座的手眼外参，不能代表尖端距皮肤的三维间隙。手背也可能被识别。两只手、缺少有效深度、丢失尖端或图像过期都会影响计分。看不到圆时，先让手腕和四个指根都入镜，保证手处于有效测深范围内。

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

1. 在 `LIVE ARM` 窗口点选绿色尖端。检查通过后，终端输出下一段的起终点、六轴目标及秒数。
2. 手完全撤离画面与机械臂运动区。连续未检测到手 0.6 秒才显示 `NEXT`。操作员亲眼核实人员已隔离、路径和工位净空后点击一次。不能用键盘、手势或语音发起运动。
3. 等待动作成功、控制器返回新的 `IDLE` 且实测停稳，看到对准提示后再让体验者在隔离区外对准。得分后自动选择下一段，再次等待撤手和点击。每次点击只管一段。
4. 收到“停止”即结束游戏，不再发新目标。若有在途动作，只请求取消该动作。取消请求无法保证机械臂已停住。动作结果未确认或出现故障时，后续动作会被锁定，按工位流程处理。不要通过停止控制器终端来退出游戏。
5. 正常停在已登记的点位后，可在下次启动命令末尾添加 `--resume-at left` 等实际点位名。会重新核对当前位置，不会自动去该点，也不会恢复上次得分。

出现“BayHack 动作已锁定”或电机健康复检异常时，游戏不会发令。可对已有报告运行 `python3 -m bayhack.rs_health review 报告目录/health.json` 并按[电机检查说明](rs-motor-health.md)处理。在途发现手、尖端丢失、画面超时或控制器异常时，先按现场防护流程确认人员和机械臂状态。
