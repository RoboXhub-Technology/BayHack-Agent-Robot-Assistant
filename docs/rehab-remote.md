# Jetson 远程自主康复接入

外部 Agent 调用业务服务，由业务服务通过 WebSocket 发起或结束一轮自主康复训练。Jetson 主动连接服务，负责本地训练、检查运动条件和生成六轴目标。游戏退出后，Jetson 的通信进程继续在线，等待下一条命令。

本功能在 `arm-ws-v1` 握手上扩展自主训练消息。对接方需要在自己的 `/ws/arm` 服务上实现下文的扩展消息。基础版服务支持握手、心跳和 `state` 实测反馈。旧的 `scripts/rehab.sh --ws-url` 使用登记路线的 v0 协议。 [v0 联调指南](robot-arm-comm.md)

## Jetson 启动

在有桌面会话的 Jetson 上，从仓库根目录运行。需要已配置的 ROS 2、Seeed 工作区和手部环境。第一次安装手部环境用 `bash scripts/jetson.sh hand-setup`，已安装但缺少 WebSocket 依赖时可在该环境补装 `websockets==15.0.1`。真机运行需符合 [自主康复训练的工位和初始姿态要求](rehab.md#自主康复训练)。

```bash
bash scripts/rehab_remote.sh --allow-remote
```

让 Jetson 和服务电脑加入同一热点。默认地址为 `ws://172.20.10.5:8000/ws/arm`，设备编号为 `arm-01`。热点 IP 变化时，用 `--url ws://实际IP:8000/ws/arm` 指定服务电脑的新地址。现场操作员通过 `--allow-remote` 为本次进程允许远程启动。默认 CAN 通道为 `can2`，其他接口用 `--channel` 指定。

连不上时，在 Jetson 执行 `curl -fsS http://172.20.10.5:8000/api/health`，确认服务返回 `status: ok`。终端会打印实际连接地址，完成 `welcome`、`hello` 和 `ack` 后会显示「康复 WebSocket 已连接」。热点服务使用明文 `ws://` 并省略 `--ca-file`。为兼容旧的启动命令，`wss://172.20.10.5:8000/ws/arm` 在未指定 `--ca-file` 时会改用这个演示服务的明文地址。其他地址按命令指定的协议连接。

## 服务端的报文流程

每条消息是一帧 UTF-8 JSON 文本。WebSocket 建立后，服务发送 `{"type":"welcome","protocol":"arm-ws-v1"}`。Jetson 发来包含 `device_id` 和 B601-RS 型号的 `hello`，服务用 `{"type":"ack","for":"hello","protocol":"arm-ws-v1"}` 完成握手。服务按 `device_id` 将命令发到该设备当前的连接。

| 方向 | 消息 | 行为 |
| --- | --- | --- |
| 服务 → Jetson | `game.start` | 发送唯一的 `request_id`，请求启动一轮训练。 |
| Jetson → 服务 | `game.ack` | `for` 指明命令类型，`ok` 表示是否受理。回执带有效的 `request_id`，可附本轮 `session_id` 或拒绝原因 `reason`。 |
| Jetson → 服务 | `game.state` | `phase` 取 `idle`、`starting`、`ready`、`stopping` 或 `ended`。结束时提供 `reason`，有退出码时提供 `returncode`。正常远程退出另外确认 `returned_home` 与 `controller_closed`。 |
| Jetson → 服务 | `arm.target` | 上报最终校验后的六轴目标，以及目标到位等后续状态。 |
| 服务 → Jetson | `game.stop` | 携带新 `request_id` 和当前 `session_id`，请求结束该轮。 |

```jsonl
{"type":"game.start","request_id":"start-001"}
{"type":"game.stop","request_id":"stop-001","session_id":"<本轮会话 ID>"}
```

服务先等待 `game.ack` 判断受理结果，再根据 `game.state` 推进操作界面。`starting` 可用 `step` 展示所处步骤，例如 `controller_starting`、`camera_starting` 和 `moving_to_first_pose`。`estimated_ready_in_s` 为 `null` 时显示文字进度。首次白圈可计分时会进入 `ready`。折叠和首姿轨迹的名义时长分别为 3 秒和 4 秒，相机初始化、撤手和到位验证会影响开局总时长。得分后连续无手 3 秒用于触发下一次换姿。

收到 `game.start` 后，Jetson 连接或启动 `can2` 上的官方 RS 控制器，读取七路位置和控制状态，并核对动作接口。`controller_ready` 的 `initial_positions_rad` 按 J1–J6、夹爪顺序上报首次实测位置。随后通过自主模式打开游戏。已运行的控制器须是同一 `can2` 上可识别的官方 `rebotarm_bringup` 启动实例，才能由本轮负责正常停机。

```jsonl
{"type":"game.ack","for":"game.start","ok":true,"request_id":"start-001","session_id":"<本轮会话 ID>"}
{"type":"game.state","phase":"starting","step":"moving_to_first_pose","estimated_ready_in_s":6.0,"session_id":"<本轮会话 ID>"}
{"type":"game.state","phase":"ready","step":"scoring","estimated_ready_in_s":0,"session_id":"<本轮会话 ID>"}
{"type":"game.state","phase":"stopping","reason":"remote_stop","step":"returning_to_fold","session_id":"<本轮会话 ID>"}
{"type":"game.state","phase":"ended","reason":"remote_stop","returncode":0,"estimated_ready_in_s":null,"returned_home":true,"controller_closed":true,"restart_pose_ok":true,"session_id":"<本轮会话 ID>"}
```

`arm.target.target_joints` 使用 `J1` 到 `J6`，单位为度。服务用 `session_id` 和 `move_id` 关联同一段轨迹。`planned` 表示 Jetson 已完成校验并准备提交轨迹，`arrived` 表示已通过实测到位核验，`failed` 表示这次动作未完成。`state.joints` 保留基础协议中的实测角度含义。每段目标由 Jetson 根据工位和实测数据生成。

命令回执与流程状态分开处理。连接中断时本地游戏继续运行，重连后服务按最近的流程状态、目标和实测反馈恢复界面。同一 Jetson 进程会在容量有限的缓存中保留命令回执，相同 `request_id` 只用于重试同一条命令。上一轮游戏进程完全退出后才能开始下一轮。当前游戏没有固定轮数，服务可用 `game.stop` 结束一轮，现场也可按游戏窗口中的 `Q` 或 `Esc`。

远程 `game.stop` 会停止计分和下发新的训练目标。有在途目标时先请求取消，并核对控制器已结束上一段动作及七路反馈。界面提示收手，连续 3 秒的同步彩深画面均未检测到手后，程序用实测姿态规划回到官方折叠零位，复核路径并确认到位。游戏关闭窗口、相机和 ROS 客户端，随后正常关闭已核对的官方控制器和启动器。`ended` 上报收尾结果，WebSocket 继续等待下一轮。

如果回位条件不满足或无法确认安全到位，服务会收到失败原因，例如 `return_failed`，程序留待现场处理。回位成功但停机失败时，上报 `controller_shutdown_failed` 与停机结果。现场按 `Q`、`Esc` 或语音停止仍可退出客户端，官方控制器由现场处理。每轮启动要求空载、夹爪接近闭合、六轴距折叠位各在 ±8° 内。紧急情况使用工位急停。 [Jetson 桌面说明](jetson-desktop.md)
