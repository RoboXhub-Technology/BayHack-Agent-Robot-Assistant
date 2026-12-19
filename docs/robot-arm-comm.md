# 康复网页与 Jetson 联调指南

本文适用于登记路线的 v0 联网模式。通过外部服务启动最终版自主康复训练，请使用 [Jetson 远程自主康复接入说明](rehab-remote.md)。

> 版本迁移：本文保留早期部署与故障记录。持久动作锁、手输验证码、验收标志/摘要门禁和自定单段幅度限制已移除；额外 CAN 健康分析改为独立诊断。当前运行方式与保留约束以 [Jetson 桌面程序](jetson-desktop.md) 为准，下面旧版 lock/unlock 和验证码步骤已不适用。

PC 上的语音模块识别“打开第一关”等话语，由**康复系统后端**把意图转换成 `arm.command`。Jetson 主动连接 PC 的 WebSocket 服务，执行关卡逻辑，回传六轴实测角度与命中事件。两端都使用 UTF-8 JSON 文本帧，每帧一个对象。无需让 PC 加入 ROS 域。

## 快速连接

PC 和 Jetson 加入同一可信局域网。以下用 `192.168.1.10` 举例，替换为**运行后端的 PC 局域网 IP**。端口和路径以队友实际部署为准。若使用文档的明文 `ws://`，只在隔离网络使用，限制端口仅对 Jetson 开放。v0 没有应用层认证。客户端也支持有有效证书的 `wss://`。

Jetson 在仓库根目录执行。已有手部环境只需补装一次通信依赖。新装 `bash scripts/jetson.sh hand-setup` 已包含此依赖。

```bash
git pull --ff-only origin main
.runtime/hand-venv/bin/python -m pip install websockets==15.0.1
URL=ws://192.168.1.10:8000/ws/arm
```

下列三种模式一次只开一种。省略 `--ws-url` 时原有独立游戏保持不变。

| 要验证的内容 | Jetson 命令 | 设备行为 |
| --- | --- | --- |
| 网页 3D 机械臂关节映射 | `bash scripts/rehab.sh --mirror can2 --ws-url "$URL"` | 只读取已运行的 Seeed 控制器，上报 `arm.state`。不开相机，关卡请求回复 `monitor_only` |
| 语音关卡和命中 | `bash scripts/rehab.sh --ws-url "$URL"` | 用 Gemini 336L 计分。无机械臂连接，不发送虚构关节数据 |
| 完整真机游戏 | `bash scripts/rehab.sh --execute --plan ~/.config/bayhack/b601-rs-rehab.json --ws-url "$URL"` | 实测角度、相机计分及操作员逐段确认换姿 |

真机的登记路线、起点、独立防护、控制器和健康检查沿用[掌心对准游戏部署说明](rehab.md)。联机不会启动控制器、解除动作锁、控制夹爪或调用官方闭爪回零。所有去程和回程都要由操作员现场确认撤手与路径净空后，单独点击一次 `NEXT`。

### 队友后端还没启动时

仓库提供一个可选 PC 测试服务。已有正式后端就跳过这一步，避免占用相同端口。PC 在仓库根目录运行

```powershell
python -m pip install websockets==15.0.1
python -m bayhack.arm_peer --host 192.168.1.10 --port 8000 --points 3
```

用 Jetson 的**相机计分模式**连接。服务每次握手后都会自动发送第一关和首点。每个点先把手撤离画面 0.6 秒，等白圈出现后，在隔离区外让掌心黄点进入画面中心白圈。默认停留 0.12 秒，按 `1` 可切换为进圈即得分。PC 应打印三次命中和结束确认。只测试关节时，用下列命令替代上面的服务，并让 Jetson 运行 `--mirror can2`。

```powershell
python -m bayhack.arm_peer --host 192.168.1.10 --port 8000 --state-only
```

测试服务默认只监听 `127.0.0.1`，指定 `--host` 才能跨机器连接。一次只接收一个客户端。测试服务不做语音识别，也不包含网页。

## 给后端开发者的消息约定

双方各自维护递增的正整数 `seq`，从 1 开始。每帧填当前 Unix 毫秒时间戳 `ts`，Python 用 `time.time_ns() // 1_000_000`，JavaScript 用 `Date.now()`。命令和心跳共用发送方序号。示意帧的时间和序号请动态生成。

1. 连接建立后 Jetson 先发 `hello`。PC 收到后回 `hello_ack`，兼容草案里无 `seq` 的握手回包。握手前的命令不执行。
2. PC 发送 `start_level`，收到对应的成功 `arm.ack` 后发 `next_point(point_id=1)`。一次只允许一个未命中的点。
3. **进度只按 `arm.touch` 推进。** 收到当前点的触碰事件才发下一点。达到 `total_points` 后发 `stop_level`。每次重开从点号 1 开始。
4. 客户端空闲约 4 秒发 JSON `ping`，也会回复 JSON `pong`。PC 即使一直收到 `arm.state`，也要定期发带 `ts` 的 JSON `ping` 或其他协议消息。仅 WebSocket 底层的控制帧不会刷新应用层计时。接收静默 30 秒判定断线。

| 语音或网页事件 | PC 发送的 action | 必填业务字段 | Jetson 处理 |
| --- | --- | --- | --- |
| 打开第一关 | `start_level` | `level_id`、`total_points`，均为正整数 | 初始化进度。若从其他已登记姿态继续，先安排逐段返回路线起点 |
| 网页给出下一点 | `next_point` | `point_id`，从 1 连续递增 | Jetson 在当前点已验收的出发路径中随机选目标。实际到位且停稳后才开始计分 |
| 重新开始 | `restart_level` | 无 | 保留关卡和总点数，清零进度，撤销旧目标及点击，必要时沿登记路径返回起点。PC 再发点号 1 |
| 结束关卡 | `stop_level` | 无 | 终止计分。停稳时可按登记路径逐段确认返回起点。运动中则请求取消本次动作，退出且不发回程 |

当前版本采用草案第 6 节的**点号由 PC 指定，关节姿态由 Jetson 选择**。不接受远程 `pose`、`joints_target`、坐标或任意关节角指令。起点是工位文件的 `start`，`--resume-at` 仅指定实测当前点。多段回程按登记方向和时长选择总时长最短的路线。回程不会产生触碰事件。

### 示例帧

以下按发送顺序排列。正式程序每次发送一行，替换示例时间戳，两个方向分别计数。

```jsonl
{"type":"hello","seq":1,"ts":1797600000000,"device":"arm-01","firmware":"bayhack-v0","joints":["J1","J2","J3","J4","J5","J6"]}
{"type":"hello_ack","seq":1,"ts":1797600000010}
{"type":"arm.command","seq":2,"ts":1797600000100,"action":"start_level","level_id":1,"total_points":5}
{"type":"arm.ack","seq":2,"ts":1797600000110,"action":"start_level","command_seq":2,"ok":true,"mode":"live","status":"accepted"}
{"type":"arm.command","seq":3,"ts":1797600000200,"action":"next_point","point_id":1}
{"type":"arm.ack","seq":3,"ts":1797600000210,"action":"next_point","command_seq":3,"ok":true,"mode":"live","status":"operator_pending"}
{"type":"arm.state","seq":4,"ts":1797600000250,"joints":{"J1":1.2,"J2":45.3,"J3":60.1,"J4":-3.0,"J5":9.2,"J6":0.0},"moving":false}
{"type":"arm.touch","seq":5,"ts":1797600007200,"point_id":1,"value":0.425}
```

- `arm.ack.ok` 表示指令已被受理。用 `command_seq` 对应 PC 原命令的 `seq`。成功时 `mode` 为 `camera` 或 `live`。状态 `accepted`、`operator_pending`、`return_pending`、`cancel_requested` 分别表示已接收、待现场确认、待回程、请求取消。均不能当作到位或物理停止证明。
- `arm.state.joints` 直接把 Seeed `joint1` 到 `joint6` 的实际弧度值转为度。保持驱动零位和正方向，不含夹爪。网页端需用 `--mirror` 核对 GLB 的骨骼、轴向、正负号和初始偏移。默认目标频率 20 Hz，可加 `--state-hz 10` 至 `--state-hz 50`。慢连接只保留最新状态。可用 `--device-id` 和 `--firmware` 指定握手标识。默认版本指通信客户端。
- `arm.touch` 表示掌心对准画面中心并满足 Jetson 当前的[计分难度](rehab.md#调整计分难度)，每个点只报一次。默认半径为画面短边的 10%，停留 0.12 秒。切换难度无需修改协议。这只表示二维对准，不能证明发生物理接触。**可选字段 `value`** 是掌心到相机的实测深度，单位米。没有可信深度时整项省略，例如 `{"type":"arm.touch","seq":6,"ts":1797600008200,"point_id":2}`。后端应按当前点号推进，不能要求 `value` 存在。
- `ok:false` 时检查 `reason`。常见值有 `no_level`、`level_busy`、`point_busy`、`unexpected_point`、`moving`、`unsupported_fields`、`duplicate_or_out_of_order`。两机时间相差超过 30 秒会收到 `expired_or_clock_skew`，请检查系统时钟与毫秒单位。带合法新序号的过期停止指令仍终止关卡，但不安排回程。

## 停止和断线

- ROS 2 的 `/bayhack/voice_text` 仍然支持本机文本“停止”。它会退出客户端，独立于远程的 `stop_level`。两个入口都不能代替物理急停。
- 空闲或等待时断线，Jetson 撤销当前关卡、待执行动作和旧点击，自动重连。新连接须重新握手、重新开始关卡。不会自动恢复之前的动作。v0 没有触碰事件回执，连接中断时无法保证最后一条已送达，不跨连接重放。
- 换姿时断线或收到结束命令，程序请求取消当前轨迹并退出。动作结果未确认时保留故障锁。按工位流程核实现场状态，不自动重试。
