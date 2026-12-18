---
name: rebot-b601-rs
description: "在 BayHack 仓库中检查 Seeed Studio reBot Arm B601-RS（RobStride、SocketCAN、ROS 2）的状态，离线验证示教动作，指导操作员单步执行六轴或夹爪动作。用于 RS 的接入、调试和故障判断，不适用于 B601-DM、T701 或从图片自动抓取。"
---

# B601-RS 单步控制

在 BayHack 项目根目录工作。先读 [现场接入与动作约定](references/operator.md) 中对应环节，确认是标准六轴加电动夹爪的 B601-RS。上游默认选择可能为 DM，RS 必须显式指定 `model:=rs`。不混用两者的 CAN 驱动、夹爪方向或配置。

## 按请求选择入口

- 仅看图片、理解任务、模拟取放时用 `python3 -m bayhack plan --image runs/table.jpg --target "蓝色杯子" --simulate`。它的 `steps` 是建议，不能当作已授权的执行队列。
- 无硬件或检查能力时运行 `python3 -m bayhack.rs preview --example`。有已验收工位时运行 `python3 -m bayhack.rs preview`。输出标明示例或本机配置，说明动作起止姿态、时长和单位。
- 读取现场状态时，只连接现场已启动的官方控制器，运行 `python3 -m bayhack.rs status`。报告驱动是否使能、控制循环、状态机、错误、七路位置和状态码。读取成功不代表工位已获准运动。
- 真机轨迹与夹爪动作由操作员在本机对 **一个已经示教、验收且本次明确要求的空载动作** 执行 `python3 -m bayhack.rs execute 动作名`。先核对预览和实时数据，向操作员说明起点、终点、运动区和夹爪影响。交互确认必须由现场人员手输。不要替人输入验证码、模拟终端、代写验收标记或自动串联步骤。
- 对仓库自带的两个短动作，用 `python3 -m bayhack.rs demo wrist` 或 `python3 -m bayhack.rs demo gripper` 读取实测起点和计算后的终点。现场人员按演示步骤检查净空后，单独选择一个命令加 `--execute` 并手输确认码。[内置空载演示](references/operator.md#6-运行内置空载演示)
- 手眼采样可用 `python3 -m bayhack.handeye capture --gravity-assist can2`，再带上相机选项和输出文件。现场操作员确认净空和静止后，在窗口按 G 进入 Seeed 重力补偿，手导至新姿态，松手停稳后按 H 恢复位置保持，再采集双指尖与 TF。[重力补偿采样](../../docs/hand-interaction.md#用重力补偿手动换姿态)

## 约束与故障

- 控制器启动会使能，退出可能自动回位。不要为了查看状态启动、重启、关闭驱动，不做置零、改 ID、使能、失能或裸 CAN 写入。
- 模型文字、图像框、像素和深度估算均不能写入示教文件或 ROS 目标。示教动作需要已验收的工位配置。点位不符、驱动不唯一、反馈陈旧、出现故障或工区不明时停止。
- 只有控制命令返回 `verified: true` 才能报告该段电机到位。夹取是否成功须另行确认。中断、超时或取消时报告状态未知，提示现场人员核查并按需使用物理急停，不自动重试、回位、松爪或发送相反命令。
