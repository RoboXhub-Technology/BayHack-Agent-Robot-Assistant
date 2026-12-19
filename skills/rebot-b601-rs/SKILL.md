---
name: rebot-b601-rs
description: "在 BayHack 仓库中接入和调试 Seeed B601-RS（RobStride、SocketCAN、ROS 2），使用 Jetson 桌面程序验证自主运动，或预览与执行六轴、夹爪动作。"
---

# B601-RS 控制与自主运动

在仓库根目录工作，仅适用于标准六轴加电动夹爪的 B601-RS。官方控制器必须明确选择 `model:=rs`，不混用 DM 型号或 CAN 配置。

当前项目不使用持久动作锁、交互验证码、确认有效期或路线验收许可门禁。旧 `.inhibit` 文件和旧路线中的验收摘要不影响运行。不要恢复旧版的解锁、验证码和逐段审批流程。

主要入口和可扩展接口见 [Jetson 桌面程序](../../docs/jetson-desktop.md)：

- `bash scripts/build_desktop.sh --install`：在 Jetson 编译原生启动器并安装桌面图标。
- `python3 -m bayhack.desktop --simulate`：离线开发。`--self-test` 验证一轮模拟往返。
- 桌面“自主往返验证（J6）”：读取当前实测姿态，按设定次数运动并返回，不依赖相机、手势或示教登记。
- `python3 -m bayhack.rs status`：只读官方控制器状态。
- `bash scripts/rs_move.sh --deg = = = = = 8 --seconds 4 --execute`：直接执行一个六轴目标，无验证码；省略 `--execute` 只预览。
- `python3 -m bayhack.rs demo wrist --channel can2 --execute`：一次腕轴演示。
- `python3 -m bayhack.rs safe-home --channel can2 --execute`：单独请求官方闭爪回零，无验证码，不作为异常处理。
- `python3 -m bayhack.rs_health demo`：独立电机诊断示例。原频 CAN 健康分析不再是运动入口的默认依赖。

保留官方角度、速度和加速度配置、MIT/使能状态、运动学姿态和路径检查、反馈有效性、通信身份与 Action 结果检查。操作系统互斥仅避免并发发令，退出后自动释放。

只有返回 `verified: true` 才报告真机动作到位。模拟结果必须标明模拟；异常或取消不自动重试。停止按钮请求取消本客户端轨迹，关闭窗口保持官方控制器运行。官方驱动退出可能闭爪、回零和失能，因此不通过杀掉控制器处理客户端退出。

新增功能使用 `bayhack/motion_runtime.py` 的 `Feature` 和 `MotionContext.move_to()`，让新目标复用同一套约束与停止处理。
