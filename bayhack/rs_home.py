"""Standalone, attended Seeed B601-RS homing. Never used as an exception handler."""
import json
from math import degrees
import secrets
import sys
import time

from .can_diag import adapters, healthy_link, read_link, usb_devices
from .rs import (ENABLED_CODES, MOTORS, SETTLED_SPEED_RAD_S, TOLERANCE,
                 check_gripper_feedback, operator_lock, require)
from .rs_guard import LATCH, check_channel, check_idle, latch, position_errors, require_unlocked, stationary
from .rs_ros import CONTROLLER_MISSING, DRIVER, PREFIX, Driver, has_unique_controller, status_stamp_ns

HOME = PREFIX + "safe_home"


def can_sample(channel, *, timeout=5):
    adapter = adapters(usb_devices()).get(channel)
    require(adapter is not None, f"未找到 {channel} 对应的 PCAN-USB")
    link = read_link(adapter, timeout=timeout)
    require(healthy_link(link) and link.lower_up and link.rx_berr == link.tx_berr == 0,
            "PCAN 速率、链路、总线状态或错误计数异常")
    return adapter, link


def check_traffic(before, after):
    adapter, a = before
    current, b = after
    require(adapter == current, "PCAN-USB 接口或绑定发生变化")
    require(b.rx > a.rx and b.tx > a.tx, "未确认 CAN 持续收发")
    require((b.rx_errors, b.tx_errors) == (a.rx_errors, a.tx_errors), "CAN 错误计数发生变化")


def check_service(driver):
    driver.check_sources()
    node = driver.node
    nodes = node.get_node_names_and_namespaces()
    require(has_unique_controller(nodes), CONTROLLER_MISSING)
    providers = []
    for name, namespace in set(nodes):
        for endpoint, types in node.get_service_names_and_types_by_node(name, namespace):
            if endpoint == HOME:
                providers.append((name, namespace, types))
    require(providers == [(DRIVER, "/", ["std_srvs/srv/Trigger"])],
            f"未确认 {HOME} 仅由官方控制器提供")


def _joint_delta_deg(positions):
    """Signed six-axis endpoint differences only. Gripper closes separately."""
    return {f"J{i}": round(degrees(-q), 2) or 0.0 for i, q in enumerate(positions[:6], 1)}


def confirm_home(positions, channel):
    require(sys.stdin.isatty() and sys.stderr.isatty(), "回位需要现场操作员在交互终端确认")
    token = f"HOME-{secrets.token_hex(3)}"
    changes = "  ".join(f"{axis} {delta:+.2f}°" for axis, delta in _joint_delta_deg(positions).items())
    print(f"{channel} 当前角度 rad {json.dumps(positions)}。Seeed 将先闭爪再让六轴回零。\n"
          f"六轴角度变化（零位减去实测角度，仅比较起终点，不预测轨迹）\n{changes}\n"
          "只有完成检修、核对电机温度与故障、恢复独立防护、确认空载、人员已隔离、"
          "整段路径及零位已验收、急停可用后，"
          f"才可在 15 秒内手输 {token}。退出客户端不能取消回位。", file=sys.stderr, flush=True)
    started = time.monotonic()
    require(input() == token and time.monotonic() - started <= 15, "未确认或确认已过期")


def _preflight_error(latest, settled, reference):
    """Explain the rejected snapshot without polling ROS again."""
    lines = ["回位前复检未通过，未发送回位请求。以下按未舍入的反馈值判定。"]
    for name, velocity in zip(MOTORS, latest.velocities):
        if abs(velocity) > SETTLED_SPEED_RAD_S:
            lines.append(f"{name} 速度 {velocity:+.6f} rad/s，绝对值上限 {SETTLED_SPEED_RAD_S:g} rad/s")
    lines.extend(position_errors(latest.positions, settled.positions, "静止窗口末次位置"))
    if reference is not None:
        lines.extend(position_errors(latest.positions, reference, "确认前位置"))
    return "\n".join(lines)


def preflight(driver, channel, *, reference=None, adapter=None):
    from std_srvs.srv import Trigger

    check_channel(driver, channel)
    driver.start_health(channel)
    client = driver.node.create_client(Trigger, HOME)
    driver.wait(client.service_is_ready, 2, f"服务不可用 {HOME}")
    check_service(driver)
    before = can_sample(channel)
    require(adapter is None or adapter == before[0], "确认期间 PCAN-USB 发生变化")
    settled = stationary(driver, home=True, reference=reference)
    after = can_sample(channel)
    check_traffic(before, after)
    check_service(driver)
    driver.check_hold()
    latest = driver.state()
    check_idle(latest, home=True)
    if not (latest.settled(settled.positions) and (reference is None or latest.settled(reference))):
        raise ValueError(_preflight_error(latest, settled, reference))
    require(client.service_is_ready(), f"回位服务已离线 {HOME}")
    return latest.positions, client, after


def send_once(driver, client, channel, bus):
    from std_srvs.srv import Trigger

    previous = driver.status
    stamps = driver.feedback_stamps()
    last_check = time.monotonic()

    def monitor():
        nonlocal stamps, bus, last_check
        state = driver.state()
        require(state.state in ("IDLE", "SAFE_HOMING"), "回位期间控制器状态异常")
        state.check(ENABLED_CODES, expected_state=state.state)
        require(state.mode == "mit", "回位期间控制模式发生变化")
        check_gripper_feedback(state.positions[6], (0, TOLERANCE[6]))
        current = driver.feedback_stamps()
        require(all(a >= b for a, b in zip(current, stamps)), "回位反馈时间戳倒退")
        stamps = current
        if time.monotonic() - last_check >= .5:
            check_service(driver)
            current_bus = can_sample(channel)
            check_traffic(bus, current_bus)
            bus = current_bus
            last_check = time.monotonic()
        return state

    # Trigger is not a cancellable Action. A lost reply must never cause a retry.
    driver.check_hold()
    driver.check_health()
    future = client.call_async(Trigger.Request())
    driver.wait(future.done, 22, "回位请求超时", monitor)
    reply = future.result()
    require(reply is not None and reply.success, f"官方回位失败，{getattr(reply, 'message', '无响应')}")
    driver.wait(lambda: driver.status is not previous and driver.status.state_machine == "IDLE",
                2, "回位后未收到新的 IDLE 状态", monitor)
    # Seeed publishes the reliable IDLE event separately from seven best-effort
    # motor topics. A cached motor position can still belong to the approach.
    boundary = max(driver.feedback_stamps())
    idle_stamp = status_stamp_ns(driver.status)
    prior_stamp = status_stamp_ns(previous)
    if prior_stamp is not None:
        require(idle_stamp is not None and idle_stamp > prior_stamp, "回位后 IDLE 时间戳未更新")
    if idle_stamp is None:
        idle_stamp = boundary
    boundary = max(boundary, idle_stamp)

    def fresh_home_feedback():
        state = monitor()
        require(state.state == "IDLE", "回位后控制器已离开 IDLE")
        # Inspect each new joint immediately, even while the others are pending.
        for q, stamp in zip(state.positions[:6], stamps):
            if stamp > idle_stamp:
                require(abs(q) < .01, "六轴尚未实际回到零位")
        return all(stamp > boundary for stamp in stamps)

    driver.wait(fresh_home_feedback, 1, "回位后未收到七路新的电机反馈")
    stationary(driver, home=True, at_zero=True)
    check_traffic(bus, can_sample(channel))
    check_service(driver)
    driver.check_hold()
    final = driver.state()
    check_idle(final, home=True)
    require(final.settled((0.,) * 7) and all(abs(q) < .01 for q in final.positions[:6]),
            "回位末次反馈尚未停稳或到位")
    return final.positions


def run_home(channel, *, execute=False):
    with operator_lock():
        return home_in_session(channel, execute=execute)


def home_in_session(channel, *, execute):
    """Caller holds operator_lock across preflight, confirmation and verification."""
    require_unlocked()
    with Driver() as driver:
        start, _, bus = preflight(driver, channel)
    report = {"channel": channel, "service": HOME, "start_rad": start,
              "target_rad": (0.,) * 7, "joint_delta_deg": _joint_delta_deg(start), "closes_gripper": True}
    if not execute:
        return {**report, "mode": "preview", "verified": False}
    print("健康及回位预检通过。", flush=True)
    confirm_home(start, channel)
    require_unlocked()
    with Driver() as driver:
        _, client, bus = preflight(driver, channel, reference=start, adapter=bus[0])
        require_unlocked()
        require(latch(f"{channel} 官方回位结果未确认，请现场核查"), "已有动作锁")
        try:
            final = send_once(driver, client, channel, bus)
        except BaseException:
            print("回位结果未确认，后续 BayHack 动作已锁定。控制器仍可能在运动。"
                  "请按现场安全流程处理，勿重试。", file=sys.stderr, flush=True)
            raise
    LATCH.unlink()
    return {**report, "mode": "executed", "verified": True, "final_rad": final}
