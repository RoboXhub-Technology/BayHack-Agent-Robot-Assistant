"""Orbbec 单次挥手互动。默认只预览，真机仅允许已确认的空载 J6 短动作。"""
import argparse
from contextlib import nullcontext
import json
from math import degrees
import os
from pathlib import Path
import sys
import time

from . import rs_guard as guard
from .orbbec import add_orbbec_selection
from .rs import (ENABLED_CODES, MOTORS, TOLERANCE, check_gripper_feedback, confirm,
                 operator_lock, require)
from .rs_demo import plan_demo
from .rs_home import can_sample, check_traffic
from .rs_ros import Driver
from .sequence_arm import ActionPort
from .wave_camera import wave_camera
from .wave_view import WaveView

MODEL = Path(__file__).resolve().parents[1] / ".runtime/hand-models/hand_landmarker.task"


def _preview(camera):
    with WaveView() as view:
        camera.begin(time.monotonic()+60)
        while not camera.display(view, live=False):
            time.sleep(.005)
        camera.require_match()
    return {"mode": "preview", "wave": True, "movement_requested": False}


def _reference(driver, channel, *, from_home=False):
    guard.check_channel(driver, channel)
    driver.check_actions()
    start = guard.stationary(driver, home=from_home, at_zero=from_home)
    return plan_demo("wrist", start.positions)


def _prepare(driver, channel):
    guard.require_unlocked()
    guard.check_channel(driver, channel)
    driver.start_health(channel)
    driver.check_actions()
    bus = can_sample(channel)
    port = ActionPort(driver)
    return bus, port


def _gesture(driver, channel, motion, camera, view, deadline, bus, port, *, from_home=False):
    """The gesture controls timing only. The whole target was confirmed in the TTY."""
    # Window creation can stall the ROS thread on a cold desktop. Refresh all
    # seven axes, then recheck the confirmed pose before accepting a gesture.
    before = driver.feedback_stamps()
    driver.wait(lambda: all(b > a for a, b in zip(before, driver.feedback_stamps())),
                1, "图窗打开后缺少七路新反馈")
    guard.stationary(driver, reference=motion.start, home=from_home, at_zero=from_home)
    driver.check_hold()
    last = driver.feedback_stamps()
    next_check = 0.
    moving_until = None
    status_before = None
    j6 = []

    def supervise():
        nonlocal last, next_check, bus
        moving = moving_until is not None
        if time.monotonic() >= next_check:
            driver.check_sources()
            current = can_sample(channel, timeout=.1)
            check_traffic(bus, current)
            bus = current
            next_check = time.monotonic()+.5
            require(port.available(), "轨迹或取消接口离线")
            require(guard.inhibited() == moving, "动作锁状态改变")
        state = driver.state()
        state.check(ENABLED_CODES, moving=moving)
        require(state.mode == "mit", "控制模式发生变化")
        check_gripper_feedback(state.positions[6], (0, TOLERANCE[6]) if from_home else (-.5, 5))
        if from_home and not moving:
            require(all(abs(q) < .01 for q in state.positions[:6]), "等待手势期间已偏离回零位")
        stamps = driver.feedback_stamps()
        require(all(a >= b for a, b in zip(stamps, last)), "电机反馈时间戳倒退")
        if moving and stamps[5] > last[5]:
            j6.append((stamps[5], state.positions[5]))
        last = stamps
        margins = TOLERANCE if moving else guard.STILL_SPAN_RAD
        for name, actual, a, b, tol in zip(MOTORS, state.positions, motion.start, motion.end, margins):
            if not moving:
                b = a
            require(min(a, b)-tol <= actual <= max(a, b)+tol, f"{name} 偏离本次确认范围")
        wrist = None
        if moving and len(j6) > 1 and max(stamps)-stamps[5] <= 100_000_000:
            origin = j6[0][1]
            wrist = (degrees(j6[-1][1]-origin), degrees(motion.end[5]-origin))
        return camera.display(view, live=True, moving_until=moving_until, wrist_deg=wrist)

    def verify_start():
        state = driver.state()
        guard.check_idle(state, home=from_home)
        if from_home:
            require(all(abs(q) < .01 for q in state.positions[:6]), "挥手发令前已偏离回零位")
        state.check_start(motion, ENABLED_CODES)
        require(abs(state.positions[5]-motion.end[5]) > TOLERANCE[5], "腕轴已在目标范围内")
        return state

    def commit():
        nonlocal status_before, moving_until
        # Called by ActionPort after the CAN queue has caught up. Never
        # retain a pending trigger across an invalid frame or a new lock.
        driver.check_hold()
        start = verify_start()
        j6.append((driver.feedback_stamps()[5], start.positions[5]))
        camera.require_match()
        status_before = driver.status
        moving_until = time.monotonic()+motion.seconds

    guard.require_unlocked()
    require(time.monotonic() < deadline, "本次确认已过期")
    camera.begin(min(deadline, time.monotonic()+20))
    print("请在隔离区外用同一只手依次停在 1、2 圈，经过画面中央。保持到腕轴开始运动。", flush=True)
    driver.wait(supervise, 20, "等待挥手超时，未发令")

    def still_matched():
        require(supervise(), "手势中断，未发令")

    driver.fresh_settled(ENABLED_CODES, motion.start, 1, still_matched)
    driver.check_sources()
    guard.require_unlocked()
    still_matched()
    verify_start()
    view.poll()
    camera.require_match()
    before_motion = bus
    require(guard.latch(f"{channel} 挥手动作结果未确认，请核查工位"), "已有动作锁")
    try:
        # Disk I/O and UI events precede the final CAN and cue freshness checks.
        view.poll()
        port.send(motion, before_send=commit)
        print("已提交一次 J6 动作，请保持隔离。", flush=True)
        driver.wait(port.succeeded, motion.seconds+2, "腕轴动作结果超时", supervise)
        # Seeed publishes IDLE independently of the Action result. Only count
        # fresh settled sets after both have arrived, within the original timeout.
        driver.fresh_settled(ENABLED_CODES, motion.end, 2, supervise, after_status=status_before)
        final = guard.stationary(driver, reference=motion.end, monitor=supervise)
        require(final.settled(motion.end), "腕轴静止复核结束时速度或位置异常")
        driver.check_hold()
        driver.check_sources()
        check_traffic(before_motion, can_sample(channel))
        require(guard.inhibited(), "动作锁丢失")
        return final.positions, j6
    except BaseException:
        try:
            port.cancel()
        finally:
            guard.latch(f"{channel} 挥手动作中断，请核查工位")
            print("动作结果未确认，后续动作已锁定。取消不能保证停止，请按工位安全流程处理。",
                  file=sys.stderr, flush=True)
        raise


def _execute(channel, camera, *, from_home=False):
    with Driver() as driver:
        motion = _reference(driver, channel, from_home=from_home)
    print("仅限已验收、空载、隔离的腕轴路径。确认后，单手依次命中两圈将触发一次动作。"
          "全程保持防坠、隔离联锁和急停可用。", flush=True)
    confirm(motion, channel)
    deadline = time.monotonic()+30
    guard.require_unlocked()
    print("正在复核控制器、七路 CAN 和实测起点，等待窗口出现。", flush=True)
    with Driver() as driver:
        bus, port = _prepare(driver, channel)
        with WaveView() as view:
            final, samples = _gesture(driver, channel, motion, camera, view, deadline, bus, port,
                                      from_home=from_home)
    # A fault during health teardown must not be hidden by an Action success.
    guard.LATCH.unlink()
    # Only observations from this command. Preserve the final reading if
    # several messages share a millisecond. Never interpolate a missing frame.
    by_ms = {(ns-samples[0][0])//1_000_000: angle for ns, angle in samples}
    by_ms[0] = samples[0][1]
    return {"mode": "executed", "channel": channel, "wave": True, "verified": True,
            **motion.summary(), "final_rad": final, "j6_trace": list(by_ms.items())}


def present(wave):
    """Write the projection file only after motion, monitoring and camera teardown."""
    if wave.get("mode") != "executed" or wave.get("verified") is not True:
        return wave
    from .wave_result import save_wave_result
    brief = {key: value for key, value in wave.items() if key != "j6_trace"}
    try:
        path = save_wave_result(wave)
    except (OSError, ValueError) as exc:
        print(f"动作已完成，未能导出结果图，{exc}。无需重新执行动作。", file=sys.stderr)
        return wave
    print(f"J6 实测结果已保存至 {path}", file=sys.stderr)
    return {**brief, "result_file": str(path)}


def check_terminal(execute):
    if execute:
        require(sys.stdin.isatty() and sys.stderr.isatty(), "真机须由操作员在本机终端确认")
    if sys.platform == "linux":
        require(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"), "请在 Jetson 桌面终端运行")


def wave_in_session(channel, *, execute, serial=None, ip=None, from_home=False):
    """Caller owns the operator lock for hardware sessions."""
    if execute:
        guard.require_unlocked()
    check_terminal(execute)
    print("真机模式，腕轴动作尚未授权。" if execute else "仅预览手势，不连接机械臂。", flush=True)
    print("正在打开 Orbbec。单手从左圈到右圈，各停约半秒。Q 或 Esc 退出。", flush=True)
    with wave_camera(MODEL, serial, ip) as camera:
        return _execute(channel, camera, from_home=from_home) if execute else _preview(camera)


def run(args):
    with operator_lock() if args.execute else nullcontext():
        return wave_in_session(args.channel, execute=args.execute,
                               serial=args.orbbec_serial, ip=args.orbbec_ip)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--channel", default="can2", help="官方控制器 CAN 通道，默认 can2")
    parser.add_argument("--execute", action="store_true", help="现场手输确认后允许挥手触发一次空载腕轴动作")
    add_orbbec_selection(parser.add_mutually_exclusive_group())
    args = parser.parse_args(argv)
    try:
        print(json.dumps(present(run(args)), ensure_ascii=False, allow_nan=False, indent=2))
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print(f"挥手互动中止，{exc or type(exc).__name__}", file=sys.stderr)
        if args.execute:
            print("客户端退出不会停止控制器。请核对现场状态，结果不明时按工位急停流程处理。", file=sys.stderr)
        return 130 if isinstance(exc, KeyboardInterrupt) else 1


if __name__ == "__main__":
    sys.exit(main())
