"""Gemini 336L 腕载相机康复游戏。默认只运行相机，真机每段须人工确认。"""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import random
import sys
import time

from .rehab_arm import RehabArm
from .rehab_level import LevelSession
from .rehab_plan import load_plan
from .rehab_sensor import gemini
from .rehab_stop import StopRequested, listen
from .rehab_view import GameView
from .rs import operator_lock, require
from .rs_guard import check_channel, inhibited, require_unlocked
from .rs_ros import Driver

MODEL = Path(__file__).resolve().parents[1] / ".runtime/hand-models/hand_landmarker.task"
HIT_S, CLEAR_S, GAP_S = .35, .60, .18


class Game:
    """A hit changes the score once. Only a separate, fresh click can start a move."""
    def __init__(self, stream, view, signal, plan=None, *, link=None, initial=None):
        self.stream, self.view, self.signal = stream, view, signal
        self.plan = plan
        self.name = (initial or plan.start) if plan else ""
        self.level = LevelSession(link, plan.start if plan else None) if link else None
        self.rng = random.SystemRandom()
        self.target = ""
        self.pending = None
        self.score = 0
        self.phase = "select"
        self.resume = self.level.phase if self.level else ("check" if plan else "align")
        self.sample = self.shown = None
        self.last_us = -1
        self.last_received = None
        self.arrived = None
        self.next_ui = 0.
        self.opened = time.monotonic()
        self._reset()

    def _reset(self):
        self.since = None
        self.count = 0
        self.progress = 0.
        self.confirmed = False
        if self.phase == "ready":
            self.phase = "clear"

    def _dwell(self, stamp, duration):
        if self.since is None:
            self.since = stamp
        self.count += 1
        self.progress = min(1., (stamp-self.since)/duration, self.count/4)
        return self.progress >= 1.

    def _invalid(self):
        require(self.phase != "moving", "换姿时相机反馈超时或中断")
        self._reset()

    def _level_changed(self):
        self._reset()
        self.score = self.level.score
        self.pending = None
        self.target = self.name
        if not self.plan and self.level.point:
            self.target = f"{self.level.point} / {self.level.total}"
        if self.phase == "select":
            self.resume = self.level.phase
        else:
            self.phase = self.level.phase

    def _commands(self):
        self.signal.check()
        if self.level and self.level.poll(self.name, moving=self.phase == "moving"):
            self._level_changed()

    def _observe(self, sample, now):
        frame, obs = sample.frame, sample.observation
        if (frame.device_us <= self.last_us or not sample.fresh(now)
                or (self.last_received is not None and frame.received_at <= self.last_received)):
            self._invalid()
            return
        if self.last_received is not None and frame.received_at-self.last_received > GAP_S:
            self._invalid()
        self.last_received, self.last_us = frame.received_at, frame.device_us
        self.sample = sample
        if self.phase == "moving" or (self.arrived is not None and frame.received_at <= self.arrived):
            # A frame acquired in transit may finish inference after the Action.
            require(sample.hands == 0, "换姿期间画面出现手部")
            require(obs.tip is not None, "换姿期间绿色尖端丢失")
            return
        if obs.tip is None:
            if self.phase != "select":
                self._reset()
                self.resume, self.phase = self.phase, "select"
            return
        if self.phase == "select":
            self.phase = self.resume
            self._reset()
        if self.phase == "align":
            if sample.hands != 1 or not obs.hit or obs.distance_mm is None or obs.circle is None:
                self._reset()
            elif self._dwell(frame.received_at, HIT_S):
                if self.level:
                    accepted = self.level.hit(obs.palm_depth_mm)
                    self._level_changed()
                    if not accepted:
                        print("网络连接已失效，本次命中未上报。", flush=True)
                        return
                else:
                    self.score += 1
                    self.phase = "clear"
                    self._reset()
                print(f"命中 {self.score} 次，投影偏差 {obs.distance_mm:.1f} mm。请将手撤出运动区。", flush=True)
        elif self.phase in ("clear", "ready"):
            if sample.hands != 0:
                self._reset()
            elif self._dwell(frame.received_at, CLEAR_S):
                if not self.plan:
                    self.phase = "align"
                    self._reset()
                elif self.pending and self.phase != "ready":
                    self.phase = "ready"
                    print("现场确认手已撤离、整段路径净空后，点击 NEXT 执行这一段。", flush=True)

    def poll(self):
        """Called during ROS waits as well as when holding. Never dispatch here."""
        self._commands()
        samples, overflow = self.stream.read()
        if overflow:
            self._invalid()
        now = time.monotonic()
        for sample in samples:
            self._observe(sample, now)
        if self.sample is None:
            require(now-self.opened < 20, "等待 Gemini 336L 同步彩深图像超时")
        elif not self.sample.fresh(now):
            self._invalid()
            require(now-self.last_received < 2., "腕部相机连续两秒无新鲜 RGB-D")
        # HighGUI pumps can stall ROS for milliseconds. Keep perception and
        # cancellation live on every callback and rate-limit drawing only.
        display = self.phase if self.sample and self.sample.fresh(now) else "waiting"
        if now >= self.next_ui or (self.shown and self.shown[1] != display):
            self.next_ui = now+.012
            scene = (self.last_us, display, self.target)
            if self.shown != scene:
                self.view.show(self.sample, display, self.score, self.progress, self.target)
                self.shown = scene
            event = self.view.poll()
            if event and self.sample and self.sample.fresh(time.monotonic()):
                action, xy = event
                if action == "select" and self.phase == "select":
                    try:
                        self.stream.select(self.sample, xy)
                    except ValueError as exc:
                        print(f"请重选绿色尖端，{exc}", flush=True)
                elif action == "next" and self.phase == "ready" and self.pending:
                    self.confirmed = True
        self._commands()
        if self.phase == "moving":
            require(self.sample is not None and self.sample.fresh(time.monotonic()),
                    "换姿时相机画面过期")

    def _choose(self, state):
        if self.level and self.level.returning:
            segment = self.plan.towards_start(self.name, state.positions)
            require(segment is not None, "回程起点与关卡不一致")
            self.target, self.pending = segment
            print(f"本段为回程，最终目的地为登记起点 {self.plan.start}。", flush=True)
        else:
            self.target, self.pending = self.plan.choose(self.name, state.positions, self.rng)
        print(f"下一段 {self.name} → {self.target}，{self.pending.seconds} 秒，六轴目标 rad "
              f"{json.dumps(self.pending.end[:6])}。夹爪保持。", flush=True)
        self._reset()
        if self.phase == "select":
            self.resume = "clear"
        else:
            self.phase = "clear"

    def play(self, arm):
        if not self.level:
            self._choose(arm.hold())
        while True:
            state = arm.hold()
            self.plan.check_pose(self.name, state.positions)
            if self.pending is None and (self.phase == "clear" or
                                         (self.phase == "select" and self.resume == "clear")):
                self._choose(state)
            if self.confirmed:
                self.poll()
                if not self.confirmed or not self.sample.fresh(time.monotonic()):
                    self._reset()
                    continue
                require(self.phase == "ready" and self.pending and self.sample.hands == 0
                        and self.sample.observation.tip is not None, "无法确认本段起步条件")
                self.phase = "moving"
                self._reset()
                final = arm.move(self.pending)
                self.plan.check_pose(self.target, final.positions)
                self.arrived = time.monotonic()
                self.name, self.pending = self.target, None
                if self.level:
                    self.level.reached(self.name)
                    self._level_changed()
                else:
                    self.phase = "align"
                    self._reset()
                if self.phase == "align":
                    print(f"已复检到达 {self.name}，请在隔离区外将掌心圆对准绿色尖端。", flush=True)
                else:
                    print(f"回程已复检到达 {self.name}。", flush=True)
            time.sleep(.002)

    def run(self, driver):
        print("请在画面中点击夹爪最远端的绿色尖端。Q 或 Esc 退出。", flush=True)
        while not self.plan or (not self.level and self.phase != "check"):
            self.poll()
            time.sleep(.004)
        with RehabArm(driver, self.plan.channel, self.poll,
                      check_origin=lambda q: self.plan.check_pose(self.name, q),
                      on_state=self.level.link.state if self.level else None) as arm:
            self.play(arm)


def mirror(driver, link, signal):
    """Observe the controller without access to the game or an Action client."""
    print("仅同步机械臂实测姿态。不开相机，不执行关卡。Ctrl+C 或 ROS 语音停止退出。", flush=True)

    def commands():
        signal.check()
        epoch, requests = link.drain()
        for cmd in requests:
            link.reply(epoch, cmd, False, "monitor_only")

    next_check = time.monotonic() + 1
    last = driver.feedback_stamps()
    while True:
        commands()
        driver.wait(lambda: all(a > b for a, b in zip(driver.feedback_stamps(), last)),
                    .5, "未收到七路新电机反馈，已停止同步", commands)
        if time.monotonic() >= next_check:
            driver.check_sources()
            next_check = time.monotonic() + 1
        last = driver.feedback_stamps()
        state = driver.state()
        link.state(state.positions, state.state == "TRAJ_RUNNING")


def run(args):
    with ExitStack() as stack:
        plan, driver = None, None
        link = None
        if args.ws_url is not None:
            from .arm_link import ArmLink
            link = ArmLink(args.ws_url, device=args.device_id, firmware=args.firmware, hz=args.state_hz)
        if args.mirror is not None:
            require(link and args.plan is None and args.resume_at is None and not args.orbbec_serial,
                    "--mirror 只同步关节，须指定 --ws-url，不能同时指定游戏路线或相机")
            driver = stack.enter_context(Driver())
            check_channel(driver, args.mirror)
            signal = stack.enter_context(listen())
            return mirror(driver, stack.enter_context(link), signal)
        serial = args.orbbec_serial
        if args.execute:
            require(args.plan, "真机须提供 --plan 已验收互动路线")
            plan = load_plan(args.plan)
            if args.resume_at is not None:
                require(args.resume_at in plan.poses, "继续点须为已登记的点位")
            require(not serial or serial == plan.camera_serial, "相机序列号与互动工位不符")
            serial = plan.camera_serial
            stack.enter_context(operator_lock())
            require_unlocked()
            print("真机模式。仅限已验收的腕载工位。人员须始终在隔离区外，空载、急停和独立防护有效。"
                  "每次 NEXT 授权一次实际运动。", flush=True)
            driver = stack.enter_context(Driver())
            # Reject a mismatched station file before starting a guarded session.
            plan.check_pose(args.resume_at or plan.start, driver.state().positions)
        else:
            require(args.plan is None and args.resume_at is None, "仅真机 --execute 接受 --plan 和 --resume-at")
            print("只用真实腕部相机计分，不连接机械臂。", flush=True)
        signal = stack.enter_context(listen(own_ros=driver is None))
        stream = stack.enter_context(gemini(args.model, serial))
        signal.check()
        view = stack.enter_context(GameView(live=bool(plan)))
        if link:
            stack.enter_context(link)
            print("联机模式。等待 PC 发送关卡和点号。原 ROS 停止指令仍可随时退出。", flush=True)
        game = Game(stream, view, signal, plan, link=link, initial=args.resume_at)
        try:
            game.run(driver)
        finally:
            print(f"本轮共命中 {game.score} 次。", flush=True)


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="真机模式，须指定已验收路线")
    mode.add_argument("--mirror", metavar="CAN", help="只读转发实测关节状态，不开相机，不执行动作")
    cli.add_argument("--plan", type=Path, help="B601-RS 康复游戏路线 JSON")
    cli.add_argument("--resume-at", help="从正常退出时的已登记点继续，须与实测一致，不移动到起点")
    cli.add_argument("--orbbec-serial", help="多台相机时指定 Gemini 336L 序列号")
    cli.add_argument("--model", default=MODEL, type=Path)
    cli.add_argument("--ws-url", help="连接康复后端，如 ws://192.168.1.10:8000/ws/arm")
    cli.add_argument("--device-id", default="arm-01", help="握手设备名称")
    cli.add_argument("--firmware", default="bayhack-v0", help="握手版本标识")
    cli.add_argument("--state-hz", default=20, type=int, help="实测关节状态上报频率，10 至 50 Hz")
    args = cli.parse_args(argv)
    try:
        run(args)
        return 0
    except KeyboardInterrupt as exc:
        print(f"{exc or '用户退出'}。不再提交目标。", flush=True)
        if args.execute and inhibited():
            print("动作未确认或存在故障锁。BayHack 已锁定，请按工位流程复检。", file=sys.stderr)
            return 1
        return 0 if isinstance(exc, StopRequested) else 130
    except Exception as exc:
        print(f"康复游戏中止，{exc}", file=sys.stderr)
        return 1
    finally:
        if args.execute:
            print("客户端退出不会使控制器失能。中断时取消请求不保证停住，请按工位流程核对现场。"
                  "没有自动回位。", file=sys.stderr)


if __name__ == "__main__":
    sys.exit(main())
