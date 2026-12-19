"""Gemini 336L 腕载相机康复游戏，支持相机计分、登记路线和自主换姿。"""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import random
import re
import sys
import time

from .rehab_arm import RehabArm, SceneNotReady
from .rehab_level import LevelSession
from .rehab_plan import load_plan
from .rehab_sensor import AUTONOMOUS_RESULT_AGE_S, Sample, gemini
from .rehab_stop import StopRequested, listen
from .rehab_view import GameView
from .rehab_vision import Observation, PRESETS, Scoring
from .rgbd import Frame, MAX_FRAME_AGE_S
from .rs import operator_lock, require
from .rs_guard import check_channel
from .rs_ros import Driver

MODEL = Path(__file__).resolve().parents[1] / ".runtime/hand-models/hand_landmarker.task"
CLEAR_S, GAP_S = .60, .18
AUTONOMOUS_WITHDRAWAL_S = 3.
GAME_GAP_S = .30
DISPLAY_GRACE_S = .45
AUTONOMOUS_VISION_RECOVERY_S = 12.
AUTONOMOUS_RESULT_GAP_S = .30
AUTONOMOUS_MOVING_AGE_S = .45
MOTION_PHASES = ("moving", "verifying")


class FinishTraining(Exception):
    """An orderly remote exit, distinct from a local interrupt or a fault."""


class Game:
    """A hit changes the score once. Each live mode has its own dispatch condition."""
    def __init__(self, stream, view, signal, plan=None, *, link=None, initial=None,
                 display_fps=20, scoring=PRESETS["easy"], autonomous_channel=None, report=None,
                 finish_requested=None):
        self.stream, self.view, self.signal = stream, view, signal
        self.scoring = scoring
        self.changed_at = None
        self.plan = plan
        self.autonomous_channel = autonomous_channel
        self.report = report if autonomous_channel is not None else None
        self.finish_requested = finish_requested
        self.return_deadline = None
        self.ready_reported = False
        self.awaiting_send = False
        self.hand_during_verification = False
        self.vision_waiting = False
        self.withdraw_after = None
        self.name = (initial or plan.start) if plan else ""
        self.level = LevelSession(link, plan.start if plan else None) if link else None
        self.rng = random.SystemRandom()
        self.target = ""
        self.pending = None
        self.score = 0
        self.phase = self.level.phase if self.level else ("check" if self.live else "align")
        self.sample = self.last_pair = None
        self.shown = self.presented = None
        self.last_us = -1
        self.last_received = None
        self.arrived = None
        self.arrived_epoch = None
        self.next_paint = self.next_events = 0.
        self.paint_period = 1. / display_fps
        self.opened = time.monotonic()
        self._reset()

    @property
    def live(self):
        return self.plan is not None or self.autonomous_channel is not None

    def _reset(self):
        self.since = None
        self.count = 0
        self.last_hit = None
        self.hit_time = 0.
        self.paused = False
        self.progress = 0.
        self.confirmed = False
        if self.phase in ("ready", "auto_ready"):
            self.phase = "clear"

    def _clearance(self, stamp, *, seconds=CLEAR_S):
        if self.since is None:
            self.since = stamp
        self.count += 1
        self.progress = min(1., (stamp-self.since)/seconds, self.count/4)
        return self.progress >= 1.

    def _keep_progress(self, stamp):
        # A low frame rate may affect scoring or rearming a camera-only
        # round. Never extend a live arm's clearance or motion watchdog.
        if self.phase == "align":
            previous = self.last_hit
        elif self.phase == "clear" and not self.live:
            previous = self.last_received
        else:
            return False
        return previous is not None and 0 <= stamp-previous <= GAME_GAP_S

    def _aligned(self, sample):
        """Only fresh, single-hand observations in the displayed circle can score."""
        obs, stamp = sample.observation, sample.frame.received_at
        if self.changed_at is not None and stamp <= self.changed_at:
            return False  # Still in the detector when the operator changed difficulty.
        if self.last_hit is not None and not self._keep_progress(stamp):
            self._reset()
        if sample.hands == 0 or (sample.hands == 1 and obs.palm is None):
            self.paused = True  # Retain short-term progress, credit no time for a missed hand.
            return False
        height, width = sample.frame.bgr.shape[:2]
        if sample.hands != 1 or not obs.inside(width, height, self.scoring):
            self._reset()
            return False
        if self.last_hit is not None and not self.paused:
            # A slow camera may still deliver two fresh images. Bound the
            # contribution of each interval and never advance on a UI refresh.
            self.hit_time += min(stamp-self.last_hit, MAX_FRAME_AGE_S)
        self.paused = False
        self.last_hit = stamp
        self.count += 1
        hold = self.scoring.hold_seconds
        self.progress = min(1., self.hit_time/hold) if hold else 1.
        return hold == 0 or (self.count >= 2 and self.hit_time + 1e-9 >= hold)

    def _invalid(self):
        if self.awaiting_send:
            raise SceneNotReady("发令前视觉帧中断，需重新确认撤手")
        require(self.phase not in MOTION_PHASES, "换姿时相机反馈超时或中断")
        self._reset()

    def _fresh(self, sample, now, *, in_transit=False):
        if self.autonomous_channel is None:
            return sample.fresh(now)
        limit = AUTONOMOUS_MOVING_AGE_S if in_transit else AUTONOMOUS_RESULT_AGE_S
        return sample.fresh(now, max_age=limit)

    def _level_changed(self):
        self._reset()
        self.score = self.level.score
        self.pending = None
        self.target = self.name
        if not self.plan and self.level.point:
            self.target = f"{self.level.point} / {self.level.total}"
        self.phase = self.level.phase

    def _commands(self):
        self.signal.check()
        if self.return_deadline is not None:
            require(time.monotonic() < self.return_deadline, "退出回折叠位超时")
        elif self.finish_requested is not None and self.finish_requested():
            raise FinishTraining
        if self.level and self.level.poll(self.name, moving=self.phase == "moving"):
            self._level_changed()

    def _watch_motion_hands(self, hands):
        if hands == 0:
            return
        require(self.phase == "verifying", "换姿期间画面出现手部")
        if not self.hand_during_verification:
            print("到位核验期间识别到手部，请继续收手，等白圈出现后再开始。", flush=True)
        self.hand_during_verification = True

    def _before_arrival(self, frame):
        return (self.arrived is not None and frame.received_at <= self.arrived
                or self.arrived_epoch is not None and frame.host_epoch_s is not None
                and frame.host_epoch_s <= self.arrived_epoch)

    def _observe(self, sample, now):
        frame, obs = sample.frame, sample.observation
        before_arrival = self._before_arrival(frame)
        if self.autonomous_channel is not None and before_arrival:
            return  # Old inference cannot affect scoring, clearance or a later goal.
        fresh = self._fresh(sample, now)
        if self.autonomous_channel is not None and self.phase in MOTION_PHASES and not fresh:
            # A late result cannot renew visual authorization. An observed
            # hand is still handled, and the last accepted pair stays on deadline.
            self._watch_motion_hands(sample.hands)
            return
        if (not obs.valid or frame.device_us <= self.last_us or not fresh
                or (self.last_received is not None and frame.received_at <= self.last_received)):
            self._invalid()
            return
        gap = AUTONOMOUS_RESULT_GAP_S if self.autonomous_channel is not None else GAP_S
        if (self.last_received is not None and frame.received_at-self.last_received > gap
                and not self._keep_progress(frame.received_at)):
            self._invalid()
        if self.vision_waiting:
            self.vision_waiting = False
            print("腕部视觉已恢复，从新帧重新确认训练条件。", flush=True)
        self.last_received, self.last_us = frame.received_at, frame.device_us
        self.sample = sample
        if self.live and sample.paired:
            self.last_pair = sample
        if self.awaiting_send:
            if not self._autonomous_clear_sample(sample, now):
                raise SceneNotReady("发令前手部或同步彩深条件发生变化")
            return
        if self.phase in MOTION_PHASES or before_arrival:
            # A frame acquired in transit may finish inference after the Action.
            self._watch_motion_hands(sample.hands)
            require(self.last_pair is not None and self._fresh(self.last_pair, now, in_transit=True),
                    "换姿期间同步深度中断")
            return
        if self.phase == "align":
            if self._aligned(sample):
                self._report_ready()  # Instant scoring can consume the first playable frame before paint.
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
                if self.autonomous_channel is not None:
                    self._start_withdrawal()
                    prompt = f"请收起双手。连续 {AUTONOMOUS_WITHDRAWAL_S:g} 秒未检测到手后自动换姿。"
                else:
                    prompt = "请将手撤出画面和运动区。"
                print(f"命中 {self.score} 次，距画面中心 {obs.distance_px:.1f} 像素。{prompt}", flush=True)
        elif self.phase == "rearm":
            if sample.hands == 0 and sample.paired:
                self._clearance(frame.received_at)
            else:
                self._reset()
        elif self.phase in ("clear", "ready", "auto_ready"):
            # RGB alone can earn a point, but cannot establish a clear work area.
            seconds = CLEAR_S
            if self.autonomous_channel is not None:
                clear = self._autonomous_clear_sample(sample, now)
                if self.score or self.return_deadline is not None:
                    seconds = AUTONOMOUS_WITHDRAWAL_S
            else:
                clear = sample.hands == 0 and (not self.live or sample.paired)
            if not clear:
                self._reset()
            elif self._clearance(frame.received_at, seconds=seconds):
                if self.autonomous_channel is not None:
                    self.phase = "auto_ready"
                elif not self.live:
                    self.phase = "align"
                    self._reset()
                elif self.pending and self.phase != "ready":
                    self.phase = "ready"
                    print("现场确认手已撤离、整段路径净空后，点击 NEXT 执行这一段。", flush=True)

    def _start_withdrawal(self):
        self.withdraw_after = time.monotonic(), time.time()

    def _autonomous_clear_sample(self, sample, now):
        if (sample is None or not sample.observation.valid or not self._fresh(sample, now)
                or sample.hands != 0 or not sample.paired):
            return False
        if self.withdraw_after is None:
            return True
        monotonic, epoch = self.withdraw_after
        frame = sample.frame
        return (frame.received_at > monotonic
                and (frame.host_epoch_s is None or frame.host_epoch_s > epoch))

    def check_motion_scene(self):
        """Recheck the newest observation after planning, immediately before sending."""
        require(self.autonomous_channel is not None and self.awaiting_send and self.phase == "preparing",
                "自主换姿尚未满足发令条件")
        self.poll()
        if (not self._autonomous_clear_sample(self.sample, time.monotonic())
                or not isinstance(self.stream.preview(), Frame)):
            raise SceneNotReady("发令前需要新鲜同步彩深，且画面中未检测到手部")
        self.awaiting_send = False
        self.hand_during_verification = False
        self.phase = "moving"
        if self.return_deadline is not None:
            self._report_return("returning_to_fold")

    def _action_finished(self):
        self.phase = "verifying"
        print("控制器已返回轨迹执行成功，正在核验实测位置。", flush=True)
        if self.return_deadline is not None:
            self._report_return("verifying_return")
        elif self.target == "Fold":
            self._report_startup("verifying_fold")
        elif self.target == "Pose 1":
            self._report_startup("verifying_first_pose")

    def _report_startup(self, step):
        if self.report is not None and not self.ready_reported:
            self.report({"type": "game.state", "phase": "starting", "step": step,
                         "estimated_ready_in_s": None})

    def _report_return(self, step):
        if self.report is not None:
            self.report({"type": "game.state", "phase": "stopping", "step": step})

    def _report_ready(self):
        if self.report is not None and not self.ready_reported:
            self.ready_reported = True
            self.report({"type": "game.state", "phase": "ready", "step": "scoring",
                         "estimated_ready_in_s": 0})

    def _color_frame(self):
        # During model startup or inference stalls, raw preview is display only.
        packet = self.stream.preview()
        shown = self.sample
        if self.presented and (shown is None or self.presented.frame.device_us > shown.frame.device_us):
            shown = self.presented
        if isinstance(packet, Frame) and (shown is None or packet.device_us > shown.frame.device_us):
            return Sample(packet, Observation(), -1)
        return shown

    def _paint(self, now):
        phase = "auto_ready" if self.phase == "preparing" else self.phase
        # The display grace period never extends a sample's validity.
        if not self.sample or now-self.last_received >= DISPLAY_GRACE_S:
            phase = "waiting"
        elif self.autonomous_channel is not None and phase == "align" and self._before_arrival(self.sample.frame):
            phase = "waiting"
        elif self.presented and self.last_us < self.presented.frame.device_us:
            # A delayed detection can finish behind the displayed startup
            # preview. Hold that image until inference catches up.
            return False
        elif self.live and phase == "clear" and not self.sample.paired:
            if not self.last_pair or now-self.last_pair.frame.received_at >= DISPLAY_GRACE_S:
                phase = "depth"
        elif self.autonomous_channel is not None and phase == "clear":
            if self.return_deadline is not None:
                phase = "return_clear"
            else:
                phase = "auto_withdrawal" if self.score else "auto_clear"
        changed = not self.shown or self.shown[1] != phase or self.shown[-1] != self.scoring
        if not changed and now < self.next_paint:
            return False
        self.next_paint = now + self.paint_period
        shown = self._color_frame() if phase == "waiting" else self.sample
        scene = (shown.frame.device_us if shown else None, phase, self.target, self.score, self.scoring)
        if scene == self.shown:
            return False
        self.view.show(shown, phase, self.score, self.progress, self.target, self.scoring)
        self.presented, self.shown = shown, scene
        if phase == "align" and self.report is not None and not self.ready_reported and self._fresh(shown, now):
            self._report_ready()
        return True

    def _event(self, event):
        if not event:
            return
        if event[0] == "difficulty" and self.phase == "align":
            setting = PRESETS[event[1]]
            if self.scoring != setting:
                self.scoring = setting
                self.changed_at = time.monotonic()
                self._reset()
                self._announce_scoring()
        elif event[0] == "next" and self.phase == "ready" and self.pending:
            self.confirmed = (self.sample is not None and self.sample.paired
                              and self.sample.fresh(time.monotonic()))

    def _announce_scoring(self):
        hold = self.scoring.hold_seconds
        rule = f"停留 {hold:g} 秒得分" if hold else "进圈即得分"
        print(f"目标半径为画面短边的 {self.scoring.radius_percent:g}%，单手掌心{rule}。"
              "对准时可按 1 即时、2 轻松、3 标准。", flush=True)

    def _check_vision_timeout(self, now):
        if self.sample is None:
            if now < self.opened + 20:
                return
            message = "等待 Gemini 336L 手部检测超时"
        else:
            silence = now - self.last_received
            if silence < 2.:
                return
            message = "腕部相机连续两秒无新鲜检测结果"
            if self.autonomous_channel is not None and self.phase not in MOTION_PHASES:
                # Waiting at the current pose is safe. Every stale frame has
                # already reset the clearance, so recovery needs a new one.
                if not self.vision_waiting:
                    self.vision_waiting = True
                    print(f"腕部视觉短时中断，保持当前位置等待新帧。{self.stream.diagnostics()}", flush=True)
                if silence < AUTONOMOUS_VISION_RECOVERY_S:
                    return
                message = f"腕部相机连续 {AUTONOMOUS_VISION_RECOVERY_S:g} 秒无新鲜检测结果"
        if self.autonomous_channel is not None:
            message += f"。{self.stream.diagnostics()}"
        # A raw preview never refreshes the live arm's inference watchdog.
        require(not self.live and isinstance(self.stream.preview(), Frame), message)

    def poll(self):
        """Called during ROS waits as well as when holding. Never dispatch here."""
        self._commands()
        samples, overflow = self.stream.read()
        if overflow:
            self._invalid()
        now = time.monotonic()
        for sample in samples:
            self._observe(sample, now)
        if (self.sample is not None and not self._fresh(self.sample, now, in_transit=self.phase in MOTION_PHASES)
                and not self._keep_progress(now)):
            self._invalid()
        self._check_vision_timeout(now)
        if self._paint(now) or now >= self.next_events:
            self.next_events = now+.012
            self._event(self.view.poll())
        self._commands()
        if self.phase in MOTION_PHASES:
            if self.autonomous_channel is not None:
                require(isinstance(self.stream.preview(), Frame), "换姿时相机取流中断")
            require(self.last_pair is not None and self._fresh(self.last_pair, time.monotonic(), in_transit=True),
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
        self.phase = "clear"

    def play(self, arm):
        if not self.level:
            self._choose(arm.hold())
        while True:
            state = arm.hold()
            self.plan.check_pose(self.name, state.positions)
            if self.pending is None and self.phase == "clear":
                self._choose(state)
            if self.confirmed:
                self.poll()
                if not self.confirmed or not self.sample.fresh(time.monotonic()):
                    self._reset()
                    continue
                require(self.phase == "ready" and self.pending and self.sample.hands == 0
                        and self.sample.paired, "无法确认本段起步条件")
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
                    print(f"已复检到达 {self.name}，请在隔离区外将掌心对准画面中心。", flush=True)
                else:
                    print(f"回程已复检到达 {self.name}。", flush=True)
            time.sleep(.002)

    def _auto_move(self, arm, target, move, *, startup_step=None):
        self.target = target
        while True:
            self.phase = "clear"
            self._reset()
            if self.score or self.return_deadline is not None:
                self._start_withdrawal()
            if startup_step is not None:
                self._report_startup(startup_step)
            while True:
                arm.hold()
                if self.phase == "auto_ready":
                    self.poll()
                    if self.phase == "auto_ready" and self._autonomous_clear_sample(self.sample, time.monotonic()):
                        break
                time.sleep(.002)

            self.phase = "preparing"
            self.awaiting_send = True
            try:
                move()
                require(not self.awaiting_send, "未验证自主换姿发令")
            except SceneNotReady as exc:
                if not self.awaiting_send:
                    raise
                print(f"{exc}。本次轨迹尚未提交，等待新画面。", flush=True)
                continue
            finally:
                self.awaiting_send = False
            self.arrived = time.monotonic()
            self.arrived_epoch = time.time()
            if target != "Fold":
                print(f"训练姿态 {target} 已核验到位。", flush=True)
            return

    def play_autonomous(self, arm):
        self._auto_move(arm, "Fold", arm.fold, startup_step="waiting_for_fold_clearance")
        self._auto_move(arm, "Pose 1", arm.move_random, startup_step="waiting_for_first_pose_clearance")
        while True:
            if self.hand_during_verification:
                self.phase = "rearm"
                self._reset()
                while self.progress < 1.:
                    arm.hold()
                    time.sleep(.002)
            self.phase = "align"
            self._reset()
            scored = self.score
            while self.score == scored:
                arm.hold()
                time.sleep(.002)
            self._auto_move(arm, f"Pose {self.score+1}", arm.move_random)

    def run(self, driver):
        self._announce_scoring()
        print("Q 或 Esc 退出。", flush=True)
        if self.live:
            driver.batch_feedback = True
        try:
            while not self.live or (not self.level and self.sample is None):
                self.poll()
                time.sleep(.004)
            # Camera/model startup can outlast the ROS feedback freshness window.
            driver.await_fresh_feedback(after=driver.feedback_stamps(), monitor=self.poll)
            if self.autonomous_channel is not None:
                self._run_autonomous(driver)
                return
        except FinishTraining:
            self._run_autonomous(driver, returning=True)
            return
        with RehabArm(driver, self.plan.channel, self.poll,
                      check_origin=lambda q: self.plan.check_pose(self.name, q),
                      on_state=self.level.link.state if self.level else None) as arm:
            self.play(arm)

    def _run_autonomous(self, driver, *, returning=False):
        from .rehab_autonomous import AutonomousArm

        if returning:
            was_moving = self.phase in MOTION_PHASES
            self.return_deadline = time.monotonic() + 30.
            self.phase = "clear"
            self._reset()
            self.awaiting_send = False
            self._report_return("waiting_for_return_clearance")
            driver.wait(lambda: driver.status.state_machine == "IDLE", 4,
                        "未确认控制器已结束上一段动作", self.poll)
            driver.await_fresh_feedback(after=driver.feedback_stamps(), monitor=self.poll)
            if was_moving:
                from .rs_guard import stationary
                stationary(driver, monitor=self.poll)
        with AutonomousArm(driver, self.autonomous_channel, self.poll, self.check_motion_scene,
                           action_finished=self._action_finished, report=self.report) as arm:
            if returning:
                self._auto_move(arm, "Fold return", arm.return_fold)
            else:
                self.play_autonomous(arm)
        if returning:
            self._report_return("fold_verified")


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


def run(args, *, report=None, finish_requested=None):
    """Run one game. The remote worker holds the workcell lock through shutdown."""
    with ExitStack() as stack:
        plan, driver = None, None
        link = None
        autonomous = getattr(args, "autonomous", False)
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
        if autonomous:
            if finish_requested is None:
                stack.enter_context(operator_lock())
            print(f"真机自主康复。请保持在机械臂运动区外。得分后收起双手，连续 {AUTONOMOUS_WITHDRAWAL_S:g} 秒无手后换姿。",
                  flush=True)
            driver = stack.enter_context(Driver())
        elif args.execute:
            require(args.plan, "真机须提供 --plan 已验收互动路线")
            plan = load_plan(args.plan)
            if args.resume_at is not None:
                require(args.resume_at in plan.poses, "继续点须为已登记的点位")
            require(not serial or serial == plan.camera_serial, "相机序列号与互动工位不符")
            serial = plan.camera_serial
            stack.enter_context(operator_lock())
            print("真机模式。仅限已验收的腕载工位。人员须始终在隔离区外，空载、急停和独立防护有效。"
                  "每次 NEXT 授权一次实际运动。", flush=True)
            driver = stack.enter_context(Driver())
            # Reject a mismatched station file before starting a guarded session.
            plan.check_pose(args.resume_at or plan.start, driver.state().positions)
        else:
            require(args.plan is None and args.resume_at is None, "仅真机 --execute 接受 --plan 和 --resume-at")
            print("只用真实腕部相机计分，不连接机械臂。", flush=True)
        signal = stack.enter_context(listen(own_ros=driver is None))
        sensor_options = {"low_latency": True} if autonomous else {}
        if autonomous and report is not None:
            report({"type": "game.state", "phase": "starting", "step": "camera_starting",
                    "estimated_ready_in_s": None})
        stream = stack.enter_context(gemini(args.model, serial, **sensor_options))
        signal.check()
        view = stack.enter_context(GameView(live=autonomous or bool(plan)))
        if link:
            stack.enter_context(link)
            print("联机模式。等待 PC 发送关卡和点号。原 ROS 停止指令仍可随时退出。", flush=True)
        game = Game(stream, view, signal, plan, link=link, initial=args.resume_at,
                    display_fps=args.display_fps, scoring=args.scoring,
                    autonomous_channel=args.channel if autonomous else None, report=report,
                    finish_requested=finish_requested)
        try:
            game.run(driver)
        finally:
            print(f"本轮共命中 {game.score} 次。", flush=True)


def main(argv=None, *, report=None, finish_requested=None):
    """Run the game with an optional nonblocking, process-local event reporter."""
    cli = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="真机模式，须指定已验收路线")
    mode.add_argument("--autonomous", action="store_true", help="真机自主折叠、随机换姿和游戏联动")
    mode.add_argument("--mirror", metavar="CAN", help="只读转发实测关节状态，不开相机，不执行动作")
    cli.add_argument("--channel", metavar="CAN", help="自主模式使用的 SocketCAN 通道，默认 can2")
    cli.add_argument("--plan", type=Path, help="B601-RS 康复游戏路线 JSON")
    cli.add_argument("--resume-at", help="从正常退出时的已登记点继续，须与实测一致，不移动到起点")
    cli.add_argument("--orbbec-serial", help="多台相机时指定 Gemini 336L 序列号")
    cli.add_argument("--model", default=MODEL, type=Path)
    cli.add_argument("--difficulty", choices=PRESETS, default="easy",
                     help="计分档位，instant 即时、easy 轻松（默认）、standard 标准")
    cli.add_argument("--hold-seconds", type=float, metavar="S",
                     help="覆盖计分停留时间，0 至 5 秒，0 表示进圈即得分")
    cli.add_argument("--radius-percent", type=float, metavar="PCT",
                     help="覆盖目标半径，占画面短边的百分比，1 至 40，越大越容易")
    cli.add_argument("--display-fps", default=20, type=int, choices=range(10, 31), metavar="FPS",
                     help="预览刷新上限，10 至 30 帧/秒，默认 20，不影响运动监测")
    cli.add_argument("--ws-url", help="连接康复后端，如 ws://192.168.1.10:8000/ws/arm")
    cli.add_argument("--device-id", default="arm-01", help="握手设备名称")
    cli.add_argument("--firmware", default="bayhack-v0", help="握手版本标识")
    cli.add_argument("--state-hz", default=20, type=int, help="实测关节状态上报频率，10 至 50 Hz")
    args = cli.parse_args(argv)
    if args.autonomous:
        if args.plan is not None or args.resume_at is not None or args.ws_url is not None:
            cli.error("--autonomous 独立进行本地关卡，不能同时指定 --plan、--resume-at 或 --ws-url")
        if args.channel is None:
            args.channel = "can2"
        if not re.fullmatch(r"can[0-9]+", args.channel):
            cli.error("--channel 需要实际 SocketCAN 通道，例如 can2")
    elif args.channel is not None:
        cli.error("--channel 仅用于 --autonomous；只读请使用 --mirror CAN")
    preset = PRESETS[args.difficulty]
    try:
        args.scoring = Scoring(
            hold_seconds=preset.hold_seconds if args.hold_seconds is None else args.hold_seconds,
            radius_percent=preset.radius_percent if args.radius_percent is None else args.radius_percent)
    except ValueError as exc:
        cli.error(str(exc))
    try:
        run(args, report=report, finish_requested=finish_requested)
        return 0
    except KeyboardInterrupt as exc:
        if report is not None:
            report({"type": "worker.exit", "reason": "local_stop", "detail": str(exc) or "用户退出"})
        print(f"{exc or '用户退出'}。不再提交目标。", flush=True)
        return 0 if isinstance(exc, StopRequested) else 130
    except Exception as exc:
        if report is not None:
            report({"type": "worker.exit", "reason": "game_error", "detail": str(exc)})
        print(f"康复游戏中止，{exc}", file=sys.stderr)
        return 1
    finally:
        if args.execute or (args.autonomous and finish_requested is None):
            print("客户端退出不会使控制器失能。中断时取消请求不保证停住，请按工位流程核对现场。"
                  "没有自动回位。", file=sys.stderr)


if __name__ == "__main__":
    sys.exit(main())
