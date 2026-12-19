"""Use the real ROS wait and ActionPort logic on a synthetic, isolated bus."""
from concurrent.futures import Future
from contextlib import ExitStack, nullcontext, redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from bayhack import rehab, rehab_arm, rehab_autonomous, rs, rs_guard, rs_move, rs_ros, sequence_arm
from bayhack.can_diag import Adapter, Link
from bayhack.rehab_plan import Edge, Plan
from bayhack.rehab_sensor import Sample
from bayhack.rehab_stop import StopInput, StopRequested
from bayhack.rehab_vision import PRESETS, Observation
from bayhack.rgbd import Frame


START = (0., .1, .2, 0., 0., 0., -.001)
END = (*START[:5], .12, START[6])
MOVE = rs.Motion("rehab", START, END, 2)
HELD = rs.State(START, (0.,)*7, rs.ENABLED_CODES, True, True, "mit", "IDLE", ())


def done(value):
    f = Future()
    f.set_result(value)
    return f


class Stop(KeyboardInterrupt):
    pass


class ArmTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        root = Path(use(TemporaryDirectory()))
        use(patch.object(rs_guard, "LATCH", root/"test.inhibit", create=True))
        self.ms = 0
        self.clock = NS(monotonic=lambda: self.ms / 1000)
        for module in (rehab_arm, rs_ros, sequence_arm):
            use(patch.object(module, "time", self.clock))
        use(patch.dict(sys.modules, {
            "action_msgs.srv": NS(CancelGoal=NS(Request=lambda: NS(goal_info=NS()))),
            "control_msgs.action": NS(
                FollowJointTrajectory=NS(Goal=lambda: NS(trajectory=NS())), GripperCommand=NS()),
            "rclpy.action": NS(ActionClient=self.action_client),
            "trajectory_msgs.msg": NS(JointTrajectoryPoint=lambda: NS(time_from_start=NS())),
            "unique_identifier_msgs.msg": NS(UUID=NS),
        }))
        self.bus = use(patch.object(rehab_arm, "can_sample", side_effect=lambda *a, **k: (
            Adapter("can2", "1-2.1", "8", 11),
            Link(True, True, "ERROR-ACTIVE", 1_000_000, self.ms, self.ms, 0, 0, 0, 0))))
        self.d = d = rs_ros.Driver.__new__(rs_ros.Driver)
        d.node = Mock()
        d.node.get_clock.return_value.now.side_effect = lambda: NS(nanoseconds=self.ms * 1_000_000)
        d.motors = {name: NS(joint_name=name, header=NS(stamp=NS(sec=0, nanosec=0))) for name in rs.MOTORS}
        self.cancel = d.node.create_client.return_value.call_async
        self.cancel.side_effect = self.cancel_request
        self.health = use(patch("bayhack.motor_health.HealthGuard")).return_value
        self.health.ready.return_value = True
        d.ros = NS(spin_once=Mock(side_effect=self.advance))
        d.status = object()
        d.identity = Mock(return_value="can2")
        d.check_actions = Mock()
        d.single_source = Mock()
        d.check_sources = Mock()
        d.feedback_stamps = lambda: (self.ms * 1_000_000,) * 7
        d.health = None
        d.raw_health = True
        self.state = HELD
        d.state = lambda: self.state
        self.sent = []
        self.lost_ack = self.stale_status = False
        self.poll = Mock()
        self.arm = rehab_arm.RehabArm(d, "can2", self.poll)

    def action_client(self, node, kind, endpoint):
        def send(goal, *, goal_uuid):
            self.assertEqual(endpoint, rs_ros.TRAJECTORY_ACTION)
            if self.d.health is not None:
                self.assertTrue(self.d.health.before_send.called)
                self.assertTrue(self.d.health.check_hold.called)
            self.t0 = self.ms
            self.q0 = self.state.positions
            self.goal = goal
            point = goal.trajectory.points[-1]
            self.q1 = (*point.positions, self.q0[-1])
            self.sent.append(goal_uuid)
            self.result = Future()
            return Future() if self.lost_ack else done(NS(accepted=True, get_result_async=lambda: self.result))
        return NS(server_is_ready=lambda: True, send_goal_async=send)

    def cancel_request(self, request):
        self.assertIsNone(self.d.on_spin)
        self.assertIs(request.goal_info.goal_id, self.sent[-1])
        return done(NS(return_code=0))

    def advance(self, node, *, timeout_sec):
        self.ms += 20
        stamp = NS(sec=self.ms // 1000, nanosec=self.ms % 1000 * 1_000_000)
        for sample in self.d.motors.values():
            sample.header.stamp = stamp
        if self.sent and not self.result.done():
            t = min(1., (self.ms-self.t0)/2000)
            positions = tuple(a + (b-a)*t for a, b in zip(self.q0, self.q1))
            self.state = replace(HELD, positions=positions, state="TRAJ_RUNNING" if t < 1 else "IDLE")
            if t == 1:
                if not self.stale_status:
                    self.d.status = object()
                self.result.set_result(NS(status=4, result=NS(error_code=0, error_string="")))

    def test_roundtrip_requires_fresh_hold_between_unique_targets(self):
        with self.arm as arm:
            self.assertEqual(arm.hold(), HELD)
            self.d.ros.spin_once.assert_called_with(self.d.node, timeout_sec=0.)
            self.assertEqual(arm.move(MOVE).positions, END)
            self.assertGreaterEqual(self.ms-self.t0, 2350)
            self.assertFalse(rs_guard.LATCH.exists())
            self.assertEqual(arm.hold().positions, END)
            self.assertEqual(arm.move(rs.Motion("rehab", END, START, 2)), HELD)
        self.assertEqual(len(self.sent), 2)
        self.assertNotEqual(*self.sent)
        self.assertGreaterEqual(self.poll.call_count, self.d.ros.spin_once.call_count)
        self.health.close.assert_called_once()
        self.cancel.assert_not_called()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_autonomous_fold_sends_only_legal_waypoints_from_reported_negative_j2(self):
        self.d.raw_health = False
        measured = (0., -.005369, 0., 0., 0., 0., -.001)
        # Encoder feedback stays at the same position while mechVel reports motion.
        self.state = replace(HELD, positions=measured, velocities=(.12,)*7)
        scene = Mock(side_effect=lambda: self.assertEqual(len(self.sent), scene.call_count - 1))
        with rehab_autonomous.AutonomousArm(self.d, "can2", self.poll, scene) as arm, redirect_stdout(StringIO()):
            self.assertEqual(arm.hold().positions, measured)
            self.assertEqual(arm.fold().positions, (0.,)*6 + (-.001,))
            points = self.goal.trajectory.points
            self.assertEqual(self.goal.trajectory.joint_names, list(rs.JOINTS))
            self.assertEqual(points[0].positions, [0.]*6)
            self.assertEqual(points[-1].positions, [0.]*6)
            self.assertEqual(arm.move_random().positions, self.q1)
            self.assertEqual(arm.hold().positions, self.q1)
        self.assertEqual(len(self.sent), 2)
        self.assertEqual(scene.call_count, 2)
        self.assertEqual(self.q1[6], measured[6])
        for angle, (low, high) in zip(self.q1, rehab_autonomous.TRAINING_RANGES):
            self.assertLessEqual(low, angle)
            self.assertLessEqual(angle, high)

    def test_autonomous_rechecks_scene_at_dispatch_and_sends_nothing_if_it_changed(self):
        self.state = replace(HELD, positions=(0.,)*7)
        scene = Mock(side_effect=ValueError("hand returned"))
        with self.assertRaisesRegex(ValueError, "hand returned"), redirect_stdout(StringIO()), \
                rehab_autonomous.AutonomousArm(self.d, "can2", self.poll, scene) as arm:
            arm.fold()
        scene.assert_called_once()
        self.assertFalse(self.sent)

    def single(self, *, adapter=None):
        return rs_move._SingleMoveArm(self.d, "can2", MOVE, adapter or self.bus()[0])

    def test_single_interactive_preview_to_one_verified_goal(self):
        terminal = StringIO()
        terminal.isatty = lambda: True
        answers = iter(("= = = = = 6", "RS-123abc"))

        def answer(*_):
            self.assertFalse(self.sent)
            self.assertFalse(self.health.start.called)
            value = next(answers)
            if value.startswith("RS-"):
                self.assertIn("gripper_end", terminal.getvalue())
                self.assertIn("J6 +6.000°", terminal.getvalue())
                self.assertIn(value, terminal.getvalue())
            return value

        with patch.object(rs_move, "Driver", side_effect=lambda: nullcontext(self.d)) as driver, \
                patch.object(rs_move, "operator_lock", nullcontext), patch.object(rs_move, "can_sample", self.bus), \
                patch.object(sys.stdin, "isatty", return_value=True), patch("builtins.input", side_effect=answer), \
                patch("secrets.token_hex", return_value="123abc"), \
                redirect_stdout(terminal), redirect_stderr(terminal):
            result = rs_move.main(["--execute", "--seconds", "2"])
        self.assertEqual(result, 0, terminal.getvalue())
        self.assertEqual(driver.call_count, 2)
        self.assertEqual(self.q1[:5], START[:5])
        self.assertAlmostEqual(self.q1[5], np.deg2rad(6))
        self.assertEqual(self.q1[6], START[6])
        self.assertEqual(len(self.sent), 1)
        self.assertIn("已核验到位并返回 IDLE", terminal.getvalue())
        self.assertFalse(rs_guard.LATCH.exists())

    def test_single_move_uses_full_can_and_position_windows_with_noisy_ros_speed(self):
        # A noisy ROS estimate alone is not a hold verdict. The independent
        # raw CAN monitor still has to report a stable, healthy window.
        def noisy(node, *, timeout_sec):
            self.advance(node, timeout_sec=timeout_sec)
            self.state = replace(self.state, velocities=((-.12 if self.ms % 40 else .12),)*7)

        self.d.ros.spin_once.side_effect = noisy
        with patch.object(rs_move, "plan_move", wraps=rs_move.plan_move) as fk, self.single() as arm:
            self.assertEqual(set(arm.port.clients), {False})
            final = arm.move(MOVE)
            self.assertEqual(final.positions, END)
            self.assertFalse(final.settled(END))  # Old single-frame speed gate.
            self.assertGreaterEqual(self.ms-self.t0, 2350)
            self.assertEqual(arm.departure, START)
            fk.assert_called_once_with(START, END[:6], 2)
        self.d.check_actions.assert_called_once_with(trajectory_only=True)
        self.assertEqual(len(self.sent), 1)
        self.assertGreaterEqual(self.health.check_hold.call_count, 3)
        self.health.close.assert_called_once()
        self.cancel.assert_not_called()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_single_requires_same_adapter_and_valid_consent(self):
        with self.assertRaisesRegex(ValueError, "PCAN-USB"), self.single(adapter=object()) as arm:
            arm.move(MOVE)
        self.assertFalse(self.sent)


    def test_single_rejects_replaced_target(self):
        with self.assertRaisesRegex(ValueError, "本次确认"), self.single() as arm:
            arm.move(replace(MOVE, end=(*END[:5], -.12, END[6])))
        self.assertFalse(self.sent)

    def test_single_rejects_drift_during_confirmation(self):
        self.state = replace(HELD, positions=(.012, *START[1:]))
        with self.assertRaisesRegex(ValueError, "joint1"), self.single() as arm:
            arm.move(MOVE)
        self.assertFalse(self.sent)

    def test_single_refuses_final_fk_failure(self):
        with patch.object(rs_move, "plan_move", side_effect=ValueError("FK failed")), \
                self.assertRaisesRegex(ValueError, "FK failed"), self.single() as arm:
            arm.move(MOVE)
        self.assertFalse(self.sent)

    def test_single_drift_after_final_fk_cannot_change_planned_start(self):
        def drift():
            self.state = replace(HELD, positions=(.002, *START[1:]))
        self.health.before_send.side_effect = drift
        with self.assertRaisesRegex(ValueError, "起点或目标"), self.single() as arm:
            arm.move(MOVE)
        self.assertFalse(self.sent)

    def test_single_hold_rejection_prevents_dispatch(self):
        self.health.check_hold.side_effect = ValueError("CAN hold rejected")
        with self.assertRaisesRegex(ValueError, "CAN hold rejected"), self.single() as arm:
            arm.move(MOVE)
        self.assertFalse(self.sent)
        self.assertFalse(rs_guard.LATCH.exists())

    def test_single_mode_change_while_moving_cancels_only_its_goal(self):
        def change(node, *, timeout_sec):
            self.advance(node, timeout_sec=timeout_sec)
            if self.sent:
                self.state = replace(self.state, mode="other")
        self.d.ros.spin_once.side_effect = change
        with self.assertRaisesRegex(ValueError, "控制模式"), self.single() as arm:
            arm.move(MOVE)
        self.assertEqual(len(self.sent), 1)
        self.cancel.assert_called_once()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_single_success_without_new_idle_keeps_lock(self):
        self.stale_status = True
        with self.assertRaisesRegex(ValueError, "IDLE"), self.single() as arm:
            arm.move(MOVE)
        self.assertFalse(rs_guard.LATCH.exists())
        self.assertEqual(len(self.sent), 1)

    def test_single_repeated_idle_timestamp_invalid_even_with_new_message(self):
        self.d.status = NS(header=NS(stamp=NS(sec=0, nanosec=1)))
        def repeated(node, *, timeout_sec):
            self.advance(node, timeout_sec=timeout_sec)
            if self.sent and self.result.done():
                self.d.status = NS(header=NS(stamp=NS(sec=0, nanosec=1)))
        self.d.ros.spin_once.side_effect = repeated
        with self.assertRaisesRegex(ValueError, "IDLE"), self.single() as arm:
            arm.move(MOVE)
        self.assertFalse(rs_guard.LATCH.exists())

    def test_single_requires_every_motor_after_idle(self):
        def stale_motor(node, *, timeout_sec):
            self.advance(node, timeout_sec=timeout_sec)
            if self.sent and self.result.done():
                self.d.status = NS(header=NS(stamp=NS(sec=3, nanosec=0)))
                self.d.feedback_stamps = lambda: (self.ms * 1_000_000,)*6 + (3_000_000_000,)
        self.d.ros.spin_once.side_effect = stale_motor
        with self.assertRaisesRegex(ValueError, "IDLE"), self.single() as arm:
            arm.move(MOVE)
        self.assertFalse(rs_guard.LATCH.exists())

    def test_single_late_health_failure_does_not_clear_lock(self):
        self.health.close.side_effect = ValueError("late fault")
        with self.assertRaisesRegex(ValueError, "late fault"), self.single() as arm:
            arm.move(MOVE)
        self.assertEqual(len(self.sent), 1)
        self.assertFalse(rs_guard.LATCH.exists())

    def game_session(self, *, interrupt=False, link=None, plan=None, near=False, scoring=PRESETS["easy"]):
        if plan is None:
            plan = Plan("can2", "fixture", True, "A", {"A": START, "B": END},
                        (Edge("A", "B", 2), Edge("B", "A", 2)))
        stream, view, signal = Mock(), Mock(), StopInput()
        self.clock.sleep = lambda seconds: setattr(self, "ms", self.ms + round(seconds*1000))
        with patch.object(rehab, "time", self.clock), redirect_stdout(StringIO()):
            game = rehab.Game(stream, view, signal, plan, link=link, scoring=scoring)
            self.clicks = []
            image = np.zeros((64, 64, 3), np.uint8)
            depth = np.full((64, 64), .425, np.float32)
            def read():
                self.assertLess(self.ms, 16000, "game stalled")
                if self.ms <= game.last_us/1000:
                    return [], False
                if interrupt and self.state.state == "TRAJ_RUNNING":
                    signal.receive(NS(data="停止"))
                hit = game.phase == "align"
                frame = Frame(image, None if near and hit else depth, self.ms*1000, self.ms/1000, None)
                observation = Observation(valid=True, palm=(32., 32.) if hit else None,
                                          palm_depth_mm=425. if hit and not near else None,
                                          distance_px=.71 if hit else None)
                return [Sample(frame, observation, int(hit))], False

            def ui():
                if game.score == 2 or (link and link.touch.called and game.phase == "level"):
                    signal.receive(NS(data="停止"))
                if game.phase == "ready" and not game.confirmed:
                    self.assertEqual(len(self.sent), len(self.clicks))
                    if not link:
                        self.assertEqual(len(self.sent), game.score)
                    self.clicks.append(game.target)
                    return ("next", None)
                return None

            stream.read.side_effect = read
            view.poll.side_effect = ui
            with self.assertRaises(StopRequested):
                game.run(self.d)
            stream.select.assert_not_called()
            return game

    def level_session(self, interruption=None):
        # A -> B is the game point. Only B -> C -> A is commissioned for return.
        via = (.12, *END[1:])
        plan = Plan("can2", "fixture", True, "A", {"A": START, "B": END, "C": via},
                    (Edge("A", "B", 2), Edge("B", "C", 2), Edge("C", "A", 2)))
        link = Mock()
        link.touch.return_value = link.reply.return_value = True
        def packet(action, **fields):
            return 7, [dict(type="arm.command", action=action, seq=link.reply.call_count+1,
                            ts=time.time_ns()//1_000_000, **fields)]

        def drain():
            if not link.reply.called:
                return packet("start_level", level_id=3, total_points=1)
            if link.reply.call_count == 1 and self.ms >= 1200:
                self.assertFalse(self.sent)
                self.assertFalse(self.clicks)
                return packet("next_point", point_id=1)
            if interruption and self.state.state == "TRAJ_RUNNING":
                return (None, []) if interruption == "disconnect" else packet("stop_level")
            if link.touch.called and link.reply.call_count == 2:
                self.assertEqual(self.state.positions, END)
                self.assertEqual(self.state.state, "IDLE")
                self.assertGreaterEqual(self.ms-self.t0, 2700)  # 2s travel + settle + alignment
                return packet("stop_level")
            return 7, []

        link.drain.side_effect = drain
        game = self.game_session(link=link, plan=plan, scoring=PRESETS["standard"])
        return game, link

    def test_level_command_chain_uses_measured_feedback_and_confirmed_return_legs(self):
        game, link = self.level_session()
        self.assertEqual([(c.args[1]["action"], c.args[2], c.kwargs["status"])
                          for c in link.reply.call_args_list],
                         [("start_level", True, "accepted"), ("next_point", True, "operator_pending"),
                          ("stop_level", True, "return_pending")])
        link.touch.assert_called_once_with(7, 1, .425)
        self.assertEqual(self.clicks, ["B", "C", "A"])
        self.assertEqual(len(self.sent), 3)
        self.assertEqual(game.name, "A")
        self.assertEqual(self.state.positions, START)
        feedback = [c.args for c in link.state.call_args_list]
        self.assertIn((END, False), feedback)
        self.assertIn((START, False), feedback)
        self.assertTrue(any(moving and 0 < q[5] < END[5] for q, moving in feedback))
        self.cancel.assert_not_called()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_level_stop_during_motion_cancels_without_return(self):
        _, link = self.level_session("stop_level")
        self.assertEqual(link.reply.call_args.kwargs["status"], "cancel_requested")
        self.assertEqual(self.clicks, ["B"])
        self.assertEqual(len(self.sent), 1)
        link.touch.assert_not_called()
        self.cancel.assert_called_once()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_link_loss_during_motion_cancels_without_return(self):
        _, link = self.level_session("disconnect")
        self.assertEqual(link.reply.call_count, 2)
        self.assertEqual(self.clicks, ["B"])
        self.assertEqual(len(self.sent), 1)
        link.touch.assert_not_called()
        self.cancel.assert_called_once()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_two_full_rounds_one_click_per_move_with_real_action_adapter(self):
        game = self.game_session(near=True, scoring=PRESETS["instant"])
        self.assertEqual(game.score, 2)
        self.assertEqual(self.clicks, ["B", "A"])
        self.assertEqual(len(self.sent), 2)
        self.cancel.assert_not_called()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_voice_during_running_action_cancels_own_uuid_and_inhibits(self):
        game = self.game_session(interrupt=True)
        self.assertEqual(game.score, 0)
        self.assertEqual(self.clicks, ["B"])
        self.assertEqual(len(self.sent), 1)
        self.cancel.assert_called_once()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_registered_origin_is_checked_again_at_dispatch(self):
        plan = Plan("can2", "fixture", True, "A", {"A": START}, ())
        self.arm.check_origin = lambda q: plan.check_pose("A", q)
        measured = (.024, *START[1:])
        self.state = replace(HELD, positions=measured)
        def drift():
            self.state = replace(HELD, positions=(.027, *START[1:]))
        self.health.before_send.side_effect = drift
        with self.assertRaisesRegex(ValueError, "joint1"), self.arm as arm:
            arm.move(replace(MOVE, start=measured))
        self.assertFalse(self.sent)

    def test_hold_drift_latches_without_sending(self):
        with self.assertRaisesRegex(ValueError, "joint4"), self.arm as arm:
            self.state = replace(HELD, positions=(*START[:3], .02, *START[4:]))
            arm.hold()
        self.assertFalse(rs_guard.LATCH.exists())
        self.assertFalse(self.sent)

    def test_obsolete_latch_is_ignored_and_preserved(self):
        rs_guard.LATCH.write_text("prior", encoding="utf-8")
        with self.arm as arm:
            arm.move(MOVE)
        self.assertIn("prior", rs_guard.LATCH.read_text(encoding="utf-8"))
        self.assertEqual(len(self.sent), 1)

    def test_stop_during_startup_does_not_arm_or_latch(self):
        self.health.ready.return_value = False
        self.poll.side_effect = [None, Stop()]
        with self.assertRaises(Stop), self.arm:
            self.fail("unexpected startup")
        self.assertIsNone(self.d.on_spin)
        self.assertFalse(rs_guard.LATCH.exists())
        self.assertFalse(self.sent)

    def test_stop_and_simultaneous_driver_failure_cannot_clear_marker(self):
        with self.assertRaisesRegex(ValueError, "驱动未就绪"), self.arm as arm:
            arm.move(MOVE)
            self.state = replace(self.state, enabled=False)
            self.poll.side_effect = Stop
            arm.hold()
        self.assertFalse(rs_guard.LATCH.exists())
        self.cancel.assert_not_called()


    def test_stop_after_verified_goal_preserves_clean_exit(self):
        with self.assertRaises(Stop), self.arm as arm:
            arm.move(MOVE)
            self.poll.side_effect = Stop
            arm.hold()
        self.cancel.assert_not_called()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_stop_while_running_cancels_once_even_if_caught_inside_session(self):
        def stop():
            if self.state.state == "TRAJ_RUNNING":
                raise Stop
        self.poll.side_effect = stop
        with self.arm as arm:
            with self.assertRaises(Stop):
                arm.move(MOVE)
            with self.assertRaises(ValueError):
                arm.move(MOVE)
        self.assertEqual(len(self.sent), 1)
        self.cancel.assert_called_once()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_lost_ack_cancels_only_own_goal(self):
        self.lost_ack = True
        with self.assertRaisesRegex(ValueError, "接收目标超时"), self.arm as arm:
            arm.move(MOVE)
        self.cancel.assert_called_once()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_missing_idle_after_success_stays_locked(self):
        self.stale_status = True
        with self.assertRaisesRegex(ValueError, "IDLE"), self.arm as arm:
            arm.move(MOVE)
        self.cancel.assert_not_called()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_interlock_failure_during_motion_cancels_and_latches(self):
        def drop_interlock():
            if self.sent:
                raise RuntimeError("interlock")
        self.poll.side_effect = drop_interlock
        with self.assertRaisesRegex(RuntimeError, "interlock"), self.arm as arm:
            arm.move(MOVE)
        self.cancel.assert_called_once()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_no_unlock_after_late_health_failure(self):
        self.health.close.side_effect = ValueError("late fault")
        with self.assertRaisesRegex(ValueError, "late fault"), self.arm as arm:
            arm.move(MOVE)
        self.assertFalse(rs_guard.LATCH.exists())

    def test_correct_goal_does_not_override_post_result_fault(self):
        def lose_hold():
            if self.sent and self.result.done():
                self.d.health.check_hold.side_effect = ValueError("hold failed")
        self.poll.side_effect = lose_hold
        with self.assertRaisesRegex(ValueError, "hold failed"), self.arm as arm:
            arm.move(MOVE)
        self.assertEqual(len(self.sent), 1)
        self.cancel.assert_not_called()
        self.assertFalse(rs_guard.LATCH.exists())

    def test_disallowed_motion_cannot_reach_the_action_client(self):
        for change in (dict(name="wrist_demo"), dict(seconds=None), dict(seconds=True),
                       dict(seconds=0), dict(seconds=float("nan")),
                       dict(end=(*END[:6], .01)), dict(end=(*END[:5], .8, END[6]), seconds=1),
                       dict(end=(*END[:5], 3.2, END[6]), seconds=4), dict(end=START),
                       dict(end=(float("nan"), *END[1:]))):
            with self.subTest(change=change), self.assertRaises(ValueError):
                rehab_arm._checked_motion(replace(MOVE, **change))
        self.assertFalse(self.sent)
