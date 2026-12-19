"""Mock the hardware edges only. Run gesture, ROS gates and goal/cancellation with a test clock."""
from concurrent.futures import Future
from contextlib import ExitStack, contextmanager, nullcontext, redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
from math import degrees
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from bayhack import rs, rs_guard, rs_ros, rs_wave, sequence_arm, wave_camera
from bayhack.can_diag import Adapter, Link


Q = (.00767, .000767, .022243, -.114285, -.001917, -.000383, -.000383)
STILL = rs.State(Q, (0.,)*7, rs.ENABLED_CODES, True, True, "mit", "IDLE", ())


def done(value):
    f = Future()
    f.set_result(value)
    return f


class WaveTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        self.root = Path(use(TemporaryDirectory()))
        use(patch.object(rs_guard, "LATCH", self.root/"inhibit"))
        use(patch.object(rs, "SITE", self.root/"site.json"))
        use(patch.dict(os.environ, {"DISPLAY": ":1"}))
        use(redirect_stdout(StringIO()))
        use(redirect_stderr(StringIO()))
        use(patch.object(sys.stderr, "isatty", return_value=True))
        use(patch.object(sys.stdin, "isatty", return_value=True))
        self.ms = 10000
        clock = NS(monotonic=lambda: (self.ms+.1)/1000., sleep=lambda _: self.advance())
        for module in (wave_camera, rs_ros, rs_wave, sequence_arm):
            use(patch.object(module, "time", clock))
        self.palm = True
        self.camera = wave_camera.Camera()
        self.capture = use(patch.object(rs_wave, "wave_camera", return_value=nullcontext(self.camera)))
        self.view = Mock()
        use(patch.object(rs_wave, "WaveView", return_value=nullcontext(self.view)))
        self.authorize = use(patch.object(rs_wave, "confirm"))
        self.link = Link(True, True, "ERROR-ACTIVE", 1_000_000, 10, 10, 0, 0, 0, 0)
        self.can = use(patch.object(rs_wave, "can_sample", side_effect=self.bus))
        self.hardware = use(patch.object(rs_wave, "Driver", side_effect=self.driver_context))
        self.driver = rs_ros.Driver.__new__(rs_ros.Driver)
        self.driver.ros = NS(spin_once=lambda *a, **k: self.advance())
        self.driver.node = Mock()
        self.driver.status = object()
        self.driver.identity = Mock(return_value="can2")
        self.driver.check_actions = Mock()
        self.driver.check_sources = Mock()
        self.driver.single_source = Mock()
        self.driver.health = None
        self.health = use(patch("bayhack.motor_health.HealthGuard")).return_value
        self.health.ready.return_value = True
        self.state = STILL
        self.driver.feedback_stamps = lambda: (self.ms * 1_000_000,)*7
        self.driver.state = self.snapshot
        self.cancel = self.driver.node.create_client.return_value
        self.cancel.call_async.return_value = done(NS(return_code=0))
        self.goal = self.sent = self.goal_id = None
        self.reply = Future()
        self.lost_ack = self.stale_status = self.fail_action = False
        self.after_spin = lambda: None
        use(patch.dict(sys.modules, {
            "action_msgs.srv": NS(CancelGoal=NS(Request=lambda: NS(goal_info=NS()))),
            "control_msgs.action": NS(
                FollowJointTrajectory=NS(Goal=lambda: NS(trajectory=NS())),
                GripperCommand=NS(Goal=lambda: NS(command=NS()))),
            "rclpy.action": NS(ActionClient=self.action_client),
            "trajectory_msgs.msg": NS(JointTrajectoryPoint=lambda: NS(time_from_start=NS())),
            "unique_identifier_msgs.msg": NS(UUID=NS),
        }))
        self.advance()

    @contextmanager
    def driver_context(self):
        try:
            yield self.driver
        finally:
            self.driver.finish_health()

    def snapshot(self):
        if self.driver.health:
            self.driver.health.check()
        return self.state

    def bus(self, channel, **kwargs):
        self.assertEqual(channel, "can2")
        self.link = replace(self.link, rx=self.link.rx+1, tx=self.link.tx+1)
        return Adapter("can2", "1-2.1", "8", 11), self.link

    def action_client(self, node, kind, endpoint):
        def send(goal, *, goal_uuid):
            self.assertTrue(rs_guard.inhibited())
            self.assertEqual(endpoint, rs_ros.TRAJECTORY_ACTION)
            self.assertIsNone(self.goal)
            self.authorize.assert_called_once()
            self.assertGreater(self.health.before_send.call_count, 0)
            self.camera.require_match()
            self.goal, self.sent, self.goal_id = goal.trajectory, self.ms, goal_uuid
            if self.lost_ack:
                return Future()
            return done(NS(accepted=True, get_result_async=lambda: self.reply))
        return NS(server_is_ready=lambda: True, send_goal_async=send)

    def advance(self):
        self.ms += 50
        cam = self.camera
        elapsed = self.ms-cam.cue.start if cam.cue else 0
        x = .32+.09*min(4, max(0, (elapsed-500)//50))
        cam.packet = dict(bgr=None, ms=self.ms, hand_ms=self.ms, width=640, height=360,
                          palm=[1-x, .5, None] if self.palm else None)
        if cam.cue:
            cam.cue.update(cam.packet, self.ms)
        if self.sent and not self.reply.done():
            t = min(1., (self.ms-self.sent)/4000)
            positions = (*Q[:5], Q[5]+.12*t, Q[6])
            self.state = replace(STILL, positions=positions, state="TRAJ_RUNNING" if t < 1 else "IDLE")
            if t == 1:
                if not self.stale_status:
                    self.driver.status = object()
                self.reply.set_result(NS(status=5 if self.fail_action else 4,
                                         result=NS(error_code=0, error_string="")))
        self.after_spin()

    def run_wave(self, execute=True):
        return rs_wave.run(NS(execute=execute, channel="can2", orbbec_serial=None, orbbec_ip=None))

    def test_confirmed_sweep_sends_one_wrist_goal_from_measured_pose(self):
        report = self.run_wave()
        self.assertTrue(report["verified"])
        self.assertEqual(self.goal.joint_names, list(rs.JOINTS))
        point, = self.goal.points
        self.assertEqual(point.time_from_start.sec, 4)
        self.assertEqual(point.positions, [*Q[:5], Q[5]+.12])
        self.assertEqual(report["start_rad"], Q)
        self.assertEqual(report["final_rad"], (*point.positions, Q[6]))
        trace = report["j6_trace"]
        self.assertEqual(trace[0], (0, Q[5]))
        self.assertEqual(trace[-1][1], point.positions[5])
        self.assertGreater(trace[-1][0], 4000)
        self.assertTrue(all(b[0] > a[0] for a, b in zip(trace, trace[1:])))
        self.assertIn((2000, Q[5]+.06), trace)
        self.assertEqual(tuple(point.positions), self.authorize.call_args.args[0].end[:6])
        self.assertFalse(rs_guard.inhibited())
        self.health.start.assert_called_once()
        self.health.close.assert_called_once()
        self.cancel.call_async.assert_not_called()

    def test_trace_starts_at_actual_feedback_and_missing_samples_are_not_filled(self):
        def shifted(*_):
            self.state = replace(STILL, positions=(*Q[:5], Q[5]+.001, Q[6]))
        self.authorize.side_effect = shifted
        def miss_sample():
            if self.sent and self.ms-self.sent == 1000:
                self.ms += 200
        self.after_spin = miss_sample
        trace = self.run_wave()["j6_trace"]
        self.assertAlmostEqual(trace[0][1], Q[5]+.001)
        self.assertNotIn(1100, [t for t, _ in trace])

    def test_export_failure_never_reissues_action_or_claims_motion_failed(self):
        report = self.run_wave()
        with patch("bayhack.wave_result.save_wave_result", side_effect=OSError("disk")) as save:
            self.assertEqual(rs_wave.present(report), report)
            self.assertEqual(rs_wave.present({"mode": "preview"}), {"mode": "preview"})
            save.assert_called_once_with(report)
        self.assertFalse(rs_guard.inhibited())
        self.health.start.assert_called_once()
        self.health.close.assert_called_once()
        self.cancel.call_async.assert_not_called()

    def test_preview_never_opens_driver_or_alters_lock(self):
        rs_guard.latch("prior")
        self.assertFalse(self.run_wave(False)["movement_requested"])
        self.hardware.assert_not_called()
        self.authorize.assert_not_called()
        self.assertIn("prior", rs_guard.LATCH.read_text())

    def test_locked_before_camera_or_confirmation_and_no_implicit_execute(self):
        rs_guard.latch("prior")
        self.assertEqual(rs_wave.main(["--execute"]), 1)
        for option in ("--exec", "--unlock", "--ignore-health", "--force"):
            with self.assertRaises(SystemExit):
                rs_wave.main([option])
        self.capture.assert_not_called()
        self.hardware.assert_not_called()
        self.authorize.assert_not_called()

    def test_wrong_controller_declined_or_out_of_range_never_send(self):
        self.driver.identity.return_value = "can1"
        with self.assertRaisesRegex(ValueError, "通道"):
            self.run_wave()
        self.driver.identity.return_value = "can2"
        self.state = replace(STILL, positions=(*Q[:1], -.1, *Q[2:]))
        with self.assertRaisesRegex(ValueError, "joint2"):
            self.run_wave()
        self.authorize.assert_not_called()
        self.state = STILL
        self.authorize.side_effect = ValueError("已过期")
        with self.assertRaisesRegex(ValueError, "已过期"):
            self.run_wave()
        self.assertIsNone(self.goal)

    def test_preexisting_hand_or_missing_sweep_times_out_without_locking(self):
        self.palm = False
        with self.assertRaisesRegex(ValueError, "挥手超时"):
            self.run_wave()
        self.assertIsNone(self.goal)
        self.assertFalse(rs_guard.inhibited())

    def test_motion_during_confirmation_aborts(self):
        def drift(*_):
            self.state = replace(STILL, positions=(.1, *Q[1:]))
        self.authorize.side_effect = drift
        with self.assertRaisesRegex(ValueError, "复检起点"):
            self.run_wave()
        self.assertIsNone(self.goal)

    def test_unsettled_joint_still_blocks_even_when_positions_are_constant(self):
        self.state = replace(STILL, velocities=(0.,)*4 + (.051, 0., 0.))
        with self.assertRaisesRegex(ValueError, "连续三组.*joint5 0.051"):
            self.run_wave()
        self.assertIsNone(self.goal)

    def test_health_fault_or_expired_cue_at_final_gate_never_sends(self):
        self.health.before_send.side_effect = ValueError("joint5")
        with self.assertRaisesRegex(ValueError, "joint5"):
            self.run_wave()
        self.assertIsNone(self.goal)
        self.assertTrue(rs_guard.inhibited())
        self.cancel.call_async.assert_not_called()

    def test_hold_rejected_before_gesture_never_arms_camera(self):
        self.health.check_hold.side_effect = ValueError("joint1 未确认静止")
        with self.assertRaisesRegex(ValueError, "joint1 未确认静止"):
            self.run_wave()
        self.assertIsNone(self.camera.cue)
        self.assertIsNone(self.goal)
        self.health.before_send.assert_not_called()
        self.health.close.assert_called_once()

    def test_hold_rejected_after_can_drain_never_dispatches(self):
        self.health.check_hold.side_effect = [None, ValueError("joint3 转矩变化")]
        with self.assertRaisesRegex(ValueError, "joint3 转矩变化"):
            self.run_wave()
        self.health.before_send.assert_called()
        self.assertIsNone(self.goal)
        self.cancel.call_async.assert_not_called()
        self.assertTrue(rs_guard.inhibited())

    def test_hold_rejected_after_successful_action_keeps_inhibition(self):
        self.health.check_hold.side_effect = [None, None, ValueError("joint6 未确认静止")]
        with self.assertRaisesRegex(ValueError, "joint6 未确认静止"):
            self.run_wave()
        self.assertTrue(self.reply.done())
        self.assertGreaterEqual(self.ms - self.sent, 4350)
        self.cancel.call_async.assert_not_called()
        self.assertTrue(rs_guard.inhibited())

    def test_slow_marker_write_expires_cue(self):
        create = rs_guard.latch
        def slow(reason):
            self.ms += 200
            return create(reason)
        with patch.object(rs_guard, "latch", side_effect=slow), self.assertRaisesRegex(ValueError, "失效"):
            self.run_wave()
        self.assertIsNone(self.goal)
        self.cancel.call_async.assert_not_called()

    def test_action_success_does_not_override_late_health_failure(self):
        self.health.close.side_effect = ValueError("终检异常")
        with self.assertRaisesRegex(ValueError, "终检异常"):
            self.run_wave()
        self.assertTrue(rs_guard.inhibited())

    def test_without_new_idle_event_action_success_does_not_clear_lock(self):
        self.stale_status = True
        with self.assertRaisesRegex(ValueError, "IDLE"):
            self.run_wave()
        self.assertTrue(rs_guard.inhibited())

    def test_idle_may_arrive_after_goal_result_and_three_sets_of_motor_positions(self):
        self.stale_status = True
        def delayed_status():
            if self.sent and self.ms-self.sent == 4350:
                # The last in-flight motor messages predate the final event.
                sec, ns = divmod((self.ms+150)*1_000_000, 1_000_000_000)
                self.driver.status = NS(header=NS(stamp=NS(sec=sec, nanosec=ns)))
        self.after_spin = delayed_status
        report = self.run_wave()
        self.assertTrue(report["verified"])
        self.assertGreaterEqual(report["j6_trace"][-1][0], 4500 + 150 + 350)
        self.assertFalse(rs_guard.inhibited())

    def test_repeated_idle_timestamp_is_not_a_new_event(self):
        def status():
            return NS(header=NS(stamp=NS(sec=9, nanosec=0)))
        self.driver.status = status()
        def stale():
            if self.sent and self.ms-self.sent == 4000:
                self.driver.status = status()
        self.after_spin = stale
        with self.assertRaisesRegex(ValueError, "IDLE"):
            self.run_wave()
        self.assertTrue(rs_guard.inhibited())

    def test_late_idle_never_hides_an_intervening_motor_fault(self):
        self.stale_status = True
        def delayed_status():
            if self.sent and self.ms-self.sent == 4250:
                self.state = replace(self.state, errors=("fault",))
        self.after_spin = delayed_status
        with self.assertRaisesRegex(ValueError, "故障"):
            self.run_wave()
        self.assertTrue(rs_guard.inhibited())

    def test_wave_display_reports_feedback_not_interpolated_goal(self):
        def lag():
            if self.sent and self.ms-self.sent == 2000:
                self.state = replace(self.state, positions=(*Q[:5], Q[5]+.049, Q[6]))
        self.after_spin = lag
        self.run_wave()
        samples = [call.kwargs.get("wrist_deg") for call in self.view.show.call_args_list]
        self.assertTrue(any(pair and abs(pair[0]-degrees(.049)) < 1e-8
                            and abs(pair[1]-degrees(.12)) < 1e-8 for pair in samples))

    def test_non_success_result_keeps_lock(self):
        self.fail_action = True
        with self.assertRaisesRegex(ValueError, "Action"):
            self.run_wave()
        self.assertTrue(rs_guard.inhibited())

    def test_lost_ack_cancels_only_own_goal(self):
        self.lost_ack = True
        with self.assertRaisesRegex(ValueError, "接收目标超时"):
            self.run_wave()
        self.assert_canceled()

    def assert_canceled(self):
        self.assertTrue(rs_guard.inhibited())
        self.cancel.call_async.assert_called_once()
        self.assertIs(self.cancel.call_async.call_args.args[0].goal_info.goal_id, self.goal_id)

    def test_window_close_during_motion_cancels(self):
        def show(*args, **kwargs):
            if kwargs["phase"] == "moving":
                raise KeyboardInterrupt
        self.view.show.side_effect = show
        with self.assertRaises(KeyboardInterrupt):
            self.run_wave()
        self.assert_canceled()

    def test_fault_mid_motion_cancels(self):
        def overheat():
            if self.sent:
                self.health.check.side_effect = ValueError("joint3 过温")
        self.after_spin = overheat
        with self.assertRaisesRegex(ValueError, "过温"):
            self.run_wave()
        self.assert_canceled()
