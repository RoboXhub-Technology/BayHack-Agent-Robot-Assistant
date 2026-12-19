"""Attended homing against a simulated ROS graph, clock and CAN link."""
from contextlib import nullcontext, redirect_stderr
from dataclasses import replace
from io import StringIO
from math import radians
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from bayhack import rs, rs_home
from bayhack.can_diag import Adapter, Link
from bayhack.rs import ENABLED_CODES, State


HOME = "/rebotarm/safe_home"
START = (0., .15, .12, 0., 0., 0., 0.)
ZERO = (0.,) * 7


class HomeCliTests(unittest.TestCase):
    def test_only_explicit_execute_flag_requests_motion(self):
        args = ["safe-home", "--channel", "can2"]
        with patch.object(rs_home, "run_home", return_value={}) as run, patch("builtins.print"):
            self.assertEqual(rs.main(args), 0)
            run.assert_called_once_with("can2", execute=False)
            run.reset_mock()
            self.assertEqual(rs.main([*args, "--execute"]), 0)
            run.assert_called_once_with("can2", execute=True)

    def test_missing_channel_and_shortened_execute_are_rejected(self):
        for args in (["--execute"], ["--channel", "can2", "--exec"]):
            with self.subTest(args=args), patch.object(rs_home, "run_home") as run, redirect_stderr(StringIO()):
                with self.assertRaises(SystemExit):
                    rs.main(["safe-home", *args])
                run.assert_not_called()


class HomeTests(unittest.TestCase):
    def setUp(self):
        self.trigger = NS(Request=NS)
        srv = NS(Trigger=self.trigger)
        self.apply_patch(patch.dict(sys.modules, {"std_srvs": NS(srv=srv), "std_srvs.srv": srv}))
        self.feedback = State(START, ZERO, ENABLED_CODES, True, True, "mit", "IDLE", ())
        self.stamp = 0
        self.adapter = Adapter("can2", "1-2.1", "8", 11)
        self.link = Link(True, True, "ERROR-ACTIVE", 1_000_000, 100, 100, 0, 0, 0, 0)
        self.client = Mock()
        self.client.service_is_ready.return_value = True
        self.client.call_async.side_effect = lambda _: self.reply()
        self.driver = Mock()
        self.driver.identity.return_value = "can2"
        self.driver.status = NS(state_machine="IDLE")
        self.driver.state.side_effect = lambda: self.feedback
        self.driver.feedback_stamps.side_effect = lambda: (self.stamp,) * 7
        self.driver.wait.side_effect = self.wait
        self.nodes = [("reBotArmController", "/")]
        node = self.driver.node
        node.get_node_names_and_namespaces.return_value = self.nodes
        node.get_service_names_and_types_by_node.return_value = [(HOME, ["std_srvs/srv/Trigger"])]
        node.create_client.side_effect = self.create_client
        self.open_driver = self.apply_patch(patch.object(rs_home, "Driver", return_value=nullcontext(self.driver)))
        self.lock = self.apply_patch(patch.object(rs_home, "operator_lock", return_value=nullcontext()))
        self.unlocked = self.apply_patch(patch.object(rs_home, "require_unlocked"))
        self.prompt = rs_home.confirm_home
        self.confirm = self.apply_patch(patch.object(rs_home, "confirm_home"))
        self.sample = self.apply_patch(patch.object(rs_home, "can_sample", side_effect=self.can_sample))
        self.latch = self.apply_patch(patch.object(rs_home, "latch"))
        self.marker = self.apply_patch(patch.object(rs_home, "LATCH"))

    def apply_patch(self, patcher):
        self.addCleanup(patcher.stop)
        return patcher.start()

    def create_client(self, kind, name):
        self.assertIs(kind, self.trigger)
        self.assertEqual(name, HOME)
        return self.client

    def can_sample(self, channel):
        self.assertEqual(channel, "can2")
        self.link = replace(self.link, rx=self.link.rx + 1, tx=self.link.tx + 1)
        return self.adapter, self.link

    def wait(self, ready, seconds, failure, monitor=None):
        for _ in range(int(seconds * 10) + 1):
            if ready():
                return
            self.stamp += 100_000_000
            if monitor is not None:
                monitor()
        raise ValueError(failure)

    def reply(self, *, position=ZERO, new_status=True, success=True):
        if new_status:
            self.driver.status = NS(state_machine="IDLE")
        self.feedback = replace(self.feedback, positions=position)
        return NS(done=lambda: True, result=lambda: NS(success=success, message="test"))

    def assert_blocked(self):
        with self.assertRaises(ValueError):
            rs_home.run_home("can2", execute=True)
        self.client.call_async.assert_not_called()

    def assert_uncertain(self):
        with redirect_stderr(StringIO()) as notice, self.assertRaises(ValueError):
            rs_home.run_home("can2", execute=True)
        self.assertIn("已锁定", notice.getvalue())
        self.assertIn("勿重试", notice.getvalue())
        self.client.call_async.assert_called_once()
        self.latch.assert_called()
        self.marker.unlink.assert_not_called()

    def test_preview_never_calls_service(self):
        self.assertEqual(rs_home.run_home("can2")["mode"], "preview")
        self.driver.start_health.assert_called_once_with("can2")
        self.confirm.assert_not_called()
        self.client.call_async.assert_not_called()

    def test_signed_home_changes_are_visible_in_preview_and_before_confirmation(self):
        start = tuple(map(radians, (30.83, 1., 2., -6.5, 0., -3.25))) + (.03,)
        self.feedback = replace(self.feedback, positions=start)
        report = rs_home.run_home("can2")
        self.assertEqual(report["start_rad"], start)
        self.assertEqual(report["joint_delta_deg"], {
            "J1": -30.83, "J2": -1., "J3": -2., "J4": 6.5, "J5": 0., "J6": 3.25})
        self.assertTrue(report["closes_gripper"])
        self.confirm.side_effect = self.prompt
        notice = StringIO()

        def decline():
            text = notice.getvalue()
            self.assertIn("先闭爪", text)
            self.assertIn("不预测轨迹", text)
            self.assertIn("J1 -30.83°  J2 -1.00°  J3 -2.00°  J4 +6.50°  J5 +0.00°  J6 +3.25°", text)
            self.assertNotIn("J7", text)
            self.assertLess(text.index("J1 "), text.index("HOME-"))
            return "no"

        with redirect_stderr(notice), patch.object(sys.stdin, "isatty", return_value=True), \
                patch.object(notice, "isatty", return_value=True), patch("builtins.input", side_effect=decline) as answer:
            self.assert_blocked()
        answer.assert_called_once()

    def test_health_fault_after_confirmation_blocks_trigger_and_keeps_lock(self):
        self.driver.check_health.side_effect = ValueError("过温")
        with redirect_stderr(StringIO()), self.assertRaisesRegex(ValueError, "过温"):
            rs_home.run_home("can2", execute=True)
        self.assertEqual(self.driver.start_health.call_count, 2)
        self.client.call_async.assert_not_called()
        self.latch.assert_called()
        self.marker.unlink.assert_not_called()

    def test_rejects_unconfirmed_can_hold_before_confirmation_and_before_dispatch(self):
        for index in range(3):
            with self.subTest(index=index):
                self.driver.check_hold.side_effect = [None]*index+[ValueError("未确认静止")]
                self.assert_blocked()
                self.marker.unlink.assert_not_called()

    def test_latch_race_cannot_send_or_delete_other_marker(self):
        self.latch.return_value = False
        self.assert_blocked()
        self.marker.unlink.assert_not_called()

    def test_post_home_joint_check_cannot_be_overridden_by_successful_service(self):
        self.driver.check_hold.side_effect = [None, None, None, ValueError("转矩突变")]
        self.assert_uncertain()

    def test_preview_lists_all_excess_speeds_even_with_stable_positions(self):
        self.feedback = replace(self.feedback, velocities=(.05, -.213629, .140387, -.05, 0., 0., -.051))
        with redirect_stderr(StringIO()) as notice:
            self.assertEqual(rs.main(["safe-home", "--channel", "can2"]), 1)
        text = notice.getvalue()
        self.assertIn("joint2 速度 -0.213629 rad/s，绝对值上限 0.05 rad/s", text)
        self.assertIn("joint3 速度 +0.140387 rad/s", text)
        self.assertIn("gripper 速度 -0.051000 rad/s", text)
        self.assertNotIn("joint1", text)
        self.assertNotIn("joint4", text)
        self.assertNotIn("位置偏差", text)
        self.confirm.assert_not_called()
        self.client.call_async.assert_not_called()
        self.latch.assert_not_called()

    def test_final_recheck_distinguishes_both_position_references_without_rereading(self):
        # Mock only the completed windows to inject a different last snapshot.
        # Joint 1 moved from the prompt pose, joint 4 from the latest window.
        window = replace(self.feedback, positions=(.02, .15, .12, .02, 0., 0., 0.))
        latest = replace(self.feedback, positions=(.03, .15, .12, -.01, 0., 0., 0.),
                         velocities=(0., 0., 0., 0., .051, 0., 0.))
        self.driver.state.side_effect = [self.feedback, latest]
        with patch.object(rs_home, "stationary", side_effect=[self.feedback, window]):
            with self.assertRaises(ValueError) as failure:
                rs_home.run_home("can2", execute=True)
        text = str(failure.exception)
        self.assertIn("joint1 位置偏差（实测 - 确认前位置）+0.030000 rad，容差 ±0.025 rad", text)
        self.assertIn("joint4 位置偏差（实测 - 静止窗口末次位置）-0.030000 rad，容差 ±0.025 rad", text)
        self.assertEqual(text.count("位置偏差"), 2)
        self.assertIn("joint5 速度 +0.051000 rad/s", text)
        self.assertEqual(self.driver.state.call_count, 2)
        self.confirm.assert_called_once()
        self.client.call_async.assert_not_called()
        self.latch.assert_not_called()

    def test_either_position_reference_alone_blocks_homing_at_zero_speed(self):
        window = replace(self.feedback, positions=(.02, *START[1:]))
        for offset, label in ((.03, "确认前位置"), (-.01, "静止窗口末次位置")):
            with self.subTest(label=label), patch.object(rs_home, "stationary", return_value=window):
                self.driver.state.side_effect = [replace(self.feedback, positions=(offset, *START[1:]))]
                with self.assertRaises(ValueError) as failure:
                    rs_home.preflight(self.driver, "can2", reference=START)
                self.assertIn(f"joint1 位置偏差（实测 - {label}）", str(failure.exception))
                self.assertEqual(str(failure.exception).count("位置偏差"), 1)
                self.assertNotIn("速度", str(failure.exception))
        self.client.call_async.assert_not_called()

    def test_preview_accepts_exact_speed_and_position_limits(self):
        self.driver.state.side_effect = [replace(self.feedback, positions=(.025, *START[1:6], .08),
                                                 velocities=(.05, -.05, 0., 0., 0., 0., -.05))]
        with patch.object(rs_home, "stationary", return_value=self.feedback):
            self.assertEqual(rs_home.run_home("can2")["mode"], "preview")
        self.client.call_async.assert_not_called()

    def test_single_request_after_confirm_and_fresh_checks(self):
        def accepted(positions, channel):
            self.assertEqual((tuple(positions), channel), (START, "can2"))
            self.assertEqual(self.open_driver.call_count, 1)
            self.client.call_async.assert_not_called()

        def homing(_):
            self.latch.assert_called()
            self.marker.unlink.assert_not_called()
            return self.reply()

        self.confirm.side_effect = accepted
        self.client.call_async.side_effect = homing
        report = rs_home.run_home("can2", execute=True)
        self.assertTrue(report["verified"])
        self.lock.assert_called_once()
        self.confirm.assert_called_once()
        self.assertEqual(self.open_driver.call_count, 2)
        self.client.call_async.assert_called_once()
        self.marker.unlink.assert_called_once()

    def test_wrong_code_at_interactive_prompt(self):
        self.confirm.side_effect = self.prompt
        with patch.object(sys.stdin, "isatty", return_value=True), patch.object(sys.stderr, "isatty", return_value=True), \
                patch("builtins.print"), patch("builtins.input", return_value="no") as answer:
            self.assert_blocked()
        answer.assert_called_once()

    def test_non_interactive_input_never_requests_home(self):
        self.confirm.side_effect = self.prompt
        with patch.object(sys.stdin, "isatty", return_value=False), patch("builtins.input") as answer:
            self.assert_blocked()
        answer.assert_not_called()

    def test_fault_interlock_prevents_request(self):
        self.unlocked.side_effect = ValueError("现场故障未排除")
        self.assert_blocked()

    def test_unsafe_status_never_sends(self):
        initial = self.feedback
        for changes in (dict(enabled=False), dict(active=False), dict(errors=("fault",)),
                        dict(codes=(2,) * 6 + (1,)), dict(state="TRAJ_RUNNING"),
                        dict(state="GRAVITY_COMP"), dict(state="SAFE_HOMING"), dict(mode="pos_vel"),
                        dict(positions=(*START[:6], -.003)),
                        dict(positions=(*START[:6], .081)), dict(positions=(0., -.01, *START[2:]))):
            with self.subTest(changes=changes):
                self.feedback = replace(initial, **changes)
                self.driver.status = NS(state_machine=self.feedback.state)
                self.assert_blocked()

    def test_moving_encoder_even_with_zero_reported_velocity(self):
        self.driver.state.side_effect = lambda: replace(
            self.feedback, positions=(self.stamp * 1e-9 * .2, *START[1:]))
        self.assert_blocked()

    def test_stationary_window_reports_every_axis_outside_start_tolerance_immediately(self):
        moved = replace(self.feedback, positions=(.026, .15, .12, -.032, .025, 0., .08))
        self.driver.state.side_effect = [self.feedback, moved]
        with self.assertRaises(ValueError) as failure:
            rs_home.run_home("can2", execute=True)
        text = str(failure.exception)
        self.assertIn("joint1 位置偏差（实测 - 复检起点）+0.026000 rad，容差 ±0.025 rad", text)
        self.assertIn("joint4 位置偏差（实测 - 复检起点）-0.032000 rad，容差 ±0.025 rad", text)
        self.assertEqual(text.count("位置偏差"), 2)
        self.assertEqual(self.driver.state.call_count, 2)
        self.confirm.assert_not_called()
        self.client.call_async.assert_not_called()

    def test_negative_gripper_preview_keeps_six_decimal_places(self):
        self.feedback = replace(self.feedback, positions=(*START[:6], -.00076699))
        with redirect_stderr(StringIO()) as notice:
            self.assertEqual(rs.main(["safe-home", "--channel", "can2"]), 1)
        self.assertIn("夹爪反馈 -0.000767 rad 超出配置范围 [0, 0.08]", notice.getvalue())
        self.client.call_async.assert_not_called()

    def test_stale_feedback(self):
        self.driver.state.side_effect = ValueError("joint1 反馈过期")
        self.assert_blocked()

    def test_single_frozen_encoder_cannot_prove_stationary(self):
        self.driver.feedback_stamps.side_effect = lambda: (self.stamp,) * 6 + (0,)
        self.assert_blocked()

    def test_position_change_during_confirmation(self):
        def moved(*_):
            self.feedback = replace(self.feedback, positions=(.1, *START[1:]))
        self.confirm.side_effect = moved
        with self.assertRaises(ValueError) as failure:
            rs_home.run_home("can2", execute=True)
        self.assertIn("joint1 位置偏差（实测 - 复检起点）+0.100000 rad", str(failure.exception))
        self.confirm.assert_called_once()
        self.client.call_async.assert_not_called()

    def test_wrong_channel(self):
        self.driver.identity.return_value = "can0"
        self.assert_blocked()

    def test_new_adapter_during_check(self):
        def unplugged(channel):
            self.adapter = replace(self.adapter, ifindex=self.adapter.ifindex + 1)
            return self.can_sample(channel)
        self.sample.side_effect = unplugged
        self.assert_blocked()

    def test_can_traffic_and_error_counters(self):
        for field in ("rx", "tx", "rx_errors", "tx_errors"):
            with self.subTest(field=field):
                def faulty_sample(channel):
                    adapter, link = self.can_sample(channel)
                    value = 100 if field in ("rx", "tx") else link.rx
                    return adapter, replace(link, **{field: value})
                self.sample.side_effect = faulty_sample
                self.assert_blocked()

    def test_duplicate_provider(self):
        self.nodes.append(("unexpected_server", "/"))
        self.assert_blocked()

    def test_controller_name_collision(self):
        self.nodes.append(("reBotArmController", "/"))
        self.assert_blocked()

    def test_incorrect_service_type(self):
        self.driver.node.get_service_names_and_types_by_node.return_value = [(HOME, ["std_srvs/srv/Empty"])]
        self.assert_blocked()

    def test_service_unavailable(self):
        self.client.service_is_ready.return_value = False
        self.assert_blocked()

    def test_missing_reply_latches_without_retry(self):
        self.client.call_async.side_effect = lambda _: NS(done=lambda: False)
        self.assert_uncertain()

    def test_rejected_request_latches_without_retry(self):
        self.client.call_async.side_effect = lambda _: self.reply(success=False)
        self.assert_uncertain()

    def test_cached_idle_does_not_confirm_return(self):
        self.client.call_async.side_effect = lambda _: self.reply(new_status=False)
        self.assert_uncertain()

    def test_republished_pre_home_status_cannot_confirm_return(self):
        stamp = NS(sec=0, nanosec=1)
        self.driver.status.header = NS(stamp=stamp)
        def replay(_):
            reply = self.reply()
            self.driver.status.header = NS(stamp=stamp)
            return reply
        self.client.call_async.side_effect = replay
        self.assert_uncertain()

    def test_idle_ahead_of_motor_topics_needs_seven_post_idle_updates_then_full_hold(self):
        def delayed(_):
            reply = self.reply()
            idle = self.stamp + 100_000_000
            sec, nanosec = divmod(idle, 1_000_000_000)
            self.driver.status.header = NS(stamp=NS(sec=sec, nanosec=nanosec))
            self.j4_update = idle + 100_000_000
            # A queued J4 sample is newer than its cached predecessor but was
            # published before IDLE. It must not be used to judge final position.
            def stamps():
                t = self.stamp
                j4 = t-1 if t == idle else t
                return (t, t, t, j4, t, t, t)
            self.driver.feedback_stamps.side_effect = stamps
            self.driver.state.side_effect = lambda: (
                replace(self.feedback, positions=(0., 0., 0., -.03, 0., 0., 0.))
                if self.stamp < self.j4_update else self.feedback)
            return reply

        self.client.call_async.side_effect = delayed
        self.assertTrue(rs_home.run_home("can2", execute=True)["verified"])
        self.assertGreaterEqual(self.stamp - self.j4_update, 350_000_000)
        self.client.call_async.assert_called_once()

    def test_new_off_target_joint_cannot_be_waited_out_while_gripper_lags(self):
        def off_target(_):
            at = self.stamp
            self.driver.feedback_stamps.side_effect = lambda: (self.stamp,) * 6 + (
                at if self.stamp <= at + 100_000_000 else self.stamp,)
            self.driver.state.side_effect = lambda: (
                replace(self.feedback, positions=(0., 0., 0., -.03, 0., 0., 0.))
                if self.stamp == at + 100_000_000 else self.feedback)
            return self.reply()

        self.client.call_async.side_effect = off_target
        self.assert_uncertain()

    def test_bad_post_idle_sample_already_received_when_service_replies(self):
        def late_reply(_):
            reply = self.reply()
            at = self.stamp
            sec, nanosec = divmod(at - 1, 1_000_000_000)
            self.driver.status.header = NS(stamp=NS(sec=sec, nanosec=nanosec))
            self.driver.state.side_effect = lambda: (
                replace(self.feedback, positions=START) if self.stamp == at else self.feedback)
            return reply

        self.client.call_async.side_effect = late_reply
        self.assert_uncertain()

    def test_controller_cannot_reenter_homing_while_waiting_for_new_feedback(self):
        def reenter(_):
            at = self.stamp
            self.driver.state.side_effect = lambda: (
                replace(self.feedback, state="SAFE_HOMING")
                if self.stamp == at + 100_000_000 else self.feedback)
            return self.reply()

        self.client.call_async.side_effect = reenter
        self.assert_uncertain()

    def test_gripper_feedback_must_advance_after_service_reply(self):
        def stuck(_):
            last = self.stamp
            self.driver.feedback_stamps.side_effect = lambda: (self.stamp,) * 6 + (last,)
            return self.reply()

        self.client.call_async.side_effect = stuck
        self.assert_uncertain()

    def test_service_success_with_joint_still_away_from_home(self):
        self.client.call_async.side_effect = lambda _: self.reply(position=START)
        self.assert_uncertain()

    def test_service_success_with_nonzero_speed_at_zero(self):
        def moving(_):
            self.feedback = replace(self.feedback, velocities=(.2,) + (0.,) * 6)
            return self.reply()

        self.client.call_async.side_effect = moving
        self.assert_uncertain()

    def test_transient_fault_while_waiting_for_service_result(self):
        def midway(_):
            sent_at = self.stamp

            def done():
                if self.stamp - sent_at < 200_000_000:
                    self.feedback = replace(self.feedback, errors=("fault",))
                    return False
                self.feedback = replace(self.feedback, errors=())
                self.reply()
                return True

            return NS(done=done, result=lambda: NS(success=True, message="test"))

        self.client.call_async.side_effect = midway
        self.assert_uncertain()
