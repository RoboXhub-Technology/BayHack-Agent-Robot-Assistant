"""Attended homing against a simulated ROS graph, clock and CAN link."""
from contextlib import nullcontext, redirect_stderr
from dataclasses import replace
from io import StringIO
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
        self.confirm.assert_not_called()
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
        self.assert_blocked()
        self.confirm.assert_called_once()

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
