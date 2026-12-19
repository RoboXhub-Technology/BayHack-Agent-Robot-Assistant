"""Exercise the startup handoff using the same offline ROS and camera as the wave tests."""
from contextlib import ExitStack
from dataclasses import replace
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from bayhack import rs_guard, rs_home, rs_ros, rs_start

if __package__:
    from . import test_rs_wave as wave
else:
    import test_rs_wave as wave


ZERO = (0.,) * 7
HELD = replace(wave.STILL, positions=ZERO)


class StartupSequenceTests(unittest.TestCase):
    def setUp(self):
        # Compose the existing simulator without inheriting and rerunning its tests.
        self.rig = rig = wave.WaveTests()
        self.addCleanup(rig.doCleanups)
        rig.setUp()
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        rig.state = replace(wave.STILL, positions=(*wave.Q[:6], 0.))
        use(patch.multiple(wave, Q=ZERO, STILL=HELD))
        use(patch.object(rs_guard, "Driver", rig.hardware))
        use(patch.multiple(rs_home, LATCH=rs_guard.LATCH, Driver=rig.hardware, can_sample=rig.can,
                           time=rs_ros.time))
        srv = NS(Trigger=NS(Request=NS))
        use(patch.dict(sys.modules, {"std_srvs": NS(srv=srv), "std_srvs.srv": srv}))
        self.home = Mock()
        self.home.call_async.side_effect = self.return_home
        self.after_home = HELD
        node = rig.driver.node
        node.get_node_names_and_namespaces.return_value = [("reBotArmController", "/")]
        node.get_service_names_and_types_by_node.return_value = [
            ("/rebotarm/safe_home", ["std_srvs/srv/Trigger"])]
        node.create_client.side_effect = self.make_client
        use(patch("secrets.token_hex", return_value="abc123"))
        self.answer = use(patch("builtins.input", side_effect=["HOME-abc123"]))

    def make_client(self, kind, endpoint):
        if endpoint == "/rebotarm/safe_home":
            return self.home
        self.assertIn(endpoint, [name + "/_action/cancel_goal" for name in rs_ros.ACTION_TYPES])
        return self.rig.cancel

    def return_home(self, request):
        self.assertTrue(rs_guard.inhibited())
        self.assertTrue(self.answer.called)
        self.assertTrue(self.rig.health.before_send.called)
        self.rig.authorize.assert_not_called()
        self.rig.driver.status = NS(state_machine="IDLE")
        self.rig.state = self.after_home
        return wave.done(NS(success=True, message="safe_home complete"))

    def assert_single_wave(self):
        self.home.call_async.assert_called_once()
        self.rig.authorize.assert_called_once()
        self.assertEqual(self.rig.authorize.call_args.args[0].start, ZERO)
        point, = self.rig.goal.points
        self.assertEqual(point.positions, [0.] * 5 + [.12])
        self.assertTrue(self.rig.reply.done())
        self.assertFalse(rs_guard.inhibited())

    def test_confirmed_home_then_one_wave_from_zero(self):
        report = rs_start.run("can2")
        self.assertTrue(report["verified"])
        self.assertEqual(report["home"]["final_rad"], report["wave"]["start_rad"])
        self.answer.assert_called_once()
        self.assert_single_wave()

    def test_existing_lock_needs_separate_check_before_home(self):
        rs_guard.latch("prior")
        self.answer.side_effect = ["CHECK-abc123", "HOME-abc123"]
        rs_start.run("can2")
        self.assertEqual(self.answer.call_count, 2)
        self.assert_single_wave()

    def test_failed_health_recheck_keeps_existing_lock_and_sends_nothing(self):
        rs_guard.latch("prior")
        self.answer.side_effect = ["CHECK-abc123"]
        self.rig.health.ready.side_effect = ValueError("joint3 过温")
        with self.assertRaisesRegex(ValueError, "过温"):
            rs_start.run("can2")
        self.assertIn("prior", rs_guard.LATCH.read_text(encoding="utf-8"))
        self.home.call_async.assert_not_called()
        self.rig.capture.assert_not_called()
        self.rig.authorize.assert_not_called()
        self.assertIsNone(self.rig.goal)

    def test_check_token_does_not_authorize_home(self):
        rs_guard.latch("prior")
        self.answer.side_effect = ["CHECK-abc123", "CHECK-abc123"]
        with self.assertRaisesRegex(ValueError, "未确认"):
            rs_start.run("can2")
        self.home.call_async.assert_not_called()
        self.rig.capture.assert_not_called()

    def test_lost_hold_during_wrist_authorization_denies_goal(self):
        def drift(*_):
            # Within the ordinary 0.025 rad tolerance, outside the home envelope.
            self.rig.state = replace(HELD, positions=(0., 0., 0., -.02, 0., 0., 0.))
        self.rig.authorize.side_effect = drift
        with self.assertRaisesRegex(ValueError, "零位"):
            rs_start.run("can2")
        self.home.call_async.assert_called_once()
        self.rig.authorize.assert_called_once()
        self.assertIsNone(self.rig.goal)

    def assert_unverified_home(self):
        with self.assertRaises(ValueError):
            rs_start.run("can2")
        self.home.call_async.assert_called_once()
        self.assertTrue(rs_guard.inhibited())
        self.rig.capture.assert_not_called()
        self.rig.authorize.assert_not_called()
        self.assertIsNone(self.rig.goal)

    def test_service_success_but_no_enable(self):
        self.after_home = replace(HELD, enabled=False)
        self.assert_unverified_home()

    def test_service_success_but_joint_four_not_at_zero(self):
        self.after_home = replace(HELD, positions=(0., 0., 0., -.02, 0., 0., 0.))
        self.assert_unverified_home()
