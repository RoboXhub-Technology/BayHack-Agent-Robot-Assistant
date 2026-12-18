from contextlib import redirect_stderr
from dataclasses import replace
from io import StringIO
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bayhack.rs import ENABLED_CODES, State
from bayhack.rs_gravity import GUIDING, HOLDING, START, STOP, GravityAssist, StationaryPositions


class GravityAssistTests(unittest.TestCase):
    def setUp(self):
        trigger = SimpleNamespace(Request=object)
        ros_modules = patch.dict(sys.modules, {"std_srvs": SimpleNamespace(srv=SimpleNamespace(Trigger=trigger)),
                                               "std_srvs.srv": SimpleNamespace(Trigger=trigger)})
        ros_modules.start()
        self.addCleanup(ros_modules.stop)
        self.feedback = State((0., 1., 1.2, 0., 0., 0., 2.1), (0.,) * 7,
                              ENABLED_CODES, True, True, "mit", HOLDING, ())
        self.stamp = 0
        self.drift = 0.
        self.clients = {START: Mock(), STOP: Mock()}
        self.driver = Mock()
        self.driver.identity.return_value = "can2"
        self.driver.node.create_client.side_effect = lambda _, endpoint: self.clients[endpoint]
        self.driver.node.get_node_names_and_namespaces.return_value = [("reBotArmController", "/")]
        self.services = [(endpoint, ["std_srvs/srv/Trigger"]) for endpoint in self.clients]
        self.driver.node.get_service_names_and_types_by_node.return_value = self.services
        self.driver.state.side_effect = lambda: replace(
            self.feedback, positions=(self.feedback.positions[0] + self.stamp * 1e-9 * self.drift,
                                      *self.feedback.positions[1:]))
        self.driver.feedback_stamps.side_effect = lambda: (self.stamp,) * 7
        self.driver.wait.side_effect = self.wait
        self.publish_state(HOLDING)
        for endpoint, mode in ((START, GUIDING), (STOP, HOLDING)):
            self.clients[endpoint].service_is_ready.return_value = True
            self.clients[endpoint].call_async.side_effect = lambda _, target=mode: self.reply(target)

    def wait(self, ready, seconds, failure):
        for _ in range(int(seconds * 10) + 1):
            if ready():
                return
            self.stamp += 100_000_000
        raise ValueError(failure)

    def publish_state(self, mode):
        self.feedback = replace(self.feedback, state=mode)
        self.driver.status = SimpleNamespace(state_machine=mode)

    def reply(self, target):
        self.publish_state(target)
        return SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(success=True))

    def joint2_on_start(self, *readings, initial=.004218, joint3=.015, **changes):
        self.publish_state(HOLDING)
        self.driver.state.side_effect = lambda: self.feedback
        self.feedback = replace(self.feedback, positions=(0., initial, .015, 0., 0., 0., 0.))

        def start(_):
            self.start_stamp = self.stamp
            seq = iter(readings)

            def feedback():
                q = list(self.feedback.positions)
                q[1:3] = next(seq, readings[-1]), joint3
                return replace(self.feedback, positions=tuple(q), **changes)

            self.driver.state.side_effect = feedback
            return self.reply(GUIDING)

        self.clients[START].call_async.side_effect = start
        return GravityAssist(self.driver, "can2")

    def test_start_rebuilds_full_window_after_brief_joint2_undershoot(self):
        session = self.joint2_on_start(.004218, .004218, -.003, .004218)
        with redirect_stderr(StringIO()) as notice:
            session.start()
        self.assertIn("joint2 = -0.003000 rad", notice.getvalue())
        # Dip at +0.2 s, fresh stable window from +0.3 s.
        self.assertGreaterEqual(self.stamp - self.start_stamp, 700_000_000)
        self.assertEqual(session.mode, GUIDING)
        self.assertFalse(session.ready_to_sample())
        self.clients[START].call_async.assert_called_once()
        self.clients[STOP].call_async.assert_not_called()
        session.hold()
        self.assertTrue(session.ready_to_sample())

    def test_in_range_readings_near_joint2_zero_need_no_special_handling(self):
        session = self.joint2_on_start(.017257, initial=.016107, joint3=.035283)
        with redirect_stderr(StringIO()) as notice:
            session.start()
            session.hold()
        self.assertEqual(notice.getvalue(), "")
        self.assertTrue(session.ready_to_sample())

    def test_persistent_joint2_undershoot_locks_without_automatic_service_calls(self):
        session = self.joint2_on_start(-.003)
        with redirect_stderr(StringIO()), self.assertRaisesRegex(
                ValueError, r"切换后.*GRAVITY_COMP.*joint2 = -0.003000 rad.*G/H.*bayhack.rs status"):
            session.start()
        self.assertIsNone(session.mode)
        self.assertFalse(session.ready_to_sample())
        for request in (session.start, session.hold):
            with self.assertRaisesRegex(ValueError, "已锁定"):
                request()
        self.clients[START].call_async.assert_called_once()
        self.clients[STOP].call_async.assert_not_called()

    def test_no_grace_for_large_late_upper_or_displaced_joint2_reading(self):
        for initial, readings in ((.004, [-.009, .004]), (.004, [.004] * 4 + [-.001, .004]),
                                  (3.139, [3.141, 3.139]), (.024, [-.003, .024])):
            with self.subTest(initial=initial, readings=readings):
                session = self.joint2_on_start(*readings, initial=initial)
                with self.assertRaisesRegex(ValueError, "切换后.*joint2"):
                    session.start()
                self.assertIsNone(session.mode)

    def test_joint2_dip_does_not_hide_fault_or_another_limit_violation(self):
        for changes, text in ((dict(errors=("fault",)), "故障"),
                              (dict(joint3=-.001), "joint2.*joint3"),
                              (dict(velocities=(float("nan"),) * 7), "速度反馈异常")):
            with self.subTest(changes=changes):
                session = self.joint2_on_start(-.001, .004, **changes)
                with self.assertRaisesRegex(ValueError, text):
                    session.start()

    def test_no_joint2_grace_after_stop(self):
        session = self.joint2_on_start(.004)
        session.start()

        def stop(_):
            readings = iter([-.001, .004])
            self.driver.state.side_effect = lambda: replace(
                self.feedback, positions=(0., next(readings, .004), *self.feedback.positions[2:]))
            return self.reply(HOLDING)

        self.clients[STOP].call_async.side_effect = stop
        with self.assertRaisesRegex(ValueError, "切换后.*IDLE.*joint2"):
            session.hold()
        self.assertIsNone(session.mode)
        self.assertFalse(session.ready_to_sample())

    def test_joint2_below_zero_is_rejected_before_both_services(self):
        session = GravityAssist(self.driver, "can2")
        initial = self.feedback.positions
        invalid = (0., -.000384, *initial[2:])
        self.feedback = replace(self.feedback, positions=invalid)
        self.assertFalse(session.ready_to_sample())
        with self.assertRaisesRegex(ValueError, "切换前.*未发送.*joint2 = -0.000384 rad"):
            session.start()
        self.clients[START].call_async.assert_not_called()
        self.feedback = replace(self.feedback, positions=initial)
        session.start()
        self.feedback = replace(self.feedback, positions=invalid)
        with self.assertRaisesRegex(ValueError, "切换前.*joint2"):
            session.hold()
        self.clients[STOP].call_async.assert_not_called()

    def test_existing_gravity_mode_needs_local_check_before_capture(self):
        self.publish_state(GUIDING)
        with self.assertRaisesRegex(ValueError, "仍在 GRAVITY_COMP.*bayhack.rs status"):
            GravityAssist(self.driver, "can2")
        self.driver.node.create_client.assert_not_called()

    def test_operator_can_guide_and_hold_without_other_service_requests(self):
        self.feedback = replace(self.feedback, velocities=(0.2,) + (0.,) * 6)
        session = GravityAssist(self.driver, "can2")
        self.assertTrue(session.ready_to_sample())
        self.clients[START].call_async.assert_not_called()
        session.start()
        self.assertEqual(session.mode, GUIDING)
        self.assertFalse(session.ready_to_sample())
        self.feedback = replace(self.feedback, positions=(.1, 1.2, 1.3, .15, .12, 0., 2.1))
        session.hold()
        self.assertEqual(session.mode, HOLDING)
        self.assertTrue(session.ready_to_sample())
        self.clients[START].call_async.assert_called_once()
        self.clients[STOP].call_async.assert_called_once()
        self.assertEqual(self.driver.node.create_client.call_count, 2)

    def test_mode_switches_require_expected_controller_and_unique_service(self):
        with self.assertRaisesRegex(ValueError, "通道"):
            GravityAssist(self.driver, "can0")
        session = GravityAssist(self.driver, "can2")
        self.driver.node.get_node_names_and_namespaces.return_value.append(("extra_server", "/"))
        with self.assertRaisesRegex(ValueError, "唯一"):
            session.start()
        self.clients[START].call_async.assert_not_called()

    def test_duplicate_controller_at_mode_change_blocks_service_request(self):
        session = GravityAssist(self.driver, "can2")
        self.driver.node.get_node_names_and_namespaces.return_value.append(("reBotArmController", "/"))
        with self.assertRaisesRegex(ValueError, "2 个同名"):
            session.start()
        self.clients[START].call_async.assert_not_called()

    def test_holding_requires_stationary_feedback_and_fixed_gripper_opening(self):
        session = GravityAssist(self.driver, "can2")
        session.start()
        self.drift = 0.25
        with self.assertRaisesRegex(ValueError, "静止"):
            session.hold()
        self.clients[STOP].call_async.assert_not_called()
        self.assertEqual(session.mode, GUIDING)
        self.drift = 0.
        self.feedback = replace(self.feedback, positions=(*self.feedback.positions[:6], 2.3))
        with self.assertRaisesRegex(ValueError, "开度"):
            session.hold()
        self.clients[STOP].call_async.assert_not_called()

    def test_negative_gripper_feedback_is_accepted_for_gravity_assist(self):
        for position in (-.003, -.473, -.5):
            with self.subTest(position=position):
                self.feedback = replace(self.feedback, positions=(*self.feedback.positions[:6], position))
                session = GravityAssist(self.driver, "can2")
                session.start()
                session.hold()
                self.assertTrue(session.ready_to_sample())

    def test_out_of_range_gripper_feedback_refuses_gravity_assist(self):
        self.feedback = replace(self.feedback, positions=(*self.feedback.positions[:6], -.501))
        with self.assertRaisesRegex(ValueError, "超出配置范围"):
            GravityAssist(self.driver, "can2")
        self.driver.node.create_client.assert_not_called()

    def test_acknowledgement_without_reported_mode_does_not_confirm_hold(self):
        session = GravityAssist(self.driver, "can2")
        session.start()
        self.clients[STOP].call_async.side_effect = lambda _: SimpleNamespace(
            done=lambda: True, result=lambda: SimpleNamespace(success=True))
        with self.assertRaisesRegex(ValueError, "未收到.*IDLE"):
            session.hold()
        self.assertFalse(session.ready_to_sample())
        with self.assertRaisesRegex(ValueError, "未确认"):
            session.hold()
        self.clients[STOP].call_async.assert_called_once()

    def test_acknowledgement_after_position_jump_does_not_confirm_guide(self):
        session = GravityAssist(self.driver, "can2")

        def jump(_):
            self.feedback = replace(self.feedback, positions=(.1, *self.feedback.positions[1:]))
            return self.reply(GUIDING)

        self.clients[START].call_async.side_effect = jump
        with self.assertRaisesRegex(ValueError, "切换后"):
            session.start()
        self.assertIsNone(session.mode)
        self.clients[STOP].call_async.assert_not_called()

    def test_no_retry_or_mode_change_on_exit_after_lost_reply(self):
        session = GravityAssist(self.driver, "can2")
        self.clients[START].call_async.side_effect = lambda _: SimpleNamespace(done=lambda: False)
        with self.assertRaisesRegex(ValueError, "超时"):
            session.start()
        self.assertIsNone(session.mode)
        self.assertFalse(session.ready_to_sample())
        with self.assertRaisesRegex(ValueError, "未确认"):
            session.start()
        with redirect_stderr(StringIO()) as output:
            session.report_exit()
        self.assertIn("可能仍在运行", output.getvalue())
        self.clients[START].call_async.assert_called_once()
        self.clients[STOP].call_async.assert_not_called()


class StationaryPositionsTests(unittest.TestCase):
    def test_all_seven_must_refresh_after_transition_and_discard(self):
        positions = (0., .017, .035, 0., 0., 0., 0.)
        window = StationaryPositions((1,) * 7)
        self.assertFalse(window.update(positions, (2,) * 6 + (1,)))
        self.assertIsNone(window.started)
        self.assertFalse(window.update(positions, (2,) * 7))
        self.assertFalse(window.update(None, (3,) * 7))
        self.assertFalse(window.update(positions, (3,) * 6 + (4,)))
        self.assertIsNone(window.started)
        self.assertFalse(window.update(positions, (4,) * 7))
        self.assertEqual(window.started, (4,) * 7)
        with self.assertRaisesRegex(ValueError, "时间戳倒退"):
            window.update(None, (4,) * 6 + (2,))

    def test_every_encoder_must_produce_fresh_samples_across_the_window(self):
        window = StationaryPositions()
        positions = (0., 1., 1.2, 0., 0., 0., -.473)
        self.assertFalse(window.update(positions, (0,) * 7))
        self.assertFalse(window.update(positions, (200_000_000,) * 6 + (0,)))
        self.assertFalse(window.update(positions, (400_000_000,) * 6 + (0,)))
        self.assertFalse(window.update(positions, (410_000_000,) * 7))
        self.assertTrue(window.update(positions, (420_000_000,) * 7))

    def test_motion_of_one_encoder_invalidates_the_window(self):
        window = StationaryPositions()
        positions = (0., 1., 1.2, 0., 0., 0., -.473)
        self.assertFalse(window.update(positions, (0,) * 7))
        self.assertFalse(window.update(positions, (200_000_000,) * 7))
        self.assertFalse(window.update((.012, *positions[1:]), (400_000_000,) + (200_000_000,) * 6))
        self.assertFalse(window.update((.012, *positions[1:]), (410_000_000,) * 7))
