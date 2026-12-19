"""ROS placeholder compatibility backed by real mode/fault evidence, never assumed."""
from collections import deque
from contextlib import ExitStack
from dataclasses import replace
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, Mock, patch

from bayhack import rs_mode_feedback as mode, rs_ros
from bayhack.rs import ENABLED_CODES, State
from bayhack.rs_can_feedback import Feedback


HELD = State((0., .1, .2, 0., 0., 0., 0.), (0.,)*7, ENABLED_CODES, True, True, "mit", "IDLE", ())


def frame(motor, at=10., run_mode=2, faults=()):
    return Feedback(motor, at, 0., 0., 0., 30., run_mode, faults)


class ModeFeedbackTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.now = 10.
        stack.enter_context(patch.object(mode, "time", NS(monotonic=lambda: self.now)))
        self.queue = deque()
        self.reader = MagicMock()
        self.reader.read.side_effect = lambda _: self.queue.popleft() if self.queue else None
        self.factory = stack.enter_context(patch.object(mode, "PassiveCAN"))
        self.factory.return_value.__enter__.return_value = self.reader
        self.observer = stack.enter_context(mode.ModeFeedback("can2"))

    def test_requires_fresh_type_two_evidence_for_every_motor(self):
        self.queue.extend(frame(motor) for motor in range(1, 7))
        self.assertFalse(self.observer.ready())
        self.assertIn("gripper", self.observer.diagnostic())
        self.queue.append(frame(7))
        self.assertTrue(self.observer.ready())
        self.assertEqual(self.observer.check(), ENABLED_CODES)
        self.factory.assert_called_once_with("can2", status_only=True)
        self.reader.read.assert_called_with(0.)
        self.assertFalse(hasattr(type(self.observer), "send"))

    def test_mode_zero_is_not_assumed_enabled(self):
        self.queue.extend(frame(motor, run_mode=0) for motor in range(1, 8))
        self.assertFalse(self.observer.ready())
        with self.assertRaisesRegex(ValueError, "未使能/RESET"):
            self.observer.check()

    def test_mode_change_and_stale_feedback_abort_immediately(self):
        self.queue.extend(frame(motor) for motor in range(1, 8))
        self.assertTrue(self.observer.ready())
        self.queue.append(frame(3, run_mode=1))
        with self.assertRaisesRegex(ValueError, "joint3.*标定中"):
            self.observer.check()
        self.queue.append(frame(3))
        self.assertEqual(self.observer.check(), ENABLED_CODES)
        self.now += .301
        with self.assertRaisesRegex(ValueError, "新鲜"):
            self.observer.check()

    def test_motor_fault_is_preserved_instead_of_becoming_an_unknown_code(self):
        self.queue.append(frame(2, faults=("overcurrent",)))
        with self.assertRaisesRegex(ValueError, "joint2.*overcurrent"):
            self.observer.ready()


class DriverCompatibilityTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.d = rs_ros.Driver.__new__(rs_ros.Driver)
        self.d.health = self.d.mode_feedback = None
        self.d.status, self.d.motors = object(), {}
        self.d.node, self.d.ros = Mock(), Mock()
        self.d.node.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
        self.snapshot = stack.enter_context(patch.object(rs_ros, "snapshot", return_value=replace(HELD, codes=(0,)*7)))
        self.observer = MagicMock()
        self.observer.ready.return_value = True
        self.observer.check.return_value = ENABLED_CODES
        self.factory = stack.enter_context(patch.object(mode, "ModeFeedback"))
        self.factory.return_value.__enter__.return_value = self.observer
        self.d.wait = Mock(side_effect=lambda ready, seconds, failure: ready())

    def test_zero_ros_codes_can_use_verified_can_modes_without_changing_ros_data(self):
        state = self.d.prepare_motion("can2", log=Mock())
        state.check(ENABLED_CODES)
        self.assertEqual(state.codes, ENABLED_CODES)
        self.assertEqual(self.snapshot.return_value.codes, (0,)*7)
        self.assertIs(self.d.mode_feedback, self.observer)
        self.factory.assert_called_once_with("can2")
        self.d.prepare_motion("can2", log=Mock())
        self.factory.assert_called_once()
        self.d.__exit__()
        self.observer.__exit__.assert_called_once()
        self.d.node.destroy_node.assert_called_once()

    def test_healthy_ros_modes_need_no_extra_can_socket(self):
        self.snapshot.return_value = HELD
        self.assertEqual(self.d.prepare_motion("can2"), HELD)
        self.factory.assert_not_called()

    def test_nonzero_ros_error_is_never_overridden(self):
        self.d.prepare_motion("can2", log=Mock())
        self.snapshot.return_value = replace(HELD, codes=(1, *ENABLED_CODES[1:]))
        state = self.d.state()
        self.assertEqual(state.codes[0], 1)
        with self.assertRaisesRegex(ValueError, "状态码"):
            state.check(ENABLED_CODES)

    def test_invalid_ros_mode_or_disabled_loop_does_not_open_fallback(self):
        for change in ({"enabled": False}, {"active": False}, {"mode": "pos_vel"}, {"errors": ("fault",)}):
            with self.subTest(change=change):
                self.snapshot.return_value = replace(HELD, codes=(0,)*7, **change)
                with self.assertRaises(ValueError):
                    self.d.prepare_motion("can2")
        self.factory.assert_not_called()

    def test_failed_or_cancelled_probe_closes_socket_and_preserves_cause(self):
        self.d.wait.side_effect = ValueError("电机 2 overcurrent")
        self.observer.diagnostic.return_value = "joint2 未使能"
        with self.assertRaisesRegex(ValueError, "overcurrent.*joint2"):
            self.d.prepare_motion("can2", log=Mock())
        self.observer.__exit__.assert_called_once()
        self.assertIsNone(self.d.mode_feedback)
        self.observer.__exit__.reset_mock()
        self.d.wait.side_effect = KeyboardInterrupt("stop")
        with self.assertRaises(KeyboardInterrupt):
            self.d.prepare_motion("can2", log=Mock())
        self.observer.__exit__.assert_called_once()

    def test_lost_can_mode_evidence_after_setup_cannot_dispatch_again(self):
        self.d.prepare_motion("can2", log=Mock())
        self.observer.check.side_effect = ValueError("joint3 反馈已过期")
        with self.assertRaisesRegex(ValueError, "joint3"):
            self.d.check_health()
