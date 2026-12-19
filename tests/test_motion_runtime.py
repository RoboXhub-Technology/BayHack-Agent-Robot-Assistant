"""Autonomous tasks against a deterministic backend, without ROS or hardware."""
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from bayhack import motion_runtime as runtime, rs
from bayhack.rs_limits import check_duration
from bayhack.rs_ros import Driver


class Backend:
    def __init__(self, stop, update):
        self.stop, self.update = stop, update
        self.positions = (0., .1, .2, 0., 0., 0., -.001)
        self.moves = []
        self.after_move = lambda: None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def state(self):
        return rs.State(self.positions, (0.,)*7, rs.ENABLED_CODES, True, True, "mit", "IDLE", ())

    def move(self, channel, motion):
        self.moves.append(motion)
        self.positions = motion.end
        self.after_move()
        return self.state()


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.stop = threading.Event()
        self.backend = Backend(self.stop, lambda _: None)
        self.settings = runtime.RunSettings(cycles=2)

    def run_task(self, key="round-trip", **options):
        runtime.run_feature(key, self.settings, simulate=True, stop=self.stop, log=lambda _: None,
                            backend_factory=lambda *_: self.backend, **options)

    def test_roundtrip_uses_measured_origin_without_confirmation_or_drift(self):
        origin = self.backend.positions
        with patch("builtins.input", side_effect=AssertionError("no terminal prompt")):
            self.run_task()
        self.assertEqual(len(self.backend.moves), 4)
        self.assertEqual(self.backend.positions, origin)
        for out, back in zip(self.backend.moves[::2], self.backend.moves[1::2]):
            self.assertEqual(out.start, origin)
            self.assertEqual(out.end[:5], origin[:5])
            self.assertEqual(out.end[6], origin[6])
            self.assertEqual(back.end, origin)

    def test_old_inhibit_file_does_not_gate_a_hardware_task_or_get_deleted(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(rs, "SITE", Path(folder)/"b601-rs.json"):
            marker = rs.SITE.with_suffix(".inhibit")
            marker.write_text("old fault", encoding="utf-8")
            runtime.run_feature("round-trip", self.settings, backend_factory=lambda *_: self.backend,
                                stop=self.stop, log=lambda _: None)
            self.assertEqual(marker.read_text(encoding="utf-8"), "old fault")
            self.assertEqual(len(self.backend.moves), 4)

    def test_stop_before_dispatch_and_between_legs_prevents_new_targets(self):
        self.stop.set()
        with self.assertRaises(runtime.MotionStopped):
            self.run_task()
        self.assertFalse(self.backend.moves)
        self.stop.clear()
        self.backend.after_move = self.stop.set
        with self.assertRaises(runtime.MotionStopped):
            self.run_task()
        self.assertEqual(len(self.backend.moves), 1)

    def test_driver_error_is_not_retried_or_followed_by_return_motion(self):
        self.backend.move = Mock(side_effect=ValueError("controller fault"))
        with self.assertRaisesRegex(ValueError, "controller fault"):
            self.run_task()
        self.backend.move.assert_called_once()

    def test_invalid_motion_is_rejected_before_first_command(self):
        for changes in ({"amplitude_rad": 7.}, {"seconds": .01}, {"cycles": 0},
                        {"amplitude_rad": float("nan")}):
            with self.subTest(changes=changes):
                self.settings = replace(runtime.RunSettings(), **changes)
                with self.assertRaises(ValueError):
                    self.run_task()
                self.assertFalse(self.backend.moves)

    def test_near_joint_limit_roundtrip_goes_inward(self):
        self.backend.positions = (*self.backend.positions[:5], 3.13, 0.)
        self.run_task()
        self.assertLess(self.backend.moves[0].end[5], 3.13)
        self.assertEqual(self.backend.positions[5], 3.13)

    def test_single_target_and_status_are_registered_features(self):
        self.settings = replace(self.settings, target_rad=(0., .1, .2, 0., 0., .8))
        self.run_task("status")
        self.assertFalse(self.backend.moves)
        self.run_task("move")
        self.assertEqual(len(self.backend.moves), 1)
        self.assertEqual(self.backend.positions[:6], self.settings.target_rad)

    def test_mit_and_controller_errors_still_block_dispatch(self):
        state = self.backend.state()
        for change in ({"mode": "pos_vel"}, {"enabled": False}, {"errors": ("fault",)},
                       {"positions": (9., *state.positions[1:])}):
            with self.subTest(change=change), patch.object(self.backend, "state", return_value=replace(state, **change)):
                with self.assertRaises(ValueError):
                    self.run_task()
                self.assertFalse(self.backend.moves)

    def test_simulation_never_initializes_ros_or_holds_hardware_mutex(self):
        with patch.object(runtime, "RosBackend", side_effect=AssertionError), patch.object(runtime, "operator_lock") as lock:
            self.run_task("status")
        lock.assert_not_called()

    def test_stop_while_awaiting_initial_feedback_closes_ros_session(self):
        with patch("bayhack.rs_ros.Driver") as driver:
            connection = driver.return_value.__enter__.return_value
            connection.await_feedback.side_effect = lambda: connection.on_spin()
            self.stop.set()
            with self.assertRaises(runtime.MotionStopped):
                runtime.RosBackend(self.stop).__enter__()
            connection.__exit__.assert_called_once()
            driver.assert_called_once_with(wait_for_feedback=False)

    def test_status_is_readable_while_disabled_or_with_placeholder_codes(self):
        raw = replace(self.backend.state(), codes=(0,)*7, enabled=False, active=False)
        self.backend.state = Mock(return_value=raw)
        with patch.object(runtime, "operator_lock") as lock, patch("builtins.input", side_effect=AssertionError):
            runtime.run_feature("status", self.settings, simulate=False, backend_factory=lambda *_: self.backend,
                                stop=self.stop, log=lambda _: None)
        self.assertFalse(self.backend.moves)
        lock.assert_not_called()

    def test_motion_prepares_compatibility_before_validation_and_goal_dispatch(self):
        raw = replace(self.backend.state(), codes=(0,)*7)
        ready = raw
        def state():
            return replace(ready, positions=self.backend.positions)
        def prepare(channel, *, log):
            nonlocal ready
            ready = replace(raw, codes=rs.ENABLED_CODES)
        self.backend.state = state
        self.backend.prepare_motion = Mock(side_effect=prepare)
        self.run_task()
        self.backend.prepare_motion.assert_called_once()
        self.assertEqual(len(self.backend.moves), 4)


class PublishedLimitTests(unittest.TestCase):
    def test_custom_step_limit_removed_but_official_envelope_remains(self):
        check_duration((0.,)*6, (.8, 0., 0., 0., 0., 0.), 4.)
        for distance, seconds, message in ((.8, 1., "速度"), (.3, 1., "加速度")):
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                check_duration((0.,)*6, (distance, 0., 0., 0., 0., 0.), seconds)
        for seconds in (0, -1, True, float("nan"), float("inf")):
            with self.subTest(seconds=seconds), self.assertRaises(ValueError):
                check_duration((0.,)*6, (0.,)*6, seconds)

    def test_raw_can_diagnostics_are_off_by_default(self):
        d = Driver.__new__(Driver)
        d.raw_health, d.health = False, None
        state = Backend(threading.Event(), lambda _: None).state()
        d.state = Mock(return_value=state)
        with patch("bayhack.motor_health.HealthGuard", side_effect=AssertionError):
            d.start_health("can2")
            d.check_health()
            d.check_hold()
        self.assertIsNone(d.health)
