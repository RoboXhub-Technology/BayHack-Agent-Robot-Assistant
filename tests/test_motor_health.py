"""No hardware, ROS graph, home directory writes or background control calls."""
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from bayhack import motor_health as health, rs_health, rs_guard
from bayhack.rs_can_feedback import Feedback, decode
from bayhack.rs_ros import Driver


def frame(motor=3, t=0., **kw):
    return replace(Feedback(motor, t, 0., 0., 0., 31.5, 2, ()), **kw)


class RecorderTests(unittest.TestCase):
    def test_requires_full_time_on_each_motor_and_first_timeout_cannot_recover(self):
        r = health.Recorder("can2", 0.)
        for step in range(241):
            now = step/100.
            for i in range(1, 8):
                if i < 7 or step >= 20:
                    r.feed(frame(i, now), now)
            r.tick(now)
            self.assertEqual(r.ready(), step == 240)
        r.tick(2.51)
        self.assertIn("joint1", r.fault["reason"])
        for i in range(1, 8):
            r.feed(frame(i, 2.52), 2.52)
        self.assertFalse(r.ready())
        self.assertIn("100 ms", r.fault["reason"])

    def test_bad_feedback_is_never_treated_as_zero(self):
        for changes in (dict(temperature=float("nan")), dict(temperature=0), dict(temperature=60),
                        dict(temperature=130), dict(mode=0), dict(mode=1), dict(velocity=float("inf")),
                        dict(position=float("nan")), dict(torque=float("inf")), dict(at=-1.),
                        dict(at=1.), dict(motor_id=8), dict(faults=("stall",))):
            with self.subTest(changes=changes):
                r = health.Recorder("can2", 0.)
                r.feed(frame(**changes), 0.)
                self.assertIsNotNone(r.fault)
                self.assertFalse(r.ready())
                json.dumps(r.report(0.), allow_nan=False)

    def test_identity_deadlines_duplicates_and_clock_reversal(self):
        for t in (0., .01, .111):
            with self.subTest(t=t):
                r = health.Recorder("can2", 0.)
                r.feed(frame(t=.01), .01)
                r.feed(frame(t=t), max(t, .01))
                self.assertIn("joint3", r.fault["reason"])
        r = health.Recorder("can2", 0.)
        r.tick(1.001)
        self.assertIn("缺少", r.fault["reason"])

    def test_single_fault_bit_between_two_report_points_survives_recovery(self):
        r = health.Recorder("can2", 0.)
        for t, bit in ((0., 0), (.002, 2), (.004, 0)):
            r.feed(decode(0x828003FD | bit << 16, bytes.fromhex("7ffe80007fff0122"), t), t)
            r.tick(t)
        report = r.report(.005)
        self.assertEqual(report["fault"]["at_s"], .002)
        self.assertIn("overcurrent", report["fault"]["reason"])
        self.assertEqual(report["motors"][2]["count"], 3)
        self.assertEqual(report["series"][1]["c"][2], 29.)
        self.assertFalse(report["motion_authorized"])
        self.assertIsNone(report["series"][1]["c"][3])

    def test_first_fault_and_post_event_data_in_synthetic_report(self):
        for scenario, expected in (("normal", None), ("heat", "60.0"), ("drop", "未更新"),
                                   ("vibration", "换向"), ("fault", "overcurrent")):
            with self.subTest(scenario=scenario):
                report = rs_health.demo(scenario)
                self.assertTrue(report["synthetic"])
                self.assertFalse(report["motion_authorized"])
                self.assertEqual(len(report["motors"]), 7)
                if expected is None:
                    self.assertIsNone(report["fault"])
                    continue
                fault = report["fault"]
                self.assertIn(expected, fault["reason"])
                self.assertIn("joint3", fault["reason"])
                self.assertAlmostEqual(report["series"][-1]["t"]-fault["at_s"], 2., delta=.011)
                self.assertTrue(any(p["t"] < fault["at_s"] for p in report["series"]))
                if scenario == "drop":
                    self.assertIsNone(report["series"][-1]["c"][2])

    def test_bounded_history_does_not_discard_counters(self):
        r = health.Recorder("can2", 0.)
        for step in range(8000):
            t = step*.05
            for i in range(1, 8):
                r.feed(frame(i, t), t)
            r.tick(t)
        data = r.report(t)
        self.assertLessEqual(len(data["series"]), 3100)
        self.assertGreater(data["series"][0]["t"], 0.)
        self.assertEqual(data["motors"][0]["count"], 8000)
        self.assertIsNone(data["fault"])


class HealthCliTests(unittest.TestCase):
    def test_offline_demo_has_no_can_or_ros_requirements_or_lock_writes(self):
        with TemporaryDirectory() as root, patch.object(health, "PassiveCAN") as can, \
                patch.object(rs_guard, "latch", create=True) as lock, redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            target = Path(root)/"demo"
            args = ["demo", "--out", str(target)]
            self.assertEqual(rs_health.main(args), 0)
            report = (target/"health.json").read_bytes()
            self.assertTrue(json.loads(report)["synthetic"])
            self.assertIn("joint3", (target/"index.html").read_text(encoding="utf-8"))
            self.assertEqual(rs_health.main(args), 1)
            self.assertEqual((target/"health.json").read_bytes(), report)
            can.assert_not_called()
            lock.assert_not_called()

    def test_invalid_args_before_opening_socket(self):
        with patch.object(health, "PassiveCAN") as can, redirect_stderr(StringIO()):
            for cmd in (["demo", "--channel", "can2"], ["watch", "--channel", "can2", "--execute"],
                        ["watch", "--channel", "can2", "--seconds", "0"]):
                with self.assertRaises(SystemExit):
                    rs_health.main(cmd)
            self.assertEqual(rs_health.main(["watch", "--channel", "vcan0"]), 1)
            can.assert_not_called()

    def test_ros_state_checks_guard_and_teardown_propagates_late_fault(self):
        driver = Driver.__new__(Driver)
        driver.health = Mock()
        driver.health.check.side_effect = ValueError("joint3")
        driver.health.close.side_effect = ValueError("终检")
        driver.node, driver.ros = Mock(), Mock()
        with self.assertRaisesRegex(ValueError, "joint3"):
            driver.state()
        with self.assertRaisesRegex(ValueError, "终检"):
            driver.__exit__(None)
        driver.node.destroy_node.assert_called_once()
        driver.ros.try_shutdown.assert_called_once()
        from bayhack.rs import State, ENABLED_CODES
        driver.state = Mock(return_value=State((0.,)*7, (0.,)*7, ENABLED_CODES, True, True, "mit", "IDLE", ()))
        driver.check_health()
        driver.state.assert_called_once()
