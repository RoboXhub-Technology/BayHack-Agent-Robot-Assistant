"""Verify the full-rate evidence independently of the decimated chart."""
import json
import struct
import unittest

from bayhack.health_stats import MotorStats
from bayhack.motor_health import Recorder
from bayhack.rs import MOTORS
from bayhack.rs_can_feedback import Feedback, decode


def frame(at, motor=1, q=0., v=0., torque=0., c=29.):
    return Feedback(motor, at, q, v, torque, c, 2, ())


class WindowEvidenceTests(unittest.TestCase):
    def test_exact_thresholds_and_relative_timestamps_survive_json(self):
        recorder = Recorder("demo", 123., synthetic=True)
        for i in range(35):
            # Seven high readings alternate. Values at either speed boundary
            # neither count as fast nor break the sequence of high readings.
            v = (.06 if i % 5 == 0 else .05) * (-1 if i % 2 else 1)
            t = 123.04 + i/34
            recorder.feed(frame(t, q=.008 if i == 34 else 0., v=v,
                                torque=-.45 if i == 2 else .2, c=30. if i == 8 else 29.), t)
        report = json.loads(json.dumps(recorder.report(t), allow_nan=False))
        self.assertIsNone(report["fault"])
        self.assertFalse(report["motion_authorized"])
        self.assertEqual(list(report["windows"]), list(MOTORS))
        self.assertEqual(report["windows"]["joint2"], [])
        self.assertEqual(report["window_criteria"], {
            "min_duration_s": 1., "max_gap_s": .1, "speed_abs_gt_rad_s": .05,
            "fast_fraction_min": .2, "reversals_min": 6, "consecutive_min": 2,
            "span_limit_rad": dict(zip(MOTORS, [.008]*6+[.01])), "max_per_motor": 8,
        })
        joint1, = report["windows"]["joint1"]
        self.assertEqual(joint1.pop("stillness")["status"], "insufficient")
        self.assertEqual(joint1, {
            "start_s": .04, "end_s": 1.04, "duration_s": 1.,
            "samples": 35, "fast_positive": 4, "fast_negative": 3, "fast_fraction": .2,
            "reversals": 6, "span_rad": .008, "min_c": 29., "max_c": 30.,
            "peak_rad_s": .06, "peak_nm": .45, "still": True, "suspect": True,
            "consecutive_vibration": 1,
        })

    def test_400_hz_reversals_trigger_even_if_chart_misses_them(self):
        recorder = Recorder("demo", 0., synthetic=True)
        for i in range(802):
            now = i/400
            raw_v = 32767 + (50 if i % 2 == 0 else -50)
            data = struct.pack(">4H", 32767, raw_v, 32767, 290)
            recorder.feed(decode(0x828001FD, data, now), now)
            if i % 20 == 0:
                for motor in range(2, 8):
                    recorder.feed(frame(now, motor=motor), now)
            recorder.tick(now)
            if i < 801:
                self.assertIsNone(recorder.fault)
        report = recorder.report(now)
        self.assertEqual(report["fault"]["at_s"], 2.0025)
        self.assertIn("joint1", report["fault"]["reason"])
        self.assertIn("换向 400 次", report["fault"]["reason"])
        trace = report["reversal_trace"]
        self.assertEqual(trace["name"], "joint1")
        self.assertEqual(len(trace["samples"]), 802)
        self.assertLess(trace["samples"][1][2], 0.)
        self.assertEqual(trace["samples"][-1][0], 2.0025)
        recorder.feed(frame(2.005), 2.005)
        self.assertEqual(recorder.report(2.005)["reversal_trace"], trace)
        self.assertFalse(recorder.ready())
        self.assertTrue(all(p["v"][0] > 0 for p in report["series"][:-1]))
        first, second = report["windows"]["joint1"]
        self.assertEqual((first["end_s"], second["start_s"]), (1., 1.0025))
        self.assertEqual((first["fast_positive"], second["fast_positive"]), (201, 200))
        self.assertEqual((first["consecutive_vibration"], second["consecutive_vibration"]), (1, 2))
        for row in (first, second):
            self.assertEqual(row["samples"], 401)
            self.assertEqual(row["reversals"], 400)
            self.assertEqual(row["span_rad"], 0.)
            self.assertTrue(row["suspect"])

    def test_axis_limits_gap_and_unfinished_windows(self):
        for name, motor in (("joint4", 4), ("gripper", 7)):
            with self.subTest(name=name):
                stats = MotorStats(name)
                for i in range(11):
                    stats.update(frame(i/10, motor, .009 if i else 0., .06 if i % 2 else -.06))
                stats.update(frame(1.1, motor, q=.5, v=.6, torque=7., c=45.))
                for i in range(11):
                    # A gap of 100 ms + 1 ns must discard the unfinished window.
                    stats.update(frame(1.200000001+i/10, motor, v=.06 if i % 2 else -.06))
                stats.update(frame(2.3, motor, c=46.))
                first, second = stats.windows(0.)
                self.assertEqual(first["still"], name == "gripper")
                self.assertEqual(first["suspect"], name == "gripper")
                self.assertEqual(second["start_s"], 1.200000001)
                self.assertEqual(second["samples"], 11)
                self.assertEqual(second["consecutive_vibration"], 1)
                self.assertEqual((second["max_c"], second["peak_nm"]), (29., 0.))
                self.assertEqual(stats.summary()["max_c"], 46.)

    def test_history_is_bounded_and_reports_are_independent(self):
        recorder = Recorder("demo", 0., synthetic=True)
        for i in range(110):
            recorder.feed(frame(i/10, v=.06), i/10)
        report = recorder.report(10.9)
        history = report["windows"]["joint1"]
        self.assertEqual(len(history), 8)
        self.assertEqual((history[0]["start_s"], history[-1]["end_s"]), (2.2, 10.9))
        self.assertTrue(all(row["reversals"] == 0 and not row["suspect"] for row in history))
        self.assertEqual(report["motors"][0]["still_windows"], 10)
        history[0]["samples"] = -1
        self.assertEqual(recorder.report(10.9)["windows"]["joint1"][0]["samples"], 11)


class NanosecondBoundaryTests(unittest.TestCase):
    def test_frame_age_snapshot_and_tick_agree_at_exact_100_ms_and_one_ns_over(self):
        for start, end in ((.3, .4), (.7, .8), (12345.6, 12345.7)):
            with self.subTest(start=start):
                recorder = Recorder("demo", start, synthetic=True)
                sample = frame(start)
                recorder.feed(sample, end)
                recorder.tick(end)
                self.assertIsNone(recorder.fault)
                self.assertIs(recorder.latest(end)[0], sample)
                late = end + 1e-9
                self.assertIsNone(recorder.latest(late)[0])
                recorder.tick(late)
                self.assertIn("100 ms", recorder.fault["reason"])
                stale = Recorder("demo", start, synthetic=True)
                stale.feed(sample, late)
                self.assertIn("过期", stale.fault["reason"])
                self.assertEqual(stale.axes[0].count, 0)

    def test_inter_frame_gap_rejects_one_ns_over(self):
        recorder = Recorder("demo", .3, synthetic=True)
        recorder.feed(frame(.3), .3)
        recorder.feed(frame(.4), .4)
        self.assertIsNone(recorder.fault)
        recorder.feed(frame(.500000001), .500000001)
        self.assertIn("反馈中断", recorder.fault["reason"])
