"""Synthetic single-motor feedback, with no CAN or ROS dependency."""
from dataclasses import dataclass, replace
import unittest

from bayhack.health_stats import MotorStats


@dataclass(frozen=True)
class Frame:
    at: float
    position: float = 0.
    velocity: float = 0.
    torque: float = 0.
    temperature: float = 28.
    motor_id: int = 1
    mode: int = 2
    faults: tuple = ()


def oscillation(stats, start, travel=0.):
    motor_id = 7 if stats.name == "gripper" else 1
    for i in range(11):
        stats.update(Frame(start + i/10, travel if i % 2 else 0., -.06 if i % 2 else .06,
                           motor_id=motor_id))


class MotorStatsTests(unittest.TestCase):
    def test_empty_and_single_reading_have_no_invented_trends(self):
        stats = MotorStats("joint1")
        self.assertIsNone(stats.latest)
        expected = dict(name="joint1", count=0, last_c=None, min_c=None, max_c=None,
                        rise_c=None, slope_c_min=None, peak_nm=None, peak_rad_s=None,
                        span_rad=None, still_windows=0, vibration_windows=0)
        self.assertEqual(stats.summary(), expected)
        sample = Frame(0., -.1, -.4, -2.7, 28.5)
        stats.update(sample)
        self.assertIs(stats.latest, sample)
        expected.update(count=1, last_c=28.5, min_c=28.5, max_c=28.5, peak_nm=2.7, peak_rad_s=.4)
        self.assertEqual(stats.summary(), expected)
        self.assertEqual(stats.consecutive_vibration, 0)

    def test_full_run_extrema_and_signed_temperature_slope_from_five_seconds(self):
        stats = MotorStats("joint1")
        stats.update(Frame(103.2, -.125, -.2, .5, 28.))
        stats.update(Frame(104., .125, .1, -3., 31.))
        stats.update(Frame(108.199, 0., .05, 2., 25.))
        self.assertIsNone(stats.summary()["slope_c_min"])
        stats.update(Frame(108.2, 0., 0., 1., 27.5))
        self.assertEqual(stats.summary(), dict(
            name="joint1", count=4, last_c=27.5, min_c=25., max_c=31., rise_c=-.5,
            slope_c_min=-6., peak_nm=3., peak_rad_s=.2, span_rad=.25,
            still_windows=0, vibration_windows=0))
        stats.update(Frame(113.2, temperature=29.))
        self.assertAlmostEqual(stats.summary()["slope_c_min"], 6.)

    def test_windows_include_exact_one_second_and_do_not_share_samples(self):
        stats = MotorStats("joint1")
        oscillation(stats, 0.)
        self.assertEqual(stats.consecutive_vibration, 1)
        for i in range(11, 21):
            stats.update(Frame(i/10, velocity=.1 if i % 2 else -.1))
        self.assertEqual(stats.summary()["still_windows"], 1)
        stats.update(Frame(2.1, velocity=.1))
        self.assertEqual(stats.consecutive_vibration, 2)
        for i in range(22, 33):
            stats.update(Frame(i/10))
        self.assertEqual(stats.consecutive_vibration, 0)
        self.assertEqual(stats.summary()["still_windows"], 3)
        self.assertEqual(stats.summary()["vibration_windows"], 2)

    def test_gap_resets_pending_window_and_streak_but_preserves_totals(self):
        stats = MotorStats("joint1")
        oscillation(stats, 0.)
        stats.update(Frame(1.1))
        self.assertEqual(stats.consecutive_vibration, 1)
        stats.update(Frame(1.200001))
        self.assertEqual(stats.consecutive_vibration, 0)
        for i in range(1, 10):
            stats.update(Frame(1.200001 + i/10))
        self.assertEqual(stats.summary()["still_windows"], 1)
        stats.update(Frame(2.200001))
        self.assertEqual(stats.summary()["still_windows"], 2)
        self.assertEqual(stats.summary()["vibration_windows"], 1)
        self.assertEqual(stats.summary()["count"], 23)

    def test_only_small_position_spans_are_compared_for_vibration(self):
        for name, limit in (("joint1", .008), ("gripper", .01)):
            with self.subTest(name=name):
                stats = MotorStats(name)
                oscillation(stats, 0., limit)
                self.assertEqual(stats.consecutive_vibration, 1)
                oscillation(stats, 1.1, limit + .000001)
                self.assertEqual(stats.consecutive_vibration, 0)
                self.assertEqual(stats.summary()["still_windows"], 1)
                self.assertEqual(stats.summary()["vibration_windows"], 1)

    def test_speed_dead_band_fraction_and_sign_reversal_boundaries(self):
        # Seven fast samples give six reversals, exactly 20% of 35 samples.
        alternating = [.06, -.06, .06, -.06, .06, -.06, .06]
        for fast, count, expected in ((alternating, 35, 1), (alternating, 36, 0),
                                      (alternating[:-1], 30, 0), ([.3]*7, 35, 0),
                                      ([.05, -.05]*10, 35, 0)):
            with self.subTest(fast=fast, count=count):
                stats = MotorStats("joint1")
                speeds = [0.] * count
                for i, v in enumerate(fast):
                    speeds[i * (count // len(fast))] = v
                for i, v in enumerate(speeds):
                    stats.update(Frame(i/(count-1), velocity=v))
                self.assertEqual(stats.summary()["still_windows"], 1)
                self.assertEqual(stats.summary()["vibration_windows"], expected)

    def test_bad_feedback_is_rejected_before_updating_totals(self):
        stats = MotorStats("joint1")
        sample = Frame(2.)
        stats.update(sample)
        first = stats.summary()
        for bad in (replace(sample, at=1.), replace(sample, motor_id=2),
                    replace(sample, position=float("nan")), replace(sample, torque=float("inf"))):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    stats.update(bad)
                self.assertIs(stats.latest, sample)
                self.assertEqual(stats.summary(), first)
