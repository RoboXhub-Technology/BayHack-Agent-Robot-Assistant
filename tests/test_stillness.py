"""Offline sensor fusion and hold interlock regression tests."""
import json
import math
from random import Random
import unittest
from unittest.mock import patch

from bayhack.motor_health import HealthGuard, Recorder
from bayhack.rs import MOTORS
from bayhack.rs_can_feedback import Feedback, POSITION_STEP_RAD
from bayhack.rs_health import demo
from bayhack.stillness import MAX_SAMPLES, analyze_window


def signal(q=lambda t: 0., v=lambda t: 0., tau=lambda t: 0.):
    return [(t, q(t), v(t), tau(t)) for t in (i/400 for i in range(401))]


def feed(recorder, rows, axis=1):
    for t, q, v, tau in rows:
        recorder.feed(Feedback(axis, t, q, v, tau, 30., 2, ()), t)


class StillnessTests(unittest.TestCase):
    def test_constant_load_is_not_load_change(self):
        for name in MOTORS:
            r = analyze_window(signal(tau=lambda _: 5.5), name)
            self.assertEqual(r["status"], "stable")
            self.assertEqual(r["torque_span_nm"], 0.)
            self.assertAlmostEqual(r["torque_shift_nm"], 0.)

    def test_time_weighting_handles_bursts_and_partial_intervals(self):
        # Linear functions integrate exactly even with irregular packet delivery.
        stamps = [i/100 for i in range(101) if i % 2 == 0 or i == 99]
        stamps.extend(.91+i*1e-5 for i in range(100))
        rows = [(t, 0., .1*t, 1.-t) for t in sorted(stamps)]
        result = analyze_window(rows, "joint1")
        self.assertAlmostEqual(result["filtered_peak_rad_s"], .095)
        self.assertAlmostEqual(result["torque_shift_nm"], .9)
        self.assertEqual(result["status"], "torque_change")

    def test_derivative_uses_elapsed_time_not_packet_count(self):
        # A constant angular rate has an exact first-order step response.
        times = sorted([i/100 for i in range(36)] + [.123 + i*1e-5 for i in range(120)])
        rows = [(t, 1.-.09*t, 0., 0.) for t in times]
        result = analyze_window(rows, "joint2")
        self.assertAlmostEqual(result["encoder_peak_rad_s"], .09*(1-math.exp(-.35/.03)))
        self.assertEqual(result["filtered_peak_rad_s"], 0.)
        self.assertEqual(result["status"], "moving")
        self.assertIn("位置差分", result["reason"])
        self.assertIsNone(analyze_window(rows[::12], "joint2")["encoder_peak_rad_s"])

    def test_adjacent_bins_alone_do_not_demonstrate_oscillation(self):
        positions, velocities = Random(42), Random(0)
        rows = signal(q=lambda _: POSITION_STEP_RAD*positions.randrange(2),
                      v=lambda _: velocities.gauss(0., .068))
        result = analyze_window(rows, "joint3")
        self.assertGreater(result["position_changes"], len(rows)/4)
        self.assertGreater(result["speed_reversals"], 50)
        self.assertEqual(result["position_steps"], 1)
        self.assertFalse(result["adjacent_runs_abnormal"])
        self.assertEqual(result["status"], "micro_motion")
        # Keep identical velocity, load and encoder span. Only the order changes.
        for half_period in (1, 2, 3):
            repeating = [(t, (i//half_period % 2)*POSITION_STEP_RAD, v, tau)
                         for i, (t, _, v, tau) in enumerate(rows)]
            periodic = analyze_window(repeating, "joint3")
            self.assertTrue(periodic["adjacent_runs_abnormal"])
            self.assertEqual(periodic["status"], "oscillation")
        shocked = [(t, q, v, float(t == .5)) for t, q, v, _ in rows]
        self.assertEqual(analyze_window(shocked, "joint3")["status"], "torque_change")

    def test_short_torque_excursion_does_not_imply_sustained_load_change(self):
        rows = signal(tau=lambda t: .1*((t == .5)-(t == .505)))
        result = analyze_window(rows, "joint1")
        self.assertEqual(result["status"], "torque_change")
        self.assertTrue(result["torque_raw_excursion"])
        self.assertFalse(result["torque_filtered_change"])
        self.assertEqual(result["reason"], "原始转矩极差偏大")

    def test_slow_travel_and_sustained_speed_cannot_look_still(self):
        for samples in (signal(q=lambda t: t*.002), signal(v=lambda t: -.06),
                        signal(q=lambda t: .005*math.sin(math.tau*2*t))):
            self.assertEqual(analyze_window(samples, "joint2")["status"], "moving")

    def test_instantaneous_speed_outlier_does_not_imply_sustained_travel(self):
        r = analyze_window(signal(v=lambda t: .1 if t == .25 else 0.), "joint6")
        self.assertEqual(r["status"], "stable")
        self.assertAlmostEqual(r["filtered_peak_rad_s"], .0025)
        scattered = signal()[:141]
        for i in range(7):
            index = 10+20*i
            scattered[index] = (index/400, 0., .1*(-1)**i, 0.)
        result = analyze_window(scattered, "joint2")
        self.assertEqual(result["speed_reversals"], 6)
        self.assertEqual(result["status"], "stable")

    def test_synthetic_hold_and_oscillation_with_torque_are_distinct(self):
        normal = demo("normal")
        for windows in normal["windows"].values():
            self.assertTrue(all(w["stillness"]["status"] == "stable" for w in windows))
        vibrating = demo("vibration")["windows"]["joint3"][-1]
        self.assertTrue(vibrating["suspect"])
        self.assertEqual(vibrating["stillness"]["status"], "oscillation")
        self.assertTrue(vibrating["stillness"]["torque_change"])

    def test_broadband_scatter_is_distinct_from_periodic_motion_and_stable_hold(self):
        rng = Random(23)
        samples = signal(q=lambda t: POSITION_STEP_RAD if t in (.05, .6) else 0.,
                         v=lambda t: rng.gauss(0., .068), tau=lambda t: rng.gauss(0., .025))
        result = analyze_window(samples, "joint1")
        self.assertEqual(result["status"], "micro_motion")
        self.assertEqual(result["position_steps"], 1)
        self.assertEqual(result["position_changes"], 4)
        self.assertLess(result["filtered_peak_rad_s"], .05)
        # Repeated sign changes with zero net displacement must not average away.
        for samples in (signal(v=lambda t: .1*math.sin(math.tau*20*t)),
                        signal(v=lambda t: .1*(-1)**round(t*400)),
                        signal(q=lambda t: .001*math.sin(math.tau*10*t),
                               v=lambda t: .1*math.cos(math.tau*10*t))):
            r = analyze_window(samples, "joint1")
            self.assertLess(r["filtered_peak_rad_s"], 1e-9)
            self.assertEqual(r["status"], "oscillation")

    def test_torque_step_impulse_drift_and_alternation_are_detected(self):
        for tau in (lambda t: 1.+(t >= .5), lambda t: 1.+(t == .5),
                    lambda t: 2.+.1*t, lambda t: (-1)**round(400*t)):
            result = analyze_window(signal(tau=tau), "joint3")
            self.assertEqual(result["status"], "torque_change")

    def test_alternating_torque_cannot_raise_its_own_noise_floor(self):
        samples = signal(tau=lambda t: 4.+.1*(-1)**round(400*t))
        result = analyze_window(samples, "joint1")
        self.assertAlmostEqual(result["torque_shift_nm"], 0.)
        self.assertTrue(result["torque_runs_abnormal"])
        self.assertEqual(result["status"], "torque_change")
        quantized = signal(tau=lambda t: 4.+.001*(-1)**round(400*t))
        self.assertEqual(analyze_window(quantized, "joint1")["status"], "stable")

    def test_no_interpolation_through_missing_data(self):
        rows = signal()
        for bad in (rows[:140], rows[::40], [rows[0]] + rows, rows[::-1], [],
                    rows[:4]+rows[15:], [(t, q, v, math.nan) for t, q, v, _ in rows],
                    rows*(1+MAX_SAMPLES//len(rows))):
            self.assertEqual(analyze_window(bad, "joint2")["status"], "insufficient")
        self.assertEqual(analyze_window(rows[:141], "joint1")["status"], "stable")

    def test_full_rate_multi_axis_report_and_original_trip_are_both_preserved(self):
        r = Recorder("demo", 0., synthetic=True)
        for motor in range(1, 8):
            for i in range(1203):
                t = i/400
                v = .1*(-1)**i if motor == 1 else 0.
                r.feed(Feedback(motor, t, 0., v, .1, 30., 2, ()), t)
        data = json.loads(json.dumps(r.report(3.01), allow_nan=False))
        self.assertIn("换向", data["fault"]["reason"])
        self.assertFalse(data["motion_authorized"])
        self.assertEqual(len(data["reversal_trace"]["samples"]), 802)
        for name in MOTORS:
            self.assertEqual(len(data["motor_traces"][name]["samples"]), 1203)
            row = data["windows"][name][1]
            self.assertEqual(row["stillness"]["status"], "oscillation" if name == "joint1" else "stable")

    def test_raw_sign_count_is_advisory_by_default_and_strict_is_opt_in(self):
        rng = Random(23)
        rows = [(i/400, 0., rng.gauss(0., .068), 0.) for i in range(802)]
        normal = Recorder("demo", 0., synthetic=True)
        feed(normal, rows)
        review = normal.report(2.003)
        self.assertIsNone(review["fault"])
        self.assertFalse(review["strict_reversals"])
        self.assertEqual(review["reversal_warnings"], ["joint1"])
        self.assertIsNone(review["reversal_trace"])
        self.assertFalse(review["motion_authorized"])
        r = Recorder("demo", 0., synthetic=True, strict_reversals=True)
        feed(r, rows)
        report = r.report(2.003)
        self.assertIn("换向", report["fault"]["reason"])
        self.assertEqual([w["stillness"]["status"] for w in report["windows"]["joint1"]],
                         ["micro_motion", "micro_motion"])

    def test_both_windows_and_boundary_are_checked_for_motion_and_load(self):
        rng = Random(23)
        samples = [(i/400, 0., rng.gauss(0., .068), 0.) for i in range(802)]
        for label, fn in [
                ("前窗", lambda t: float(t == .25)), ("末窗", lambda t: float(t == 1.25)),
                ("两窗合并", lambda t: float(t > 1.))]:
            r = Recorder("can2", 0.)
            feed(r, [(t, q, v, fn(t)) for t, q, v, _ in samples])
            self.assertIn(label+"联合检查未通过", r.fault["reason"])
            self.assertIn("转矩", r.fault["reason"])
        r = Recorder("can2", 0.)
        feed(r, [(t, .003 if t > 1 else 0., v, tau) for t, q, v, tau in samples])
        self.assertIn("两窗合并", r.fault["reason"])
        self.assertIn("位置", r.fault["reason"])

    def test_regular_speed_or_missing_analysis_data_are_never_just_warnings(self):
        for period in (1, 2, 4):
            r = Recorder("can2", 0.)
            feed(r, [(i/400, 0., .08*(-1)**(i//period), 0.) for i in range(802)])
            self.assertIn("换向", r.fault["reason"])
            self.assertFalse(r.reversal_warnings)
        r = Recorder("can2", 0.)
        feed(r, [(i/20, 0., .08*(-1)**i, 0.) for i in range(42)])
        self.assertIn("间隔", r.fault["reason"])

    def test_later_fault_still_trips_after_advisory(self):
        rng = Random(23)
        r = Recorder("can2", 0.)
        feed(r, [(i/400, 0., rng.gauss(0., .068), 0.) for i in range(802)])
        self.assertIsNone(r.fault)
        r.feed(Feedback(1, 2.005, 0., 0., 0., 60., 2, ()), 2.005)
        self.assertIn("温度", r.fault["reason"])
        self.assertIsNone(r.report(2.005)["reversal_trace"])

    def test_live_policy_default_strict_and_invalid_values(self):
        for value in (None, "0", "1", "maybe"):
            env = {} if value is None else {"BAYHACK_RS_STRICT_REVERSALS": value}
            with patch.dict("os.environ", env, clear=True):
                g = HealthGuard("can2")
                with patch.object(g._worker, "start") as start:
                    if value == "maybe":
                        with self.assertRaisesRegex(ValueError, "STRICT_REVERSALS"):
                            g.start()
                        start.assert_not_called()
                    else:
                        g.start()
                        self.assertEqual(g.recorder.strict_reversals, value == "1")


class HoldGuardTests(unittest.TestCase):
    def setUp(self):
        self.guard = HealthGuard("can2")
        self.recorder = self.guard.recorder = Recorder("can2", 0.)
        for motor in range(1, 8):
            for i in range(251):
                feed(self.recorder, [(i/100, 0., 0., 0.)], motor)
        for mock in (patch.object(self.guard._worker, "is_alive", return_value=True),
                     patch("bayhack.motor_health.time.monotonic", return_value=2.5)):
            mock.start()
            self.addCleanup(mock.stop)

    def test_all_seven_required(self):
        self.assertEqual(list(self.guard.check_hold()), list(MOTORS))
        self.recorder.traces[-1].clear()
        with self.assertRaisesRegex(ValueError, "gripper"):
            self.guard.check_hold()
        self.assertFalse(self.recorder.ready())

    def test_reversal_warning_never_substitutes_for_fresh_hold_before_dispatch(self):
        self.recorder.reversal_warnings.add("joint3")
        self.guard._through = 2.5
        self.recorder.traces[2].clear()
        with self.assertRaisesRegex(ValueError, "joint3"):
            self.guard.before_send()

    def test_scattered_early_speed_then_real_quiet_window_can_complete_warmup(self):
        rng = Random(23)
        recorder = self.guard.recorder = Recorder("can2", 0.)
        for i in range(1001):
            now = i/400
            for axis in range(1, 8):
                velocity = rng.gauss(0., .068) if axis == 3 and i < 802 else 0.
                recorder.feed(Feedback(axis, now, 0., velocity, 0., 30., 2, ()), now)
            recorder.tick(now)
        self.assertEqual(recorder.reversal_warnings, {"joint3"})
        self.assertTrue(self.guard.ready())
        self.guard._through = now
        self.guard.before_send()
        self.assertEqual(recorder.last_hold["joint3"]["stillness"]["status"], "stable")

    def test_one_axis_torque_impulse_denies_hold_without_rewriting_history(self):
        feed(self.recorder, [(2.501, 0., 0., 1.)], 3)
        with self.assertRaisesRegex(ValueError, "joint3.*转矩"):
            self.guard.check_hold()
        self.assertFalse(self.recorder.ready())
        last = self.recorder.report(2.501)["last_hold"]["joint3"]
        self.assertEqual(last["end_s"], 2.501)
        self.assertEqual(last["stillness"]["status"], "torque_change")

    def test_new_frames_during_analysis_cannot_hide_a_position_jump(self):
        def append_and_analyze(rows, name):
            if name == "gripper":
                feed(self.recorder, [(2.501, .01, 0., 0.), (2.502, 0., 0., 0.)])
            return analyze_window(rows, name)
        with patch("bayhack.motor_health.analyze_window", side_effect=append_and_analyze), \
                self.assertRaisesRegex(ValueError, "joint1.*位置"):
            self.guard.check_hold()
        self.assertEqual(self.recorder.last_hold["joint1"]["end_s"], 2.502)

    def test_hold_age_100_ms_is_inclusive(self):
        with patch("bayhack.motor_health.time.monotonic", return_value=2.6):
            self.guard.check_hold()
        with patch("bayhack.motor_health.time.monotonic", return_value=2.600000001), \
                self.assertRaisesRegex(ValueError, "100 ms"):
            self.guard.check_hold()

    def test_close_latches_even_if_report_analysis_fails(self):
        self.recorder.trip(2.5, "joint3 过流")
        with patch("bayhack.rs_guard.latch") as latch, patch.object(self.guard._worker, "join"), \
                patch.object(self.recorder, "report", side_effect=ValueError("分析异常")), \
                self.assertRaisesRegex(ValueError, "joint3 过流.*分析异常"):
            self.guard.close()
        latch.assert_called_once()
        self.assertIn("joint3 过流", latch.call_args.args[0])

    def test_prior_fault_stays_authoritative(self):
        self.recorder.trip(2.5, "joint5 过流")
        with self.assertRaisesRegex(ValueError, "joint5 过流"):
            self.guard.check_hold()

    def test_single_ambiguous_window_denies_attempt_without_inventing_a_drive_fault(self):
        feed(self.recorder, [(2.5+i/100, 0., .06*(-1)**i, 0.) for i in range(1, 9)])
        with patch("bayhack.motor_health.time.monotonic", return_value=2.58):
            with self.assertRaisesRegex(ValueError, "joint1.*微振"):
                self.guard.check_hold()
            self.assertIsNone(self.recorder.fault)
            self.assertEqual(self.recorder.last_hold["joint1"]["stillness"]["status"], "micro_motion")
            with self.assertRaisesRegex(ValueError, "joint1.*微振"):
                self.guard.check()
            self.recorder.trip(2.58, "joint5 过流")
            with self.assertRaisesRegex(ValueError, "joint5 过流"):
                self.guard.check()
