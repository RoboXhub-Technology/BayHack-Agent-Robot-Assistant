"""Replay only synthetic report data, never a CAN socket or live guard."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from io import StringIO
import json
from pathlib import Path
from random import Random
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from bayhack import health_replay, motor_health, rs_health
from bayhack.health_stats import MotorStats, window_criteria
from bayhack.rs_can_feedback import Feedback


def example():
    # Legacy capture ends on the second window. The summary includes the third.
    # Subtracting the monotonic origin leaves sub-nanosecond endpoint errors.
    axis = MotorStats("joint1")
    rows = []
    start = 53123.
    for i in range(1203):
        t = start + i/400 + .0031
        v = .08 if i % 2 else -.08
        q = .000383 if i % 5 == 0 else 0.
        axis.update(Feedback(1, t, q, v, -.1, 29., 2, ()))
        if i < 802:
            rows.append([t-start, q, v, -.1, 29.])
    return {
        "format": "bayhack.motor-health.v1", "synthetic": True, "motion_authorized": False,
        "window_criteria": window_criteria(), "windows": {"joint1": axis.windows(start)},
        "fault": {"at_s": 2.006, "reason": "synthetic example"},
        "reversal_trace": {"name": "joint1", "columns": ["t_s", "q_rad", "v_rad_s", "tau_nm", "temp_c"],
                           "samples": rows},
    }


class HealthReplayTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "health.json"
        self.report = example()

    def save(self, data):
        self.path.write_text(json.dumps(data), encoding="utf-8")
        return self.path

    def test_legacy_replays_exact_boundaries_and_skips_post_trigger(self):
        data = self.report
        with patch.object(health_replay, "analyze_window", wraps=health_replay.analyze_window) as analyze:
            text = health_replay.review(self.save(data))
        self.assertEqual(analyze.call_count, 2)
        for i, call in enumerate(analyze.call_args_list):
            samples, name = call.args
            self.assertEqual(name, "joint1")
            rows = data["reversal_trace"]["samples"][401*i:401*(i+1)]
            self.assertEqual(samples, [tuple(row[:4]) for row in rows])
        self.assertIn("模拟数据", text)
        self.assertIn("原报告有告警", text)
        self.assertIn("首次阻断为 joint1", text)
        self.assertIn("位置差分滤波峰速", text)
        self.assertIn("1 个窗口未判定", text)
        self.assertIn("joint2", text)
        self.assertIn("不发送运动指令", text)

    def test_trigger_follows_frozen_frame_not_axis_order_or_later_windows(self):
        data = rs_health.demo("vibration")
        data["windows"]["joint1"] = deepcopy(data["windows"]["joint3"])
        data["motor_traces"]["joint1"] = {**data["motor_traces"]["joint3"], "name": "joint1"}
        text = health_replay.review(self.save(data))
        self.assertEqual(text.count("首次阻断"), 1)
        self.assertIn("首次阻断为 joint3", text)
        self.assertIn(f"窗口结束于 {data['reversal_trace']['samples'][-1][0]:.6f}", text)
        data["reversal_trace"] = None
        self.assertNotIn("首次阻断", health_replay.review(self.save(data)))

    def test_new_multi_axis_trace_discards_partial_windows_per_axis(self):
        data = self.report
        trace = data.pop("reversal_trace")
        data["motor_traces"] = {"joint1": trace, "gripper": {**trace, "name": "gripper",
                                                             "samples": trace["samples"][2:]}}
        data["windows"]["gripper"] = data["windows"]["joint1"]
        with patch.object(health_replay, "analyze_window", wraps=health_replay.analyze_window) as analyze:
            text = health_replay.review(self.save(data))
        self.assertEqual([call.args[1] for call in analyze.call_args_list], ["joint1", "joint1", "gripper"])
        self.assertIn("3 个窗口未判定", text)

    def test_roundtrip_recomputes_all_motors_without_trusting_saved_labels(self):
        data = rs_health.demo("normal")
        for windows in data["windows"].values():
            for window in windows:
                window["stillness"] = {"status": "invalid", "reason": "forged"}
        text = health_replay.review(self.save(data))
        for name in rs_health.MOTORS:
            lines = [line for line in text.splitlines() if line.startswith(name+" ")]
            self.assertEqual(len(lines), len(data["windows"][name]))
            self.assertTrue(lines)
        self.assertNotIn("forged", text)
        self.assertNotIn("未判定", text)

    def test_followup_axis_uses_its_own_pair_without_replacing_initial_alarm(self):
        recorder = motor_health.Recorder("DEMO", 0., synthetic=True)
        rng = Random(23)
        for i in range(202):
            for axis in (5, 3):
                stamp = i/100 + (axis == 3)*.001
                # J5 has a pulse in its second window. J3 has a load step
                # only at the boundary, invisible to either window alone.
                tau = float(i == 140) if axis == 5 else float(i >= 101)
                recorder.feed(Feedback(axis, stamp, 0., rng.choice([.051, -.051]), tau, 26., 2, ()), stamp)
        data = recorder.report(2.02)
        self.assertIn("joint5", data["fault"]["reason"])
        self.assertIn("极差 1.000000，项目阈值", data["fault"]["reason"])
        # Older reports contain no numeric torque detail.
        data["fault"]["reason"] = "joint5 原始转矩极差偏大"
        for w in data["windows"]["joint3"]:
            w.update(suspect=False, stillness={"status": "stable"})
        text = health_replay.review(self.save(data))
        self.assertEqual(text.count("首次阻断"), 1)
        self.assertIn("首次阻断为 joint5", text)
        self.assertIn("逐轴复算 joint5，窗口结束于 2.010000 秒，末窗", text)
        self.assertIn("逐轴复算 joint3，窗口结束于 2.011000 秒，两窗合并", text)
        self.assertIn("100 ms 均值极差", text)
        self.assertNotIn("七路同时判稳", text)
        data["motor_traces"]["joint3"]["samples"].pop(0)
        self.assertNotIn("逐轴复算 joint3", health_replay.review(self.save(data)))

    def test_historical_holds_require_same_time_and_actual_seven_axis_coverage(self):
        traces = {name: {"samples": [[i/100, 0., 0., 0., 27.] for i in range(46)]}
                  for name in rs_health.MOTORS}
        overview = health_replay._hold_overview
        self.assertIn("七路同时判稳 11/11", overview(traces)[0])
        traces["joint2"]["samples"][20][3] = 1.
        text = "\n".join(overview(traces))
        self.assertIn("七路同时判稳 0/11", text)
        self.assertIn("joint1 11，joint2 0", text)
        del traces["joint3"]["samples"][10:20]
        self.assertIn("没有可复算", overview(traces)[0])
        traces.pop("gripper")
        self.assertEqual(overview(traces), [])

    def test_feedback_gap_too_wide_for_filter_does_not_invent_zero(self):
        # A gap can be valid for the original 100 ms continuity rule but too
        # wide for the tighter 25 ms filter, even with 401 samples per window.
        rows = self.report["reversal_trace"]["samples"]
        for i in range(1, 20):
            rows[i][0] = rows[0][0] + .04 + i/2000
        text = health_replay.review(self.save(self.report))
        first = next(line for line in text.splitlines() if line.startswith("joint1 "))
        self.assertIn("数据不足", first)
        self.assertIn("0.08000/—", first)
        self.assertIn("25 ms", text)

    def test_no_inference_from_truncated_trace_or_chart(self):
        data = self.report
        data["series"] = [{"t": 0., "v": [0.]*7}]
        data["reversal_trace"]["samples"] = data["reversal_trace"]["samples"][1:-1]
        with patch.object(health_replay, "analyze_window") as analyze:
            with self.assertRaisesRegex(ValueError, "完整逐帧"):
                health_replay.review(self.save(data))
            del data["reversal_trace"]
            with self.assertRaisesRegex(ValueError, "抽样曲线"):
                health_replay.review(self.save(data))
            analyze.assert_not_called()

    def test_reject_inconsistent_window_statistics(self):
        for key in ("samples", "fast_positive", "fast_negative", "reversals", "fast_fraction",
                    "span_rad", "peak_nm", "peak_rad_s", "min_c", "max_c", "duration_s"):
            with self.subTest(key=key):
                data = deepcopy(self.report)
                data["windows"]["joint1"][0][key] += 1
                with self.assertRaises(ValueError):
                    health_replay.review(self.save(data))

    def test_reject_bad_rows_missing_frames_and_wrong_units(self):
        for i in (200, 401):
            data = deepcopy(self.report)
            data["reversal_trace"]["samples"].pop(i)
            with self.assertRaises(ValueError):
                health_replay.review(self.save(data))
        second = self.report["reversal_trace"]["samples"][1]
        for row in (second, [0., *second[1:]], second[:-1], [1., 0., float("nan"), 0., 29.],
                    [1., False, 0., 0., 29.]):
            data = deepcopy(self.report)
            data["reversal_trace"]["samples"][2] = row
            with self.assertRaises(ValueError):
                health_replay.review(self.save(data))
        self.report["reversal_trace"]["columns"][1] = "q_deg"
        with self.assertRaisesRegex(ValueError, "列定义"):
            health_replay.review(self.save(self.report))

    def test_bad_metadata_or_overlapping_windows_cannot_report_success(self):
        wrong_rules = deepcopy(self.report)
        wrong_rules["window_criteria"]["speed_abs_gt_rad_s"] = .1
        overlap = deepcopy(self.report)
        windows = overlap["windows"]["joint1"]
        windows[1] = windows[0]
        for data in (wrong_rules, overlap, dict(self.report, format="wrong"),
                     dict(self.report, motion_authorized=True)):
            with self.assertRaises(ValueError):
                health_replay.review(self.save(data))

    def test_cli_no_hardware_lock_or_output_files(self):
        path = self.save(self.report)
        before = path.read_bytes()
        output, error = StringIO(), StringIO()
        with patch.object(motor_health, "PassiveCAN") as bus, patch.object(rs_health, "HealthGuard") as guard, \
                patch.object(rs_health, "operator_lock") as lock, patch.object(rs_health, "save_report") as save, \
                patch.object(rs_health, "new_directory") as folder, redirect_stdout(output), redirect_stderr(error):
            self.assertEqual(rs_health.main(["review", str(path)]), 0)
            self.assertEqual(rs_health.main(["review", str(path.parent / "missing.json")]), 1)
            for fn in (bus, guard, lock, save, folder):
                fn.assert_not_called()
        self.assertIn("不发送运动指令", output.getvalue())
        self.assertIn("离线复核失败", error.getvalue())
        self.assertEqual(before, path.read_bytes())
        self.assertEqual(list(path.parent.iterdir()), [path])
