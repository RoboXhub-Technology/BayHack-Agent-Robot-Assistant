"""Verify that rendering offline health reports never turns input into markup."""
from base64 import b64encode
from hashlib import sha256
import json
import re
import unittest

from bayhack.health_report import render_report
from bayhack.rs import MOTORS
from bayhack.rs_health import demo


class HealthReportTests(unittest.TestCase):
    def setUp(self):
        self.report = {
            "format": "bayhack.motor-health.v1", "channel": "can2", "synthetic": True,
            "started_utc": "2026-01-02T03:04:05Z", "duration_s": 0, "stop_c": 60,
            "fault": None, "motors": [dict(name=name, count=0) for name in MOTORS], "series": [],
        }

    def check_page(self):
        page = render_report(self.report)
        data, script = re.findall(r"<script[^>]*>(.*?)</script>", page, re.S)
        self.assertEqual(json.loads(data), self.report)
        self.assertIn("script-src 'sha256-" + b64encode(sha256(script.encode()).digest()).decode() + "'", page)
        self.assertIn("connect-src 'none'", page)
        self.assertNotRegex(script, r"innerHTML|document\.write|eval\(")
        self.assertNotRegex(page, r"<script src=|<iframe|<img")
        return script

    def test_missing_and_partial_readings_are_not_filled_in(self):
        empty_script = self.check_page()
        self.report["series"] = [dict(t=0, q=[None]*7, tau=[None]*7, c=[None]*7, v=[0.0]*7)]
        self.report["synthetic"] = False
        self.assertEqual(self.check_page(), empty_script)

    def test_diagnostic_text_cannot_escape_the_json_block(self):
        reason = "joint3 温度过高</script><img src=x onerror=alert(1)><script><!--"
        self.report["fault"] = {"at_s": 0, "reason": reason}
        self.report["channel"] = "</script><script>alert(2)</script>"
        self.check_page()

    def test_per_axis_windows_preserve_full_frame_evidence_and_legacy_reports(self):
        self.report = demo("vibration")
        script = self.check_page()
        page = render_report(self.report)
        self.assertIn("超限帧 + / −", page)
        self.assertIn("换向次数", page)
        self.assertIn("电机故障位由驱动上报", page)
        self.assertIn("离线记录不授权运动", page)
        suspect = self.report["windows"]["joint3"][-1]
        self.assertTrue(suspect["suspect"])
        self.assertFalse(self.report["windows"]["gripper"][-1]["suspect"])
        self.assertGreater(suspect["samples"], sum(
            suspect["start_s"] <= point["t"] <= suspect["end_s"] for point in self.report["series"]))
        # Older files still have a 10 Hz curve but no raw-frame statistics.
        del self.report["windows"], self.report["window_criteria"]
        self.assertEqual(self.check_page(), script)
        self.assertIn("仅凭抽样曲线无法还原换向次数", script)

    def test_nonfinite_data_is_rejected(self):
        self.report["motors"][0]["max_c"] = float("nan")
        with self.assertRaises(ValueError):
            render_report(self.report)
