"""测试离线草案，不生成已验收文件，不使用 ROS。"""
from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest

from bayhack.calibration_plan import EXAMPLE, Waypoint, parse_plan
from bayhack.sequence_draft import build_draft, summarize, with_approach
from bayhack.sequence_plan import audit, load_site, validate_route


class DraftTests(unittest.TestCase):
    def setUp(self):
        self.samples = [Waypoint(f"P{i}", (.15*(i-13), .4, .5, 0., 0., 0., 3.6), 2.)
                        for i in range(14)]

    def draft(self, **changes):
        args = dict(points=self.samples, fit_count=10, channel="can2", camera_serial="Test-01")
        return build_draft(**{**args, **changes})

    def check_path(self, draft):
        path = [draft["points"][0]]
        for group, end in zip(draft["via"], draft["points"][1:], strict=True):
            path.extend(group)
            path.append(end)
        fold_start = len(path)
        path.extend(draft["return_to_fold"])
        self.assertEqual(len(path), len({p["name"] for p in path}))
        for row in path:
            self.assertEqual(set(row), {"name", "q", "seconds"})
            self.assertIs(type(row["seconds"]), int)
            self.assertTrue(2 <= row["seconds"] <= 8)
        for i, (a, b) in enumerate(zip(path, path[1:]), 1):
            distance = max(abs(x-y) for x, y in zip(a["q"][:6], b["q"][:6]))
            if a["q"][6] != b["q"][6]:
                self.assertGreaterEqual(i, fold_start)
                self.assertEqual(a["seconds"], 3)
                self.assertEqual(distance, 0)
                self.assertTrue(0 < a["q"][6] - b["q"][6] <= .40)
                continue
            self.assertEqual(b["q"][6], path[0]["q"][6] if i < fold_start else 0)
            self.assertTrue(0 < distance <= .24)
            self.assertLessEqual(distance/a["seconds"], .08)
            self.assertLessEqual((distance+.025)/a["seconds"], .10)
        report = audit([Waypoint(**p) for p in path],
                       fold_start=fold_start if draft["return_to_fold"] else None)
        self.assertEqual(report["violations"], [])

    def test_existing_24_points_are_preserved_exactly(self):
        original = EXAMPLE.with_name("b601-virtual-teach-24.json").read_text(encoding="utf-8")
        samples = parse_plan(original)
        draft = self.draft(points=samples, fit_count=18)
        self.assertEqual(samples, parse_plan(original))
        self.assertEqual({k: v for k, v in draft.items() if k not in ("points", "via", "return_to_fold")},
                         dict(format="bayhack.rs.calibration-route", version=1, model="B601-RS",
                              units="rad", channel="can2", camera_serial="Test-01", commissioned=False,
                              fit_count=18))
        self.assertIs(draft["commissioned"], False)
        self.assertEqual(draft["return_to_fold"], [])
        self.assertEqual(len(draft["via"]), 23)
        for sample, row in zip(samples, draft["points"], strict=True):
            self.assertEqual(row["name"], sample.name)
            self.assertEqual(row["q"], list(sample.q))
        for a, b, group in zip(samples, samples[1:], draft["via"]):
            for i, via in enumerate(group, 1):
                for x, y, z in zip(a.q, b.q, via["q"]):
                    self.assertAlmostEqual(z, x + (y-x)*i/(len(group)+1))
        self.check_path(draft)
        report = summarize(draft)
        self.assertEqual(report["segments"], 120)
        self.assertEqual(report["pair_seconds"], [9, 15, 24, 15, 18, 9, 15, 12, 21, 18, 9, 24,
                                                  12, 12, 18, 15, 27, 18, 15, 12, 18, 12, 12])
        self.assertEqual(report["sampling_seconds"], 360)
        self.assertEqual(report["over_10s"], 20)
        self.assertTrue(report["fold_missing"])
        self.assertEqual((report["fold_segments"], report["fold_seconds"]), (0, 0))
        self.assertAlmostEqual(report["max_step_rad"], .23594995106948152)
        self.assertAlmostEqual(report["max_avg_rad_s"], .07864998368982717)

    def test_direct_and_long_original_durations_use_departure_time(self):
        for i, seconds in enumerate((.5, 2.5, 7.1, 10, 10.5, 30)):
            self.samples[i] = replace(self.samples[i], seconds=seconds)
        draft = self.draft()
        self.check_path(draft)
        self.assertEqual([len(g) for g in draft["via"][:6]], [0, 0, 0, 1, 1, 3])
        report = summarize(draft)
        self.assertEqual(report["pair_seconds"], [2, 3, 8, 10, 12, 32] + [2]*7)
        self.assertEqual(report["over_10s"], 2)

    def test_from_fold_preserves_the_original_route_and_accounts_for_all_segments(self):
        samples = parse_plan(EXAMPLE.with_name("b601-virtual-teach-24.json").read_text(encoding="utf-8"))
        base = self.draft(points=samples, fit_count=18, official_fold=True)
        snapshot = json.dumps(base)
        draft = with_approach(base)
        self.assertEqual(draft, self.draft(points=samples, fit_count=18, official_fold=True, from_fold=True))
        self.assertEqual({k: v for k, v in draft.items() if k != "approach"}, base)
        self.assertIs(draft["commissioned"], False)
        self.assertNotIn("approach_segments", summarize(base))
        route = validate_route(draft, "can2")
        self.assertEqual((route.sample_start, route.fold_start, len(route.all_points)), (19, 140, 160))
        self.assertEqual(route.all_points[0].name, "start-folded")
        self.assertEqual(route.all_points[0].q, (0.,)*7)
        self.assertEqual(route.all_points[19].q, samples[0].q)
        for i, (a, b) in enumerate(zip(route.approach, route.all_points[1:])):
            if i < 7:
                self.assertEqual(b.q[6], 0.)
                for x, y, z in zip(a.q[:6], b.q[:6], samples[0].q[:6]):
                    self.assertAlmostEqual(y, z*(i+1)/7)
                    self.assertLessEqual(abs(y-x), .24)
                    self.assertLessEqual((abs(y-x)+.025)/a.seconds, .10)
            else:
                self.assertEqual(a.q[:6], samples[0].q[:6])
                self.assertEqual(a.q[:6], b.q[:6])
                self.assertAlmostEqual(b.q[6]-a.q[6], .30)
                self.assertLessEqual(b.q[6]-a.q[6]+.08, .40)
        report = summarize(draft)
        self.assertEqual((report["segments"], report["sampling_segments"], report["fold_segments"]),
                         (159, 120, 20))
        self.assertEqual((report["approach_segments"], report["approach_arm_segments"],
                          report["approach_seconds"]), (19, 7, 21))
        self.assertEqual((report["approach_gripper_segments"], report["approach_gripper_estimate_seconds"]),
                         (12, 36))
        self.assertEqual(report["pair_seconds"], summarize(base)["pair_seconds"])
        draft["points"][0]["q"][2] = .7
        self.assertEqual(json.dumps(base), snapshot)

    def test_upgrade_requires_complete_uncommissioned_old_draft(self):
        base = self.draft(official_fold=True)
        for invalid in (None, {}, self.draft(), with_approach(base), dict(base, approach=[]),
                        dict(base, commissioned=True), dict(base, commissioned=0),
                        dict(base, accepted_sha256="hash"), dict(base, extra=True),
                        dict(base, fit_count=13), dict(base, channel="usb")):
            with self.subTest(data=invalid), self.assertRaises(ValueError):
                with_approach(invalid)
        del base["via"]  # Earlier direct-only plans had no via key.
        expanded = with_approach(base)
        self.assertNotIn("via", expanded)
        self.assertEqual(summarize(expanded)["sampling_segments"], 13)
        self.assertTrue(validate_route(expanded, "can2").approach)

    def test_optional_approach_is_independent_of_folding_and_handles_zero_axes(self):
        only_arm = [replace(p, q=(*p.q[:6], 0.)) for p in self.samples]
        draft = self.draft(points=only_arm, from_fold=True)
        self.assertFalse(draft["return_to_fold"])
        self.assertEqual(summarize(draft)["approach_gripper_segments"], 0)
        self.samples[0] = replace(self.samples[0], q=(0.,)*6+(3.6,))
        self.samples[1] = replace(self.samples[1], name="approach-0001")
        draft = self.draft(official_fold=True, from_fold=True)
        self.assertEqual(summarize(draft)["approach_arm_segments"], 0)
        route = validate_route(draft, "can2")
        self.assertEqual((route.sample_start, route.approach[0].name), (12, "start-folded"))
        self.samples[0] = replace(self.samples[0], name="start-folded")
        with self.assertRaisesRegex(ValueError, "重名"):
            self.draft(from_fold=True)
        only_arm[0] = replace(only_arm[0], q=(0.,)*7)
        with self.assertRaisesRegex(ValueError, "全零"):
            self.draft(points=only_arm, from_fold=True)
        for invalid in (1, "true", None):
            with self.subTest(flag=invalid), self.assertRaises(ValueError):
                self.draft(from_fold=invalid)

    def test_explicit_official_fold_only_after_the_original_24_points(self):
        original = EXAMPLE.with_name("b601-virtual-teach-24.json").read_text(encoding="utf-8")
        samples = parse_plan(original)
        draft = self.draft(points=samples, fit_count=18, official_fold=True)
        self.check_path(draft)
        self.assertIs(draft["commissioned"], False)
        self.assertEqual([row["q"] for row in draft["points"]], [list(p.q) for p in samples])
        tail = draft["return_to_fold"]
        self.assertEqual(tail[-1]["name"], "folded")
        self.assertEqual(tail[-1]["q"], [0.]*7)
        for i, row in enumerate(tail[:11], 1):
            self.assertEqual(row["q"][:6], list(samples[-1].q[:6]))
            self.assertAlmostEqual(row["q"][6], 3.6*(11-i)/11)
        for i, row in enumerate(tail[11:], 1):
            self.assertEqual(row["q"][6], 0.)
            for x, y in zip(samples[-1].q[:6], row["q"][:6]):
                self.assertAlmostEqual(y, x * (9-i)/9)
        report = summarize(draft)
        self.assertFalse(report["fold_missing"])
        self.assertEqual((report["segments"], report["sampling_segments"], report["fold_segments"]),
                         (140, 120, 20))
        self.assertEqual((report["gripper_segments"], report["gripper_estimate_seconds"]), (11, 33))
        self.assertEqual((report["fold_arm_segments"], report["fold_seconds"]), (9, 27))
        self.assertEqual(report["sampling_seconds"], 360)
        self.assertEqual(report["over_10s"], 20)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "draft.json"
            path.write_text(json.dumps(draft), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "现场独立验收"):
                load_site(path, "can2")

    def test_exact_and_just_over_distance_and_speed_limits(self):
        for delta, count, seconds in ((.16, 1, 2), (math.nextafter(.16, 1.), 1, 3),
                                      (.24, 1, 3), (math.nextafter(.24, 1.), 2, 2),
                                      (.48, 2, 3), (1.2, 5, 3)):
            with self.subTest(delta=delta):
                points = [replace(p, q=(*p.q[:6], 0.)) for p in self.samples]
                points[-1] = replace(points[-1], q=(delta, *([0.]*6)))
                draft = self.draft(points=points, official_fold=True)
                self.check_path(draft)
                self.assertEqual(len(draft["return_to_fold"]), count)
                self.assertEqual(draft["points"][-1]["seconds"], seconds)
                self.assertEqual(summarize(draft)["gripper_segments"], 0)

    def test_only_close_when_already_at_zero_and_skip_name_collisions(self):
        self.samples[0] = replace(self.samples[0], name="close-0001")
        self.samples[1] = replace(self.samples[1], name="via-0001")
        self.samples[-1] = replace(self.samples[-1], q=(0.,)*6 + (3.6,))
        draft = self.draft(official_fold=True)
        self.check_path(draft)
        self.assertEqual(draft["return_to_fold"][-1]["name"], "folded")
        self.assertEqual(summarize(draft)["fold_arm_segments"], 0)
        points = [replace(p, q=(*p.q[:6], 0.)) for p in self.samples]
        with self.assertRaisesRegex(ValueError, "已在全零"):
            self.draft(points=points, official_fold=True)

    def test_reject_bad_inputs_and_unapproved_changes_of_opening(self):
        for arg in (dict(channel="usb"), dict(channel=None), dict(camera_serial=None),
                    dict(camera_serial="x y"), dict(camera_serial=""), dict(fit_count=True),
                    dict(fit_count=11), dict(points=[]), dict(points=[{}]), dict(official_fold=1),
                    dict(official_fold=None), dict(official_fold="false")):
            with self.subTest(arg=arg), self.assertRaises(ValueError):
                self.draft(**arg)
        q = self.samples[0].q
        for change in (dict(name=" folded"), dict(name="folded"), dict(q=self.samples[-1].q),
                       dict(q=(*q[:6], q[6]+1e-12)), dict(q=(*q[:5], 3.15, 3.6)),
                       dict(seconds=True), dict(seconds=float("nan"))):
            with self.subTest(change=change), self.assertRaises(ValueError):
                points = [replace(self.samples[0], **change), *self.samples[1:]]
                self.draft(points=points, official_fold=True)

    def test_oversize_expanded_route_is_rejected(self):
        points = [Waypoint(f"P{i}", (.15*(i//2), .4, .5, 0., 0., 3*(-1)**i, 3.6), 2.)
                  for i in range(24)]
        with self.assertRaisesRegex(ValueError, "超过 512"):
            self.draft(points=points, official_fold=True)
