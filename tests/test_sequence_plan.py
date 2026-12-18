"""仅验证离线工位协议和段约束，不打开设备。"""
from dataclasses import FrozenInstanceError, replace
import json
import math
from pathlib import Path
import tempfile
import unittest

from bayhack.calibration_plan import EXAMPLE, Waypoint, parse_plan
from bayhack.sequence_plan import (SITE_PLAN, Route, audit, draft_digest, load_site, read_route_file,
                                   validate_route, validate_site)


class AuditTests(unittest.TestCase):
    a = Waypoint("首点", (0., 1., 1., 0., 0., 0., 2.), 3.)
    b = Waypoint("末点", (.3, 1., 1., 0., 0., 0., 2.), .5)

    def test_examples_are_not_executable_routes(self):
        for path, distance, speed in ((EXAMPLE, 16, 0), (EXAMPLE.with_name("b601-virtual-teach-24.json"), 23, 14)):
            with self.subTest(path=path):
                points = parse_plan(path.read_text(encoding="utf-8"))
                report = audit(points)
                self.assertEqual(report["segments"], 23)
                self.assertEqual(report["over_distance"], distance)
                self.assertEqual(report["over_speed_in_10s"], speed)
                self.assertTrue(report["violations"])
                with self.assertRaisesRegex(ValueError, "虚拟示教"):
                    load_site(path, "can2")

    def test_seconds_are_from_start_point_only(self):
        for seconds in (3., 8):
            self.assertEqual(audit((replace(self.a, seconds=seconds), self.b))["violations"], [])
        for seconds in (1, 2.5, 9, 10, True, "3", float("inf"), float("nan")):
            with self.subTest(seconds=seconds):
                report = audit([replace(self.a, seconds=seconds), self.b])
                self.assertIn("整秒", report["violations"][0])
        report = audit([replace(self.a, seconds=2), self.b])
        self.assertIn("平均速度", report["violations"][0])
        self.assertEqual(report["over_speed_in_10s"], 0)

    def test_zero_displacement_and_floating_point_boundary(self):
        self.assertIn("位移为零", audit([self.a, self.a])["violations"][0])
        past_limit = replace(self.b, q=(math.nextafter(.3, 1.), *self.b.q[1:]))
        self.assertEqual(audit([self.a, past_limit])["over_distance"], 1)
        edge = replace(self.b, q=(1., *self.b.q[1:]))
        self.assertEqual(audit([self.a, edge])["over_speed_in_10s"], 0)
        fast = replace(self.b, q=(1.1, 2.2, *self.b.q[2:]))
        report = audit([self.a, fast])
        self.assertEqual(report["over_distance"], 1)
        self.assertEqual(report["over_speed_in_10s"], 1)
        self.assertRegex(report["violations"][0], "首点.*末点.*joint2")

    def test_terminal_joint_limit_and_fixed_gripper(self):
        bad = replace(self.b, q=(.3, -.001, *self.b.q[2:]))
        self.assertIn("joint2", audit([self.a, bad])["violations"][0])
        changed = replace(self.b, q=(*self.b.q[:6], 2.000000000001))
        self.assertIn("夹爪", audit([self.a, changed])["violations"][0])

    def test_only_explicit_tail_permits_closing_and_ignores_gripper_speed(self):
        start = Waypoint("末个采样", (.2, 0., 0., 0., 0., 0., .4), 2)
        closed = Waypoint("闭爪", (*start.q[:6], 0.), 2)
        folded = Waypoint("folded", (0.,)*7, .5)
        path = (start, closed, folded)
        self.assertIn("夹爪", audit(path)["violations"][0])
        self.assertEqual(audit(path, fold_start=1)["violations"], [])
        for index in (0, -1, True, 1., 2, 3):
            with self.subTest(index=index):
                self.assertTrue(audit(path, fold_start=index)["violations"])
        grip = math.nextafter(.4, 1.)
        path = (replace(start, q=(*start.q[:6], grip)), closed, folded)
        self.assertIn("0.40", audit(path, fold_start=1)["violations"][0])

    def test_approach_boundary_and_opening_limit(self):
        start = Waypoint("start-folded", (0.,)*7, 3)
        first = Waypoint("首点", (0.,)*6 + (.4,), 2)
        self.assertEqual(audit([start, first], sample_start=1)["violations"], [])
        for invalid in (-1, 0, 2, True, 1., "1", None):
            with self.subTest(index=invalid):
                self.assertTrue(audit([start, first], sample_start=invalid)["violations"])
        past = replace(first, q=(0.,)*6 + (math.nextafter(.4, 1.),))
        self.assertIn("0.40", audit([start, past], sample_start=1)["violations"][0])
        report = audit([start, first, replace(start, name="folded")], sample_start=2, fold_start=2)
        self.assertIn("sample_start", report["violations"][0])


class SiteTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "route.json"
        # 仅用作字段与分段测试，不能作为硬件运行路径。
        self.rows = [dict(name=f"点{i+1}", q=[.15*(i-14), .1, .2, 0, 0, 0, 2.1], seconds=3)
                     for i in range(14)]
        self.fold = [dict(name=f"闭爪{i}", q=[*self.rows[-1]["q"][:6], opening], seconds=2)
                     for i, opening in enumerate((1.75, 1.4, 1.05, .7, .35, 0), 1)]
        self.fold.extend([dict(name="收臂", q=[0, .1, .2, 0, 0, 0, 0], seconds=2),
                          dict(name="folded", q=[0]*7, seconds=.5)])
        self.data = dict(format="bayhack.rs.calibration-route", version=1, model="B601-RS", units="rad",
                         channel="can2", camera_serial="Test-01", commissioned=True, fit_count=10,
                         points=self.rows, return_to_fold=self.fold)

    def load(self, **changes):
        data = {**self.data, **changes}
        data["accepted_sha256"] = draft_digest(data)
        self.path.write_text(json.dumps(data), encoding="utf-8-sig")
        return load_site(self.path, "can2")

    def test_bound_route_is_immutable_and_preserves_order(self):
        self.assertEqual(SITE_PLAN, Path.home() / ".config/bayhack/b601-rs-calibration.json")
        route = self.load()
        self.assertIsInstance(route, Route)
        self.assertEqual((route.fit_count, route.channel, route.camera_serial), (10, "can2", "Test-01"))
        self.assertEqual([p.name for p in route.points], [row["name"] for row in self.rows])
        self.assertEqual([p.name for p in route.return_to_fold], [row["name"] for row in self.fold])
        self.assertEqual(route.via, ((),)*13)
        self.assertEqual((route.approach, route.sample_start), ((), 0))
        self.assertEqual(route.all_points, route.points + route.return_to_fold)
        self.assertEqual(route.fold_start, 14)
        self.assertEqual(route.return_to_fold[-1].q, (0.,)*7)
        with self.assertRaises(FrozenInstanceError):
            route.fit_count = 11
        with self.assertRaises(TypeError):
            route.points[0] = route.points[1]

    def approach(self):
        target = self.rows[0]["q"][:6]
        rows = [dict(name=f"展开{i}", q=[*(q*i/10 for q in target), 0.], seconds=3)
                for i in range(10)]
        rows[0]["name"] = "start-folded"
        rows.extend(dict(name=f"张爪{i}", q=[*target, .3*i], seconds=3) for i in range(7))
        return rows

    def test_read_and_validate_one_snapshot_including_approach_and_via(self):
        via = [[dict(name="过渡", q=[-2., .1, .2, 0, 0, 0, 2.1], seconds=2)]] + [[]]*12
        data = dict(self.data, commissioned=False, approach=self.approach(), via=via)
        self.path.write_text(json.dumps(data), encoding="utf-8")
        snapshot = read_route_file(self.path)
        with self.assertRaisesRegex(ValueError, "现场独立验收"):
            validate_site(snapshot, "can2")
        checked = dict(snapshot, commissioned=True, accepted_sha256=draft_digest(snapshot))
        route = validate_site(checked, "can2")
        self.assertEqual((route.sample_start, route.fold_start), (17, 32))
        self.assertEqual(route.all_points[:17], route.approach)
        self.assertEqual(route.all_points[17:20], (route.points[0], route.via[0][0], route.points[1]))
        self.assertEqual(route.all_points[32:], route.return_to_fold)
        self.assertEqual(audit(route.all_points, sample_start=17, fold_start=32)["violations"], [])
        checked["approach"][2]["seconds"] = 4
        with self.assertRaisesRegex(ValueError, "内容与现场登记不符"):
            validate_site(checked, "can2")
        self.assertEqual(route.approach[2].seconds, 3)

    def test_approach_requires_all_zero_start_and_valid_unique_waypoints(self):
        data = dict(self.data, commissioned=False)
        for invalid in ([], None, {}, self.approach()[1:], self.approach()[:3]):
            with self.subTest(approach=invalid), self.assertRaises(ValueError):
                validate_route(dict(data, approach=invalid), "can2")
        for axis in range(7):
            rows = self.approach()
            rows[0]["q"][axis] = .00001
            with self.subTest(axis=axis), self.assertRaisesRegex(ValueError, "全零"):
                validate_route(dict(data, approach=rows), "can2")
        for change, reason in ((dict(name="点1"), "重复"), (dict(name="folded"), "重复"),
                               (dict(seconds=2.5), "整秒"), (dict(seconds=2), "平均速度"),
                               (dict(q=[-2.9]+[0]*6), "joint1"), (dict(extra=0), "approach")):
            rows = self.approach()
            rows[1].update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, reason):
                validate_route(dict(data, approach=rows), "can2")
        with self.assertRaisesRegex(ValueError, "512"):
            validate_route(dict(data, approach=self.approach(), via=[[self.rows[0]]*37]*13), "can2")

    def test_approach_rejects_detours_reversals_and_overlapping_actions(self):
        data = dict(self.data, commissioned=False)
        # A small off-line excursion on J2 still respects monotonicity on all six axes.
        for i, axis, delta, reason in ((2, 1, .001, "绕路"), (2, 4, .001, "绕路"),
                                        (8, 6, .05, "夹爪必须保持零位"),
                                        (10, 6, .05, "禁止同时"), (12, 0, .05, "须保持不动"),
                                        (12, 6, -.31, "递增"), (-1, 6, -.11, "0.40")):
            rows = self.approach()
            rows[i]["q"][axis] += delta
            with self.subTest(i=i, axis=axis), self.assertRaisesRegex(ValueError, reason):
                validate_route(dict(data, approach=rows), "can2")
        rows = self.approach()
        rows.insert(3, dict(name="往回", q=[x*.9 for x in rows[2]["q"]], seconds=3))
        with self.assertRaisesRegex(ValueError, "反向"):
            validate_route(dict(data, approach=rows), "can2")

    def test_fold_requires_named_all_zero_terminal_no_inferred_segments(self):
        for invalid in ([], None, self.fold[:1], self.fold[-1:], self.fold[-2:],
                        [*self.fold[:-1], dict(self.fold[-1], name="休息")],
                        [*self.fold[:-1], dict(self.fold[-1], seconds=True)]):
            with self.subTest(rows=invalid), self.assertRaises(ValueError):
                self.load(return_to_fold=invalid)
        for i in range(7):
            self.fold[-1]["q"][i] = .00001
            with self.subTest(axis=i), self.assertRaisesRegex(ValueError, "全零"):
                self.load()
            self.fold[-1]["q"][i] = 0

    def test_already_closed_gripper_uses_explicit_arm_only_tail(self):
        for row in self.rows:
            row["q"][6] = 0
        route = self.load(return_to_fold=self.fold[-2:])
        self.assertEqual(len(route.return_to_fold), 2)
        with self.assertRaisesRegex(ValueError, "夹爪必须保持零位"):
            self.load()

    def test_no_simultaneous_motion_during_or_at_end_of_closing(self):
        for i in (0, 2, 5):
            self.fold[i]["q"][0] += .01
            with self.subTest(step=i), self.assertRaisesRegex(ValueError, "禁止同时"):
                self.load()
            self.fold[i]["q"][0] -= .01
        self.fold[0]["q"][6] = self.rows[-1]["q"][6]
        self.fold[0]["q"][0] += .01
        with self.assertRaisesRegex(ValueError, "归零前六轴须保持不动"):
            self.load()

    def test_claw_must_decrease_by_at_most_point_four_then_stay_at_zero(self):
        for opening in (1.69, 2.1, 2.11):
            self.fold[0]["q"][6] = opening
            with self.subTest(opening=opening), self.assertRaisesRegex(ValueError, "闭爪1.*0.40"):
                self.load()
        self.fold[0]["q"][6] = 1.75
        self.fold[-2]["q"][6] = .01
        with self.assertRaisesRegex(ValueError, "夹爪必须保持零位"):
            self.load()

    def test_strict_header_commissioning_and_sensor_identity(self):
        for changes in (dict(version=True), dict(version=1.), dict(version=2), dict(model="DM"),
                        dict(units="deg"), dict(commissioned=False), dict(commissioned=1),
                        dict(channel="can1"), dict(extra=1), dict(camera_serial=None),
                        dict(camera_serial=""), dict(camera_serial=" Test"), dict(camera_serial="a\x00b")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.load(**changes)
        self.data["channel"] = "usb"
        self.data["accepted_sha256"] = draft_digest(self.data)
        self.path.write_text(json.dumps(self.data))
        with self.assertRaisesRegex(ValueError, "通道"):
            load_site(self.path, "usb")
        del self.data["camera_serial"]
        with self.assertRaises(ValueError):
            self.load()

    def test_duplicate_keys_malformed_and_oversize_json(self):
        original = json.dumps(self.data)
        for key in ("channel", "name", "q", "seconds"):
            duplicate = original.replace(f'"{key}":', f'"{key}": 1, "{key}":', 1)
            self.path.write_text(duplicate)
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "重复"):
                load_site(self.path, "can2")
        for invalid in (b"{}", b"[", b"null", b"\xff", b" " * (256*1024) + b"{}"):
            self.path.write_bytes(invalid)
            with self.assertRaises(ValueError):
                load_site(self.path, "can2")

    def test_minimum_counts_and_duplicate_sampling_pose_across_split(self):
        for fit_count in (True, 9, 11, 10., "10"):
            with self.subTest(fit_count=fit_count), self.assertRaises(ValueError):
                self.load(fit_count=fit_count)
        with self.assertRaisesRegex(ValueError, "验证点"):
            self.load(points=self.rows[:-1])
        self.rows[-1]["q"] = self.rows[0]["q"]
        with self.assertRaisesRegex(ValueError, "姿态过近或重复"):
            self.load()

    def test_both_lists_require_valid_fields_joint_limits_and_unique_names(self):
        for rows in (self.rows, self.fold):
            first = rows[0]
            for override in (dict(q=[0]*6), dict(q=[True]+[0]*6), dict(q=[0, -.001]+[0]*5),
                             dict(q=[0]*6 + [5.1]), dict(q=[0]*6 + [float("nan")]),
                             dict(name="folded"), dict(skill="execute")):
                rows[0] = dict(first, **override)
                with self.subTest(override=override), self.assertRaises(ValueError):
                    self.load()
            rows[0] = first

    def test_sampling_boundary_and_whole_fold_are_audited(self):
        self.rows[-1]["seconds"] = 10
        with self.assertRaisesRegex(ValueError, "点14.*闭爪1.*整秒"):
            self.load()
        self.rows[-1]["seconds"] = 3
        self.fold[0]["seconds"] = 2.5
        with self.assertRaisesRegex(ValueError, "闭爪1.*闭爪2.*整秒"):
            self.load()
        self.fold[0]["seconds"] = 2
        self.fold[-2]["q"][0] = .25
        with self.assertRaisesRegex(ValueError, "闭爪6.*收臂.*位移"):
            self.load()
        self.fold[-2]["q"][0] = -.25
        with self.assertRaisesRegex(ValueError, "收臂.*folded.*平均速度"):
            self.load()

    def test_explicit_via_preserves_sampling_order_and_fit_count(self):
        self.rows[0]["q"][0] = -2.52
        with self.assertRaisesRegex(ValueError, "点1.*点2.*位移"):
            self.load()
        groups = [[] for _ in range(13)]
        groups[0] = [dict(name="第一过渡", q=[-2.27, .1, .2, 0, 0, 0, 2.1], seconds=3),
                     dict(name="第二过渡", q=[-2.02, .1, .2, 0, 0, 0, 2.1], seconds=2)]
        # 过渡点可邻近采样点。下一个例子位于拟合与验证之间。
        groups[9] = [dict(name="末段过渡", q=[-.705, .1, .2, 0, 0, 0, 2.1], seconds=2)]
        route = self.load(via=groups)
        self.assertEqual((len(route.points), route.fit_count, len(route.via)), (14, 10, 13))
        self.assertEqual(route.via[1], ())
        self.assertIsInstance(route.via[0], tuple)
        expected = ["点1", "第一过渡", "第二过渡", "点2"]
        self.assertEqual([p.name for p in route.all_points[:4]], expected)
        self.assertEqual([p.name for p in route.all_points[11:14]], ["点10", "末段过渡", "点11"])
        self.assertEqual(route.fold_start, 17)
        self.assertEqual(route.all_points[route.fold_start:], route.return_to_fold)
        self.assertEqual(audit(route.all_points, fold_start=route.fold_start)["violations"], [])

    def test_via_structure_and_combined_point_budget(self):
        for invalid in (None, {}, [], [[]]*12, [[]]*14, [None]+[[]]*12, [self.fold[0]]+[[]]*12):
            with self.subTest(via=invalid), self.assertRaisesRegex(ValueError, "via"):
                self.load(via=invalid)
        with self.assertRaisesRegex(ValueError, "512"):
            self.load(via=[[self.fold[0]]*39]*13)

    def test_via_fields_gripper_timing_and_both_connections_are_checked(self):
        row = dict(name="过渡", q=[-2., .1, .2, 0, 0, 0, 2.1], seconds=2)
        for bad, reason in ((dict(row, command="skip"), "via"),
                            (dict(row, name="folded"), "重复"),
                            (dict(row, seconds=2.5), "过渡.*点2.*整秒"),
                            (dict(row, q=[-2.]+[0]*6), "夹爪"),
                            (dict(row, q=[-3.]+row["q"][1:]), "joint1"),
                            (dict(row, q=[-1.72]+row["q"][1:]), "点1.*过渡.*位移"),
                            (dict(row, q=[-2.29]+row["q"][1:]), "过渡.*点2.*位移")):
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, reason):
                self.load(via=[[bad]]+[[]]*12)
        self.rows[0]["seconds"] = 1.5
        with self.assertRaisesRegex(ValueError, "点1.*过渡.*整秒"):
            self.load(via=[[row]]+[[]]*12)
