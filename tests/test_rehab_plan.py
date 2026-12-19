"""Offline tests, no ROS or hardware."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from io import StringIO
import json
import math
from pathlib import Path
import random
import tempfile
import unittest
from unittest.mock import Mock

from bayhack.rehab_plan import load_plan, main
from bayhack.rs import ENABLED_CODES, LIMITS, MOTORS, TOLERANCE


EXAMPLE = Path(__file__).resolve().parents[1] / "examples/rehab-route.draft.json"


class StatusImportTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name) / "route.json"
        self.a, self.b = self.out.with_name("a.json"), self.out.with_name("b.json")
        self.args = ["draft", "--channel", "can2", "--camera-serial", "TEST-CAMERA",
                     "--start", "a", "--out", str(self.out),
                     "--edge", "a", "b", "4", "--edge", "b", "a", "5"]
        self.status = dict(model="rs", channel="can2", units="rad, rad/s", motor_order=MOTORS,
                           positions=[0, .8, 1, .02, -.03, 0, -.10], velocities=[.01]*7,
                           codes=ENABLED_CODES, enabled=True, active=True, mode="mit",
                           state="IDLE", errors=[], bayhack_inhibited=False)
        self.a.write_text(json.dumps(self.status), encoding="utf-8-sig")
        self.q = [.12123456789, .802, 1, -.02, .03, -.02, -.11]
        self.b.write_text(json.dumps(dict(self.status, positions=self.q)), encoding="utf-8")
        self.files = ["--status", "b", str(self.b), "--status", "a", str(self.a)]

    def command(self, *inputs, expected=0):
        output = StringIO()
        with redirect_stdout(output), redirect_stderr(output):
            self.assertEqual(main([*self.args, *inputs]), expected, output.getvalue())
        self.assertEqual(self.out.exists(), expected == 0)
        return output.getvalue()

    def test_records_start_gripper_even_when_start_is_last_file(self):
        backup = self.b.read_bytes()
        message = self.command(*self.files)
        self.assertIn("统一登记为起点 a 的 -0.100000 rad", message)
        self.assertIn("快照不能证明连续静止", message)
        plan = load_plan(self.out, require_commissioned=False)
        self.assertEqual(plan.poses["a"], tuple(self.status["positions"]))
        self.assertEqual(plan.poses["b"], (*self.q[:6], -.1))
        self.assertEqual(self.b.read_bytes(), backup)
        with self.assertRaisesRegex(ValueError, "未现场验收"):
            load_plan(self.out)

    def test_import_mixes_with_manual_poses_and_warns_about_historical_lock(self):
        self.a.write_text(json.dumps(dict(self.status, bayhack_inhibited=True)), encoding="utf-8")
        message = self.command("--status", "a", str(self.a), "--pose", "b", *map(str, self.q))
        self.assertIn("未解锁", message)
        plan = load_plan(self.out, require_commissioned=False)
        self.assertFalse(plan.commissioned)
        self.assertEqual(plan.poses["b"], (*self.q[:6], -.1))

    def test_invalid_motor_status_never_becomes_a_draft(self):
        for field, value in (("codes", [2]*6), ("codes", [2.0]*7), ("codes", [1]*7),
                             ("active", 1), ("enabled", False), ("mode", "pos"), ("state", "TRAJ_RUNNING"),
                             ("errors", [1]), ("errors", None), ("model", "dm"), ("channel", "can1"),
                             ("units", "deg"), ("motor_order", MOTORS[::-1]), ("bayhack_inhibited", 0),
                             ("velocities", [0]*6), ("velocities", [True]*7), ("velocities", [math.nan]*7),
                             ("velocities", [10**400]*7), ("positions", [True]*7), ("positions", [0]*6),
                             ("positions", [*self.q[:6], -.181]), ("positions", [*self.q[:6], -.51])):
            with self.subTest(field=field, value=value):
                data = dict(self.status, positions=self.q)
                data[field] = value
                self.b.write_text(json.dumps(data), encoding="utf-8")
                self.assertIn("b", self.command(*self.files, expected=1))

    def test_input_names_and_raw_gripper_are_checked_before_normalization(self):
        self.assertIn("重复", self.command(*self.files, "--pose", "a", *map(str, self.q), expected=1))
        self.assertIn("起点", self.command("--status", "c", str(self.a), "--status", "b", str(self.b),
                                        expected=1))
        self.a.write_text(json.dumps(dict(self.status, positions=[0]*6 + [-.5])), encoding="utf-8")
        self.assertIn("夹爪反馈", self.command("--status", "a", str(self.a),
                                           "--pose", "b", *map(str, [*self.q[:6], -.501]), expected=1))
        self.assertIn("夹爪登记值须相同", self.command("--pose", "a", *map(str, self.status["positions"]),
                                                 "--pose", "b", *map(str, self.q), expected=1))

    def test_rejects_non_status_files(self):
        for raw in (b"{}", b"\xff", b" " * (256*1024+1), b'{"a":1,"a":2}'):
            self.b.write_bytes(raw)
            self.assertIn("点位 b", self.command(*self.files, expected=1))


class RehabPlanTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "route.json"
        self.data = json.loads(EXAMPLE.read_text(encoding="utf-8"))
        self.data.update(commissioned=True, camera_serial="TEST-CAMERA")

    def load(self, **updates):
        self.path.write_text(json.dumps({**self.data, **updates}), encoding="utf-8")
        return load_plan(self.path)

    def test_example_cannot_generate_motion(self):
        with self.assertRaisesRegex(ValueError, "未现场验收"):
            load_plan(EXAMPLE)
        draft = load_plan(EXAMPLE, require_commissioned=False)
        self.assertFalse(draft.commissioned)
        with self.assertRaisesRegex(ValueError, "未验收"):
            draft.choose(draft.start, draft.poses[draft.start], random)
        output = StringIO()
        with redirect_stdout(output):
            self.assertEqual(main(["validate", "--plan", str(EXAMPLE)]), 0)
        self.assertIn("未验收草案", output.getvalue())

    def test_draft_command_preserves_explicit_poses_and_edges_without_overwriting(self):
        args = ["draft", "--channel", "can2", "--camera-serial", "TEST-CAMERA",
                "--start", "a", "--out", str(self.path),
                "--pose", "a", "0", "1", "1", "0", "0", "0", "-0.1",
                "--pose", "b", "-0.1", "1", "1", "0", "0", "0", "-0.1",
                "--edge", "a", "b", "3", "--edge", "b", "a", "4"]
        with redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            self.assertEqual(main(args), 0)
            saved = self.path.read_bytes()
            self.assertEqual(main(args), 1)
            self.assertEqual(saved, self.path.read_bytes())
        plan = load_plan(self.path, require_commissioned=False)
        self.assertFalse(plan.commissioned)
        self.assertEqual(plan.poses["b"], (-.1, 1, 1, 0, 0, 0, -.1))
        self.assertEqual([(e.source, e.target, e.seconds) for e in plan.edges],
                         [("a", "b", 3), ("b", "a", 4)])
        self.assertEqual(plan.start, "a")
        self.assertEqual((plan.channel, plan.camera_serial), ("can2", "TEST-CAMERA"))

    def test_refuses_untyped_or_ambiguous_input(self):
        for field, value in (("commissioned", 1), ("version", True), ("version", 1.0),
                             ("units", "deg"), ("model", "rs"), ("start", "missing"),
                             ("camera_serial", "one two"), ("channel", "can"), ("unknown", None),
                             ("start", []), ("edges", None), ("poses", {})):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                self.load(**{field: value})
        for payload in (b"{}", b"\xff", b" " * (256*1024+1), b'{"a":1,"a":2}'):
            self.path.write_bytes(payload)
            with self.assertRaises(ValueError):
                load_plan(self.path)

    def test_random_choice_only_uses_outgoing_edges(self):
        plan = self.load()
        with self.assertRaises(TypeError):
            plan.poses["center"] = plan.poses["left"]
        rng = random.Random(42)
        name, transitions = plan.start, set()
        for _ in range(50):
            target, motion = plan.choose(name, plan.poses[name], rng)
            transitions.add((name, target))
            self.assertEqual(motion.name, "rehab")
            self.assertFalse(motion.gripper)
            self.assertEqual(motion.end[:6], plan.poses[target][:6])
            self.assertEqual(motion.seconds, 4)
            name = target
        self.assertEqual(transitions, {("center", "left"), ("left", "center"),
                                       ("center", "right"), ("right", "center")})

    def test_directed_cycle_does_not_infer_reverse_edge(self):
        edges = self.data["edges"]
        plan = self.load(edges=[edges[0], {"from": "left", "to": "right", "seconds": 3}, edges[3]])
        name, motion = plan.choose("left", plan.poses["left"], random)
        self.assertEqual((name, motion.seconds), ("right", 3))
        rng = Mock()
        rng.choice.return_value = plan.edges[2]
        with self.assertRaisesRegex(ValueError, "跨越"):
            plan.choose("left", plan.poses["left"], rng)
        name, motion = plan.towards_start("left", plan.poses["left"])
        self.assertEqual((name, motion.seconds), ("right", 3))

    def test_return_takes_one_registered_leg_of_fastest_path_and_keeps_actual_gripper(self):
        edges = self.data["edges"]
        edges[1]["seconds"] = 8
        edges.append({"from": "left", "to": "right", "seconds": 3})
        plan = self.load()
        observed = (.13, *plan.poses["left"][1:6], -.003)
        name, first = plan.towards_start("left", observed)
        self.assertEqual((name, first.seconds, first.start), ("right", 3, observed))
        self.assertEqual(first.end, (*plan.poses["right"][:6], -.003))
        with self.assertRaisesRegex(ValueError, "偏离登记值"):
            plan.towards_start("right", observed)
        name, last = plan.towards_start("right", first.end)
        self.assertEqual((name, last.seconds), ("center", 4))
        self.assertIsNone(plan.towards_start(name, last.end))
        edges[1]["seconds"] = 6
        plan = self.load()
        name, direct = plan.towards_start("left", observed)
        self.assertEqual((name, direct.seconds), ("center", 6))

    def test_return_validates_even_at_start_and_rejects_unverified_or_over_limit_moves(self):
        draft = load_plan(EXAMPLE, require_commissioned=False)
        for name in ("left", draft.start):
            with self.assertRaisesRegex(ValueError, "未验收"):
                draft.towards_start(name, draft.poses[name])
        self.data["poses"]["left"][0] = .20
        self.data["edges"][1]["seconds"] = 2
        plan = self.load()
        with self.assertRaisesRegex(ValueError, "偏离登记值"):
            plan.towards_start("center", plan.poses["left"])
        with self.assertRaisesRegex(ValueError, "平均速度"):
            plan.towards_start("left", [.21, *plan.poses["left"][1:]])

    def test_graph_must_be_connected_in_both_directions(self):
        edges = self.data["edges"]
        for index in range(len(edges)):
            with self.subTest(index=index), self.assertRaisesRegex(ValueError, "有向路径"):
                self.load(edges=edges[:index] + edges[index+1:])
        for update in ({"to": "center"}, {"from": "missing"}, {"to": []}, {"extra": 0}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                self.load(edges=[{**edges[0], **update}, *edges[1:]])
        with self.assertRaisesRegex(ValueError, "重复"):
            self.load(edges=edges + [edges[0]])

    def test_malformed_or_ambiguous_poses_and_gripper_changes(self):
        poses = self.data["poses"]
        for bad in ([0]*6, [0]*8, [None]*7, [True]*7, [10**400]*7, [math.inf]*7,
                    [0, 0, 0, 0, 0, 0, math.nan], [0, 0, 0, 0, 0, 0, -.51],
                    [0, 0, 0, 0, 0, 0, 5.01], [0, 0, 0, 0, 0, 0, .001],
                    [*poses["center"]], [2*TOLERANCE[0], *poses["center"][1:]]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.load(poses={**poses, "left": bad})
        for i in range(6):
            row = poses["left"].copy()
            row[i] = math.nextafter(LIMITS[i][1], math.inf)
            with self.subTest(i=i), self.assertRaisesRegex(ValueError, MOTORS[i]):
                self.load(poses={**poses, "left": row})

    def test_observed_gripper_is_kept_and_never_commanded(self):
        for grip in (-.5, 0, 5):
            poses = {name: [*q[:6], grip] for name, q in self.data["poses"].items()}
            plan = self.load(poses=poses)
            measured = [*plan.poses["center"]]
            measured[1] += .02
            measured[-1] += -.06 if grip >= 0 else .06
            _, motion = plan.choose("center", measured, random)
            self.assertEqual(motion.start, tuple(measured))
            self.assertEqual(motion.end[-1], measured[-1])
            self.assertFalse(motion.gripper)
            measured[-1] = grip + (-.001 if grip < 0 else .081)
            with self.assertRaises(ValueError):
                plan.check_pose("center", measured)

    def test_checked_start_rejects_offset_before_choosing(self):
        plan = self.load()
        rng = Mock()
        for bad in (None, plan.poses["left"], [0]*6, [math.nan]*7,
                    [TOLERANCE[0]+1e-10, *plan.poses["center"][1:]]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                plan.choose("center", bad, rng)
        rng.choice.assert_not_called()
        with self.assertRaises(ValueError):
            plan.check_pose("missing", plan.poses["center"])

    def test_nominal_and_actual_distance_and_speed(self):
        for distance, seconds, message in ((.30, 4, "位移"), (.20, 2, "平均速度")):
            data = deepcopy(self.data)
            data["poses"]["left"][0] = distance
            data["edges"][0]["seconds"] = seconds
            plan = self.load(**data)
            rng = Mock()
            rng.choice.return_value = plan.edges[0]
            with self.assertRaisesRegex(ValueError, message):
                plan.choose("center", [-.01, *plan.poses["center"][1:]], rng)
            rng.choice.assert_called_once()
            data["poses"]["left"][0] = math.nextafter(distance, math.inf)
            with self.assertRaisesRegex(ValueError, message):
                self.load(**data)
        for seconds in (None, True, 1, 2., 2.5, 31):
            self.data["edges"][0]["seconds"] = seconds
            with self.subTest(seconds=seconds), self.assertRaisesRegex(ValueError, "整秒"):
                self.load()
