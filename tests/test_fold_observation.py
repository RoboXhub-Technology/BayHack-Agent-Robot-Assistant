"""Passive folded feedback, including negative values and first-leg direction."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bayhack import fold_observation as obs
from bayhack.calibration_plan import EXAMPLE
from bayhack.calibration_session import load_plan
from bayhack.rs import ENABLED_CODES, State
from bayhack.sequence_draft import build_draft
from bayhack.sequence_plan import validate_route


ZERO = (0.,)*7
BASE = State(ZERO, ZERO, ENABLED_CODES, True, True, "mit", "IDLE", ())


class FoldObservationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        plan = load_plan(EXAMPLE.with_name("b601-virtual-teach-24.json"), 18)
        cls.route = validate_route(build_draft(plan, 18, "can2", "Test-01", official_fold=True,
                                               from_fold=True), "can2")

    def setUp(self):
        self.driver = Mock()
        self.driver.identity.return_value = "can2"
        self.now = 0
        self.current = BASE
        self.stamps = (1_000_000_000,)*7
        self.driver.state.side_effect = lambda: self.current
        self.driver.feedback_stamps.side_effect = lambda: self.stamps

    def tearDown(self):
        self.driver.execute.assert_not_called()
        self.driver.check_actions.assert_not_called()
        self.driver.node.create_client.assert_not_called()

    def observe(self, updates, *, registered=True, seconds=1):
        def wait(ready, timeout, failure):
            self.assertEqual(timeout, seconds+2)
            for self.now, self.current, self.stamps in updates:
                if ready():
                    return
            raise ValueError(failure)
        self.driver.wait.side_effect = wait
        with patch.object(obs, "time", SimpleNamespace(monotonic=lambda: self.now)):
            return obs.observe_fold(self.driver, "can2", seconds, self.route if registered else None)

    @staticmethod
    def rows(states):
        for i, state in enumerate(states):
            yield i/10, state, (1_000_000_000 + i*100_000_000,)*7

    def test_constant_offset_and_first_leg_reversal_are_distinct_from_motion(self):
        state = replace(BASE, positions=(.008437, .001917, .024929, -.114669, -.000767, -.000383, -.045637))
        report = self.observe(self.rows([state]*11))
        self.assertFalse(report["motion_authorized"])
        self.assertTrue(report["position_window_still_at_end"])
        axes = report["axes"]
        self.assertEqual([k for k, s in axes.items() if s["outside_fold_count"]], ["joint3", "joint4", "gripper"])
        self.assertAlmostEqual(axes["joint4"]["first_target_rad"], -.07978648)
        self.assertEqual(axes["joint4"]["reverse_count"], 11)
        self.assertEqual(axes["joint4"]["span_rad"], 0.)
        self.assertEqual(axes["joint3"]["reverse_count"], 0)
        self.assertEqual(axes["gripper"]["median_rad"], -.045637)
        self.assertEqual(axes["gripper"]["outside_joint_limits_count"], 11)
        self.assertEqual(axes["gripper"]["within_seeed_zero_goal_count"], 11)
        output = obs.format_observation(report)
        self.assertIn("反向", output)
        self.assertIn("无法单独评估此时的速度", output)
        self.assertIn("不能代替 preflight", output)

    def test_observe_both_sides_without_reinterpreting_the_motion_gate(self):
        openings = [-.12, -.046, -.001, 0., .08, .11999, .12, .13116, .08, .08, .08]
        states = [replace(BASE, positions=(*ZERO[:6], q)) for q in openings]
        report = self.observe(self.rows(states), registered=False)
        grip = report["axes"]["gripper"]
        self.assertEqual(grip["count"], 11)
        self.assertAlmostEqual(grip["span_rad"], .25116)
        self.assertTrue(grip["span_exceeded"])
        self.assertEqual(grip["outside_fold_count"], 6)
        self.assertEqual(grip["within_seeed_zero_goal_count"], 8)
        self.assertFalse(report["position_window_still_at_end"])
        self.assertIn("未比较首段方向", obs.format_observation(report))

    def test_each_motor_stamp_counted_once_including_an_intermediate_spike(self):
        updates = list(self.rows([BASE]*11))
        previous = updates[0][2]
        spike = replace(BASE, positions=(.01, -.0001, *ZERO[2:]), velocities=(-.4, *ZERO[1:]))
        updates[1:1] = [(.01, BASE, previous), (.02, spike, (1_020_000_000,)*2+previous[2:])]
        report = self.observe(updates)
        axes = report["axes"]
        self.assertEqual(axes["joint1"]["count"], 12)
        self.assertEqual(axes["joint2"]["outside_joint_limits_count"], 1)
        self.assertEqual(axes["joint3"]["count"], 11)
        self.assertEqual(axes["joint1"]["outside_fold_count"], 1)
        self.assertEqual(axes["joint1"]["peak_abs_velocity_rad_s"], .4)
        self.assertEqual(axes["joint1"]["velocity_over_limit_count"], 1)
        self.assertEqual(report["home_feedback"]["fresh_groups"], 10)
        self.assertTrue(axes["joint1"]["span_exceeded"])
        self.assertTrue(report["position_window_still_at_end"])

    def test_joint_counts_separate_gripper_and_speed_on_the_same_group(self):
        closed = replace(BASE, positions=(*ZERO[:6], -.00115))
        fast = (0., -.050001, *ZERO[2:])
        limit = (.05, -.05, *ZERO[2:])
        # The first four snapshots are still building the position window.
        states = [BASE]*4 + [closed, replace(closed, velocities=fast), replace(BASE, velocities=fast),
                             replace(BASE, velocities=limit), closed, replace(closed, velocities=fast), BASE]
        report = self.observe(self.rows(states))
        h = report["home_feedback"]
        self.assertEqual(h["speed_limit_rad_s"], .05)
        self.assertEqual((h["fresh_groups"], h["position_still_groups"]), (10, 7))
        self.assertEqual([h[k] for k in ("gripper_only", "speed_only", "both", "neither")], [2, 1, 2, 2])
        self.assertEqual(h["in_bounds_still_groups"], 0)
        self.assertEqual(report["axes"]["joint1"]["velocity_over_limit_count"], 0)
        self.assertEqual(report["axes"]["joint2"]["velocity_over_limit_count"], 3)
        self.assertIn("两者同组出现 2 组", obs.format_observation(report))
        self.assertFalse(report["motion_authorized"])

    def test_multiple_fast_motors_count_once_per_group_after_an_in_bounds_window(self):
        # J3 and J4 are within their joint limits, but outside the unfolded route's start tolerance.
        state = replace(BASE, positions=(0., 0., .024929, -.113518, 0., 0., .08),
                        velocities=(.05, -.10, 0., 0., 0., -.05, .050001))
        report = self.observe(self.rows([state]*11), registered=False)
        h = report["home_feedback"]
        self.assertEqual(h["speed_only"], 7)
        self.assertEqual(h["in_bounds_still_groups"], 6)
        self.assertEqual(h["speed_over_in_bounds_groups"], 6)
        self.assertEqual(list(h["speed_over_in_bounds_by_motor"].values()), [0, 6, 0, 0, 0, 0, 6])
        self.assertEqual(report["axes"]["joint4"]["outside_fold_count"], 11)
        self.assertIn("joint2 6，gripper 6", obs.format_observation(report))
        self.assertFalse(report["motion_authorized"])

    def test_partial_out_of_bounds_update_breaks_the_window_without_adding_a_group(self):
        for axis in (1, 6):
            with self.subTest(axis=axis):
                self.now = 0
                updates = list(self.rows([BASE]*11))
                stamps = list(updates[5][2])
                stamps[axis] += 50_000_000
                positions = list(ZERO)
                positions[axis] = -.00115
                partial = replace(BASE, positions=tuple(positions))
                updates[6:6] = [(.55, partial, tuple(stamps)), (.56, partial, tuple(stamps))]
                report = self.observe(updates)
                h = report["home_feedback"]
                self.assertEqual(h["fresh_groups"], 10)
                self.assertEqual(h["neither"], 7)
                # Only t=.5 and t=1.0 have a full, uninterrupted in-range window.
                self.assertEqual(h["in_bounds_still_groups"], 2)
                self.assertEqual(h["speed_over_in_bounds_groups"], 0)
                self.assertEqual(sum(a["outside_joint_limits_count"] for a in report["axes"].values()), 1)

    def test_no_still_groups_never_implies_all_checks_passed(self):
        states = [replace(BASE, positions=(.02*(i % 2), *ZERO[1:])) for i in range(11)]
        report = self.observe(self.rows(states))
        h = report["home_feedback"]
        self.assertEqual(h["position_still_groups"], 0)
        self.assertEqual(h["neither"], 0)
        self.assertEqual(h["in_bounds_still_groups"], 0)
        self.assertIn("其中位置稳定 0 组", obs.format_observation(report))
        self.assertFalse(report["motion_authorized"])

    def test_individual_callbacks_require_all_motors_to_refresh_after_a_gripper_violation(self):
        closed = replace(BASE, positions=(*ZERO[:6], -.00115))
        updates = list(self.rows([closed]*6))
        stamps = list(updates[-1][2])
        for i in range(6, 11):
            for axis in range(7):
                stamps[axis] += 100_000_000
                state = closed if i == 6 and axis < 6 else BASE
                updates.append((i/10, state, tuple(stamps)))
        # At .6 only the gripper is new since the last invalid snapshot. Seven
        # fresh readings arrive at .7, leaving just .3 s in the observation.
        h = self.observe(updates)["home_feedback"]
        self.assertEqual(h["fresh_groups"], 10)
        self.assertEqual(h["gripper_only"], 2)
        self.assertEqual(h["neither"], 5)
        self.assertEqual(h["in_bounds_still_groups"], 0)

    def test_stale_missing_or_reversed_stamps_never_create_a_complete_report(self):
        initial = (1_000_000_000,)*7
        for stamps, reason in ((initial, "未持续更新"), ((900_000_000,)*7, "倒退"),
                               ((1_400_000_000,)*7, "中断"), (initial[:6], "时间戳")):
            with self.subTest(stamps=stamps), self.assertRaisesRegex(ValueError, reason):
                self.now = 0
                self.observe([(0., BASE, initial), (1., BASE, stamps)])
        self.driver.state.side_effect = ValueError("joint1 反馈过期")
        with self.assertRaisesRegex(ValueError, "反馈过期"):
            self.observe(self.rows([BASE]*11))

    def test_health_faults_are_not_tolerated_by_observation(self):
        for changes in (dict(errors=("fault",)), dict(enabled=False), dict(active=False),
                        dict(codes=(0,)*7), dict(mode="posvel"), dict(state="TRAJ_RUNNING"),
                        dict(positions=(float("nan"),)*7), dict(velocities=(float("inf"),)*7)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.observe(self.rows([BASE, replace(BASE, **changes)] + [BASE]*11))

    def test_observation_checks_controller_identity_and_source(self):
        self.driver.identity.return_value = "can0"
        with self.assertRaisesRegex(ValueError, "通道"):
            self.observe(self.rows([BASE]*11))
        self.driver.state.assert_not_called()
        self.driver.identity.return_value = "can2"
        self.driver.check_sources.side_effect = ValueError("来源不唯一")
        with self.assertRaisesRegex(ValueError, "来源不唯一"):
            self.observe(self.rows([BASE]*11))
