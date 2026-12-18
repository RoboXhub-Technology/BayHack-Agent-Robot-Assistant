import contextlib
from dataclasses import replace
import io
import json
from unittest import TestCase
from unittest.mock import Mock, patch

from bayhack.rs import LIMITS, MOTORS, State, main
from bayhack.rs_demo import RUN_CODES, plan_demo, run_demo


START = (0.0, 1.0, 1.2, 0.0, 0.0, 0.0, 2.1)


class DemoPlanningTests(TestCase):
    def test_wrist_only_changes_joint6(self):
        motion = plan_demo("wrist", START)
        self.assertEqual(motion.start, START)
        self.assertEqual(motion.end[:5], START[:5])
        self.assertEqual(motion.end[6], START[6])
        self.assertAlmostEqual(motion.end[5] - START[5], 0.12)
        self.assertEqual(motion.seconds, 4)

    def test_gripper_opens_or_steps_inward_near_limit(self):
        for start, direction in [(START, 1), ((*START[:6], LIMITS[6][1]), -1)]:
            with self.subTest(start=start):
                motion = plan_demo("gripper", start)
                self.assertEqual(motion.end[:6], start[:6])
                self.assertAlmostEqual(motion.end[6] - start[6], direction * 0.30)
                self.assertEqual(motion.name, "open_gripper" if direction > 0 else "close_gripper")
                self.assertTrue(motion.gripper)

    def test_wrist_steps_away_from_upper_limit(self):
        start = (*START[:5], LIMITS[5][1], START[6])
        self.assertAlmostEqual(plan_demo("wrist", start).end[5], start[5] - 0.12)
        with self.assertRaises(ValueError):
            plan_demo("wrist", (*START[:5], LIMITS[5][1] + 0.1, START[6]))


class DemoExecutionTests(TestCase):
    def setUp(self):
        guard = patch("bayhack.rs_guard.inhibited", return_value=False)
        guard.start()
        self.addCleanup(guard.stop)
        self.state = State(START, (0.0,) * len(MOTORS), RUN_CODES, True, True, "mit", "IDLE", ())
        self.reader = Mock()
        self.reader.identity.return_value = "can2"
        self.reader.state.return_value = self.state
        self.reader.fresh_settled.return_value = self.state
        self.executor = Mock()
        self.executor.execute.return_value = {"verified": True}

    def test_default_is_read_only(self):
        wrist_reference = replace(self.state, positions=(*START[:6], -0.45),
                                  velocities=(0.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0))
        self.reader.state.return_value = wrist_reference
        output = io.StringIO()
        with patch("bayhack.rs_demo.Driver", return_value=contextlib.nullcontext(self.reader)), \
                patch("bayhack.rs_demo.confirm") as confirm, patch("bayhack.rs_demo.operator_lock") as lock, \
                contextlib.redirect_stdout(output):
            self.assertEqual(main(["demo", "wrist"]), 0)
        result = json.loads(output.getvalue())
        self.assertEqual(result["mode"], "preview")
        self.assertEqual(result["start_rad"], list(wrist_reference.positions))
        self.assertEqual(result["end_rad"][-1], -0.45)
        self.assertFalse(result["stationary_now"])
        self.reader.fresh_settled.assert_not_called()
        self.reader.execute.assert_not_called()
        confirm.assert_not_called()
        lock.assert_not_called()

    def test_confirms_exact_target_then_reconnects_to_execute_once(self):
        connections = [contextlib.nullcontext(self.reader), contextlib.nullcontext(self.executor)]
        with patch("bayhack.rs_demo.Driver", side_effect=connections) as driver, \
                patch("bayhack.rs_demo.confirm") as confirm, \
                patch("bayhack.rs_demo.operator_lock", return_value=contextlib.nullcontext()):
            def no_motion_before_confirmation(*_):
                driver.assert_called_once()
                self.executor.execute.assert_not_called()
            confirm.side_effect = no_motion_before_confirmation
            result = run_demo("gripper", "can2", execute=True)
        self.assertTrue(result["verified"])
        self.assertEqual(driver.call_count, 2)
        motion, channel = confirm.call_args.args
        self.executor.execute.assert_called_once_with(channel, RUN_CODES, motion, verify_motion=True)

    def test_wrong_channel_or_missing_running_status_stops_before_confirmation(self):
        with patch("bayhack.rs_demo.Driver", return_value=contextlib.nullcontext(self.reader)), \
                patch("bayhack.rs_demo.confirm") as confirm, \
                patch("bayhack.rs_demo.operator_lock", return_value=contextlib.nullcontext()):
            with self.assertRaisesRegex(ValueError, "核对 --channel"):
                run_demo("wrist", "can3", execute=True)
            self.reader.state.return_value = State(START, (0.0,) * len(MOTORS), (0,) * len(MOTORS),
                                                   True, True, "mit", "IDLE", ())
            with self.assertRaisesRegex(ValueError, "状态码"):
                run_demo("gripper", "can2", execute=True)
            confirm.assert_not_called()
            self.reader.execute.assert_not_called()

    def test_operator_decline_sends_nothing(self):
        with patch("bayhack.rs_demo.Driver", return_value=contextlib.nullcontext(self.reader)) as driver, \
                patch("bayhack.rs_demo.confirm", side_effect=ValueError("未确认")), \
                patch("bayhack.rs_demo.operator_lock", return_value=contextlib.nullcontext()):
            with self.assertRaisesRegex(ValueError, "未确认"):
                run_demo("wrist", "can2", execute=True)
        driver.assert_called_once()
        self.reader.execute.assert_not_called()

    def test_gripper_outside_limits_cannot_enter_confirmation(self):
        self.reader.state.return_value = replace(self.state, positions=(*START[:6], -0.45))
        with patch("bayhack.rs_demo.Driver", return_value=contextlib.nullcontext(self.reader)), \
                patch("bayhack.rs_demo.confirm") as confirm, \
                patch("bayhack.rs_demo.operator_lock", return_value=contextlib.nullcontext()):
            for execute in (False, True):
                with self.subTest(execute=execute), self.assertRaisesRegex(ValueError, "核对夹爪零位"):
                    run_demo("gripper", "can2", execute=execute)
        confirm.assert_not_called()
        self.reader.execute.assert_not_called()
