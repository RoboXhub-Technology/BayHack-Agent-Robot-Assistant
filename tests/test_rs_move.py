"""Exercise terminal input and real planning with no ROS, CAN or physical arm."""
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from bayhack import rs_move
from bayhack.can_diag import Adapter
from bayhack.rs import ENABLED_CODES, State


START = (.11, .35, .55, .09, -.03, .04, -.473)
HELD = State(START, (0.,)*7, ENABLED_CODES, True, True, "mit", "IDLE", ())
WRIST = ["--deg", "=", "=", "=", "=", "=", "8"]


class SingleMoveCliTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        self.out = use(redirect_stdout(StringIO()))
        self.err = use(redirect_stderr(StringIO()))
        self.input = use(patch("builtins.input"))
        self.latch = Path(use(TemporaryDirectory())) / "test.inhibit"
        use(patch.object(rs_move.guard, "LATCH", self.latch))
        self.check_channel = use(patch.object(rs_move.guard, "check_channel"))
        use(patch.object(rs_move.guard, "stationary", return_value=HELD))
        self.lock = use(patch.object(rs_move, "operator_lock"))
        self.reader = use(patch.object(rs_move, "Driver")).return_value.__enter__.return_value
        self.adapter = Adapter("can2", "1-2.1", "8", 11)
        self.can_sample = use(patch.object(rs_move, "can_sample", return_value=(self.adapter, None)))
        self.plan = use(patch.object(rs_move, "plan_move", wraps=rs_move.plan_move))
        self.confirm = use(patch.object(rs_move, "confirm"))
        self.executor = use(patch.object(rs_move, "_SingleMoveArm"))
        arm = self.executor.return_value.__enter__.return_value
        arm.departure = START
        self.move = arm.move
        self.move.side_effect = lambda motion: replace(HELD, positions=motion.end)

    def check_preview(self, args):
        self.assertEqual(rs_move.main(args), 0, self.err.getvalue())
        self.assertIn("gripper_end", self.out.getvalue())
        self.assertIn("未发令", self.out.getvalue())
        self.lock.assert_not_called()
        self.can_sample.assert_not_called()
        self.confirm.assert_not_called()
        self.executor.assert_not_called()
        self.reader.execute.assert_not_called()
        self.assertFalse(self.latch.exists())
        self.plan.assert_called_once()
        return self.plan.call_args.args

    def test_degree_preview_holds_other_joints_at_full_measured_precision(self):
        start, target, seconds = self.check_preview(WRIST)
        self.input.assert_not_called()
        self.assertEqual(self.check_channel.call_args.args[1], "can2")
        self.assertEqual(start, START)
        self.assertEqual(seconds, 4)
        self.assertEqual(tuple(target[:5]), START[:5])
        self.assertAlmostEqual(target[5], math.radians(8))

    def test_explicit_radians_are_absolute_and_do_not_change_units(self):
        args = ["--rad", "-0.03", ".36", ".56", ".11", "-.04", ".15", "--seconds", "3"]
        _, target, seconds = self.check_preview(args)
        self.assertEqual(tuple(target), (-.03, .36, .56, .11, -.04, .15))
        self.assertEqual(seconds, 3)
        self.input.assert_not_called()

    def test_interactive_row_is_in_degrees_and_read_once(self):
        self.input.return_value = "= = = = = -5"
        _, target, _ = self.check_preview([])
        self.input.assert_called_once()
        self.assertEqual(tuple(target[:5]), START[:5])
        self.assertAlmostEqual(target[5], math.radians(-5))
        self.assertIn("尚未检查路径", self.out.getvalue())

    def test_interactive_ranges_round_inwards_and_include_duration_and_urdf_limits(self):
        q = (0., 0., 3.14, 1.57, -1.57, 0., -.001)
        ranges = rs_move._ranges(q, 2)
        self.assertIn("J1 [-11.4, 11.4]", ranges)
        self.assertIn("J2 [0.0, 11.4]", ranges)
        self.assertIn("J3 [168.5, 179.9]", ranges)
        self.assertIn("J5 [-89.9, -78.5]", ranges)
        self.assertIn("J6 [-17.1, 17.1]", rs_move._ranges(q, 30))

    def test_argparse_rejects_mixed_units_partial_rows_and_a_seventh_target(self):
        for args in (WRIST + ["--rad", *WRIST[1:]], WRIST[:-1], [*WRIST, "0"]):
            with self.subTest(args=args):
                with self.assertRaises(SystemExit) as exc:
                    rs_move.main([*args, "--execute"])
                self.assertEqual(exc.exception.code, 2)
        self.check_channel.assert_not_called()
        self.plan.assert_not_called()
        self.confirm.assert_not_called()
        self.executor.assert_not_called()

    def test_out_of_bounds_duration_stops_before_reading_the_arm(self):
        for seconds in ("1", "31"):
            self.assertEqual(rs_move.main([*WRIST, "--execute", "--seconds", seconds]), 1)
        self.check_channel.assert_not_called()
        self.confirm.assert_not_called()
        self.executor.assert_not_called()

    def test_invalid_input_never_reaches_confirmation_or_motion(self):
        for row in ("", "1 2 3", "= = = = = 8 0", "= = = = = nan", "= = = = = inf",
                    "= = = = = +", "= = = = = 400", "= = = = = =", "= = = = = 90"):
            with self.subTest(row=row):
                self.input.return_value = row
                self.assertEqual(rs_move.main(["--execute"]), 1, self.err.getvalue())
        self.confirm.assert_not_called()
        self.executor.assert_not_called()
        self.assertFalse(self.latch.exists())

    def test_declined_confirmation_sends_nothing(self):
        self.confirm.side_effect = ValueError("未确认")
        self.assertEqual(rs_move.main([*WRIST, "--execute"]), 1)
        self.confirm.assert_called_once()
        self.executor.assert_not_called()
        self.assertFalse(self.latch.exists())

    def test_existing_lock_cannot_be_ignored_or_replaced(self):
        self.latch.write_text("prior fault", encoding="utf-8")
        self.assertEqual(rs_move.main([*WRIST, "--execute"]), 1)
        self.confirm.assert_not_called()
        self.executor.assert_not_called()
        self.assertEqual(self.latch.read_text(encoding="utf-8"), "prior fault")

    def test_lock_during_interactive_entry_prevents_confirmation(self):
        def lock_while_typing(*args):
            self.latch.write_text("new fault", encoding="utf-8")
            return "= = = = = 8"

        self.input.side_effect = lock_while_typing
        self.assertEqual(rs_move.main(["--execute"]), 1)
        self.confirm.assert_not_called()
        self.executor.assert_not_called()
        self.assertEqual(self.latch.read_text(encoding="utf-8"), "new fault")

    def test_interrupting_confirmation_sends_nothing(self):
        self.confirm.side_effect = KeyboardInterrupt
        self.assertEqual(rs_move.main([*WRIST, "--execute"]), 130)
        self.executor.assert_not_called()

    def test_execute_confirms_exact_motion_and_submits_once(self):
        def verify_prompt(motion, channel):
            self.move.assert_not_called()
            self.assertEqual(channel, "can2")
            self.assertEqual(motion.start, START)
            self.assertEqual(motion.end[:5], START[:5])
            self.assertAlmostEqual(motion.end[5], math.radians(8))
            self.assertEqual(motion.end[6], START[6])
            self.assertFalse(motion.gripper)

        self.confirm.side_effect = verify_prompt
        self.assertEqual(rs_move.main(["--execute", *WRIST]), 0, self.err.getvalue())
        self.lock.assert_called_once()
        self.confirm.assert_called_once()
        self.can_sample.assert_called_once_with("can2")
        self.assertEqual(self.executor.call_args.args[3], self.adapter)
        self.move.assert_called_once_with(self.confirm.call_args.args[0])
        self.reader.execute.assert_not_called()
        self.assertFalse(self.latch.exists())
        self.assertIn("IDLE", self.out.getvalue())
        self.assertIn("J6 +5.708°", self.out.getvalue())

    def test_motion_failure_is_not_retried(self):
        self.move.side_effect = ValueError("动作结果未确认")
        self.assertEqual(rs_move.main(["--execute", *WRIST]), 1)
        self.confirm.assert_called_once()
        self.move.assert_called_once()
        self.assertIn("动作结果未确认", self.err.getvalue())
