"""Exercise the autonomous scoring and camera dispatch conditions without hardware."""
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from io import StringIO
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from bayhack import rehab
from bayhack.rehab_sensor import Sample
from bayhack.rehab_stop import StopInput, StopRequested
from bayhack.rehab_vision import Observation, PRESETS
from bayhack.rgbd import Frame


class AutonomousGameTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(redirect_stdout(StringIO()))
        self.now = 1.
        clock = SimpleNamespace(monotonic=lambda: self.now, time=lambda: self.now, sleep=self.advance)
        stack.enter_context(patch.object(rehab, "time", clock))
        self.image = np.zeros((48, 64, 3), np.uint8)
        self.depth = np.full((48, 64), .42, np.float32)
        self.stream, self.view = Mock(), Mock()
        self.view.poll.return_value = None
        self.stream.read.return_value = ([], False)
        self.game = rehab.Game(self.stream, self.view, StopInput(), scoring=PRESETS["instant"],
                               autonomous_channel="can2")

    def advance(self, seconds):
        self.now += seconds

    def sample(self, *, hands=0, person=True, paired=True, age=0.):
        self.advance(.125)
        stamp = self.now - age
        frame = Frame(self.image, self.depth if paired else None, round(stamp*1e6), stamp, None)
        self.stream.preview.return_value = frame
        hit = hands == 1
        observation = Observation(palm=(31.5, 23.5) if hit else None, distance_px=0. if hit else None, valid=True)
        return Sample(frame, observation, hands, person_visible=person)

    def frame(self, **kw):
        self.stream.read.return_value = ([self.sample(**kw)], False)
        self.game.poll()

    def test_scored_transition_requires_three_fresh_hand_free_seconds(self):
        self.game.phase = "align"
        self.frame(hands=1)
        self.assertEqual(self.game.score, 1)
        for invalid in ({"hands": 1}, {"hands": 2}, {"paired": False}, {"age": 1.}):
            for _ in range(11):
                self.frame(person=False)
            self.frame(**invalid)
            self.assertEqual(self.game.phase, "clear", invalid)
            self.assertEqual(self.game.score, 1)
            self.assertIsNone(self.game.since)
        self.frame(person=False)
        self.stream.read.return_value = ([], False)
        self.advance(rehab.AUTONOMOUS_RESULT_AGE_S + .01)
        self.game.poll()
        self.assertIsNone(self.game.since)
        for _ in range(24):
            self.frame(person=False)
            self.assertEqual(self.game.phase, "clear")
        self.frame(person=False)
        self.assertEqual(self.game.phase, "auto_ready")
        self.frame(hands=1)
        self.assertEqual(self.game.phase, "clear")

    def test_hand_return_at_send_revokes_dispatch_even_if_the_latest_frame_is_clear(self):
        self.game.phase = "preparing"
        self.game.score = 1
        self.game.awaiting_send = True
        self.stream.read.return_value = ([self.sample(hands=1), self.sample(person=False)], False)
        with self.assertRaisesRegex(ValueError, "发令前"):
            self.game.check_motion_scene()
        self.assertTrue(self.game.awaiting_send)

    def test_single_hand_in_transit_aborts_but_old_frames_cannot_score(self):
        self.game.phase = "preparing"
        self.game.score = 1
        self.game.awaiting_send = True
        self.stream.read.return_value = ([self.sample(person=False)], False)
        self.game.check_motion_scene()
        self.assertFalse(self.game.awaiting_send)
        self.frame(person=False)
        with self.assertRaisesRegex(ValueError, "出现手部"):
            self.frame(hands=1)
        self.game.arrived = self.now
        self.game.phase = "align"
        self.frame(hands=1, age=.16)
        self.assertEqual(self.game.score, 0)  # Captured before verified arrival.

    def test_fold_and_initial_target_precede_scoring_then_each_point_authorizes_one_move(self):
        sent = []
        candidate_clear_frames = []
        rearm_frames = []
        score_frames = 0
        fold_attempts = 0

        def sense():
            nonlocal score_frames
            if self.game.phase == "align":
                if len(sent) >= 3:
                    raise StopRequested("done")
                score_frames += 1
                return [self.sample(hands=1)], False
            if self.game.phase in ("clear", "auto_ready"):
                if self.game.phase == "clear":
                    candidate_clear_frames.append(self.now)
                return [self.sample(person=False)], False
            if self.game.phase == "rearm":
                sample = self.sample()
                rearm_frames.append(sample.frame.received_at)
                return [sample], False
            return [self.sample(person=False)], False

        def move(kind):
            nonlocal fold_attempts
            self.assertGreaterEqual(len(candidate_clear_frames), 4)
            seconds = rehab.AUTONOMOUS_WITHDRAWAL_S if self.game.score else rehab.CLEAR_S
            self.assertGreaterEqual(candidate_clear_frames[-1]-candidate_clear_frames[0], seconds)
            candidate_clear_frames.clear()
            if kind == "fold":
                fold_attempts += 1
                if fold_attempts == 1:
                    with patch.object(self.stream, "read", return_value=([], False)):
                        self.advance(.32)
                        self.game.check_motion_scene()
            self.game.check_motion_scene()
            sent.append((kind, self.game.score))
            # Drain a transit observation after the wrist view changes.
            self.stream.read.side_effect = None
            self.frame(person=False)
            self.game._action_finished()
            if kind == "random" and self.game.score == 0:
                self.frame(hands=1)
                self.assertEqual(self.game.score, 0)
            self.stream.read.side_effect = sense

        self.stream.read.side_effect = sense
        arm = SimpleNamespace(hold=self.game.poll, fold=lambda: move("fold"), move_random=lambda: move("random"))
        with self.assertRaisesRegex(StopRequested, "done"):
            self.game.play_autonomous(arm)
        self.assertEqual(sent, [("fold", 0), ("random", 0), ("random", 1)])
        self.assertEqual(fold_attempts, 2)
        self.assertEqual(score_frames, 1)
        self.assertGreaterEqual(rearm_frames[-1]-rearm_frames[0], rehab.CLEAR_S)

    def test_autonomous_cli_stays_distinct_from_existing_modes(self):
        with patch.object(rehab, "run") as run, redirect_stderr(StringIO()):
            self.assertEqual(rehab.main(["--autonomous"]), 0)
            self.assertTrue(run.call_args.args[0].autonomous)
            self.assertEqual(run.call_args.args[0].channel, "can2")
            self.assertEqual(rehab.main(["--autonomous", "--channel", "can7"]), 0)
            self.assertEqual(run.call_args.args[0].channel, "can7")
            for args in (["--channel", "can2"], ["--autonomous", "--channel", "bad"],
                         ["--autonomous", "--execute"], ["--autonomous", "--ws-url", "ws://localhost"]):
                with self.subTest(args=args), self.assertRaises(SystemExit) as exc:
                    rehab.main(args)
                self.assertEqual(exc.exception.code, 2)
            self.assertEqual(run.call_count, 2)
