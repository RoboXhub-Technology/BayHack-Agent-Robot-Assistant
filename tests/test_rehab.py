"""Game transitions on time-stamped observations, without a camera or a ROS master."""
from contextlib import ExitStack, redirect_stdout, redirect_stderr
from dataclasses import replace
from io import StringIO
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from bayhack import rehab
from bayhack.rehab_sensor import Sample
from bayhack.rehab_stop import StopInput, StopRequested
from bayhack.rehab_vision import Observation


DRAFT = Path(__file__).resolve().parents[1] / "examples/rehab-route.draft.json"


class GameTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        use(redirect_stdout(StringIO()))
        self.errors = use(redirect_stderr(StringIO()))
        self.now = 1.
        use(patch.object(rehab, "time", monotonic=lambda: self.now, sleep=self.advance))
        self.view = Mock()
        self.view.poll.return_value = None
        self.stream = Mock()
        self.stream.read.return_value = ([], False)
        self.stop = StopInput()
        self.game = rehab.Game(self.stream, self.view, self.stop)

    def advance(self, seconds):
        self.now += seconds

    def frame(self, hands=0, *, hit=False, tip=True, age=0., stamp=None, overflow=False, dt=.10):
        self.advance(dt)
        frame = NS(device_us=stamp if stamp is not None else int(self.now*1e6),
                   received_at=self.now-age, host_epoch_s=None)
        obs = Observation((20, 40) if tip else None, distance_mm=5. if hit else None,
                          circle=() if hit else None, hit=hit)
        self.stream.read.return_value = ([Sample(frame, obs, hands)], overflow)
        self.game.poll()

    def ready(self):
        self.game.plan = Mock()
        self.game.phase = "clear"
        self.game.pending = object()
        self.view.poll.return_value = ("next", None)
        for _ in range(6):
            self.frame()
            self.assertFalse(self.game.confirmed)
        for _ in range(2):
            self.frame()
        self.assertEqual(self.game.phase, "ready")
        self.assertTrue(self.game.confirmed)

    def test_select_click_must_be_followed_by_a_new_tracked_frame(self):
        self.view.poll.return_value = ("select", (20, 40))
        self.frame(tip=False)
        self.stream.select.assert_called_once_with(self.game.sample, (20, 40))
        self.assertEqual(self.game.phase, "select")
        self.frame()
        self.assertEqual(self.game.phase, "align")
        self.stream.select.assert_called_once()
        self.frame(tip=False)
        self.assertEqual(self.game.phase, "select")
        self.assertEqual(self.game.resume, "align")

    def test_one_point_per_dwell_and_rearm_after_withdrawal_without_robot(self):
        for _ in range(4):
            self.frame(1, hit=True)
        self.assertEqual(self.game.score, 0)
        self.frame(1, hit=True)
        self.assertEqual(self.game.score, 1)
        for _ in range(15):
            self.frame(1, hit=True)
        self.assertEqual(self.game.phase, "clear")
        self.assertEqual(self.game.score, 1)
        for _ in range(8):
            self.frame()
        self.assertEqual(self.game.phase, "align")
        for _ in range(5):
            self.frame(1, hit=True)
        self.assertEqual(self.game.score, 2)
        self.assertFalse(self.game.confirmed)

    def test_dwell_resets_on_any_unconfirmed_observation(self):
        for changes in (dict(hands=2), dict(hit=False), dict(tip=False), dict(stamp=10),
                        dict(age=.12), dict(age=.16), dict(dt=.19), dict(overflow=True)):
            with self.subTest(changes=changes):
                self.game = rehab.Game(self.stream, self.view, self.stop)
                for _ in range(4):
                    self.frame(1, hit=True)
                self.frame(**{"hands": 1, "hit": True, **changes})
                self.frame(1, hit=True)
                self.assertEqual(self.game.score, 0)

    def test_clearance_expires_on_early_hand_camera_or_tip_loss(self):
        for changes in (dict(hands=1), dict(age=.17), dict(tip=False),
                        dict(stamp=1), dict(overflow=True)):
            with self.subTest(changes=changes):
                self.game = rehab.Game(self.stream, self.view, self.stop)
                self.ready()
                self.frame(**changes)
                self.assertFalse(self.game.confirmed)
                self.assertNotEqual(self.game.phase, "ready")
                self.assertNotEqual(self.view.show.call_args.args[1], "ready")
                self.view.poll.return_value = None
                for _ in range(8):
                    self.frame()
                self.assertEqual(self.game.phase, "ready")
                self.assertFalse(self.game.confirmed)

    def test_live_clearance_alone_never_confirms(self):
        self.game.plan = Mock()
        self.game.phase = "clear"
        self.game.pending = object()
        for _ in range(20):
            self.frame()
        self.assertEqual(self.game.phase, "ready")
        self.assertFalse(self.game.confirmed)

    def test_in_transit_faults_and_slow_gui_are_caught_before_returning(self):
        for changes in (dict(hands=1), dict(tip=False), dict(age=.2), dict(overflow=True)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.game = rehab.Game(self.stream, self.view, self.stop)
                self.game.phase = "moving"
                self.frame(**changes)
        self.game = rehab.Game(self.stream, self.view, self.stop)
        self.game.phase = "moving"
        self.view.poll.side_effect = lambda: self.advance(.2)
        with self.assertRaisesRegex(ValueError, "画面过期"):
            self.frame()

    def test_inference_finishing_after_arrival_does_not_count_an_in_transit_hit(self):
        self.game.arrived = self.now
        self.game.phase = "align"
        with self.assertRaisesRegex(ValueError, "出现手部"):
            self.frame(1, hit=True, age=.13)
        self.assertEqual(self.game.score, 0)

    def test_no_recent_images_revoke_next_and_abort_after_two_seconds(self):
        self.ready()
        self.stream.read.return_value = ([], False)
        self.advance(.16)
        self.game.poll()
        self.assertFalse(self.game.confirmed)
        self.assertEqual(self.game.phase, "clear")
        self.advance(2.)
        with self.assertRaisesRegex(ValueError, "两秒"):
            self.game.poll()

    def test_stop_before_selection_or_during_ui_wins_over_pending_events(self):
        self.stop.receive(NS(data="停止"))
        with self.assertRaises(StopRequested):
            self.game.run(None)
        self.stream.read.assert_not_called()
        self.game.signal = StopInput()
        self.view.poll.side_effect = lambda: self.game.signal.receive(NS(data="停止"))
        with self.assertRaises(StopRequested):
            self.frame()

    def test_cli_camera_owns_ros_but_never_opens_driver_or_latch(self):
        with patch.object(rehab, "Driver") as driver, patch.object(rehab, "GameView"), \
                patch.object(rehab, "listen") as listen, patch.object(rehab, "gemini") as camera, \
                patch.object(rehab, "require_unlocked") as unlock, \
                patch.object(rehab.Game, "run", side_effect=StopRequested("停止")):
            self.assertEqual(rehab.main(["--orbbec-serial", "SN1"]), 0)
            driver.assert_not_called()
            unlock.assert_not_called()
            listen.assert_called_once_with(own_ros=True)
            camera.assert_called_once_with(rehab.MODEL, "SN1")

    def test_missing_draft_or_conflicting_plan_fails_before_driver(self):
        with patch.object(rehab, "Driver") as driver, patch.object(rehab, "gemini") as camera:
            for args in (["--execute"], ["--plan", str(DRAFT)], ["--execute", "--plan", str(DRAFT)]):
                self.assertEqual(rehab.main(args), 1)
            with patch.object(rehab, "load_plan", return_value=NS(camera_serial="x")):
                self.assertEqual(rehab.main(["--execute", "--plan", "file", "--orbbec-serial", "y"]), 1)
            driver.assert_not_called()
            camera.assert_not_called()

    def test_voice_stop_with_incomplete_movement_returns_nonzero(self):
        with patch.object(rehab, "run", side_effect=StopRequested("停止")), \
                patch.object(rehab, "inhibited", return_value=True):
            self.assertEqual(rehab.main(["--execute", "--plan", "file"]), 1)
            self.assertIn("已锁定", self.errors.getvalue())

    def test_explicit_resume_only_from_matching_registered_point_with_no_approach(self):
        plan = replace(rehab.load_plan(DRAFT, require_commissioned=False), commissioned=True)
        with patch.object(rehab, "load_plan", return_value=plan), patch.object(rehab, "operator_lock"), \
                patch.object(rehab, "require_unlocked"), patch.object(rehab, "Driver") as driver, \
                patch.object(rehab, "listen") as listen, patch.object(rehab, "gemini") as camera, \
                patch.object(rehab, "GameView"), patch.object(rehab.Game, "run", autospec=True) as game:
            args = ["--execute", "--plan", "file"]
            self.assertEqual(rehab.main([*args, "--resume-at", "missing"]), 1)
            driver.assert_not_called()
            device = driver.return_value.__enter__.return_value
            device.state.return_value.positions = plan.poses["left"]
            self.assertEqual(rehab.main(args), 1)
            camera.assert_not_called()
            self.assertEqual(rehab.main([*args, "--resume-at", "left"]), 0)
            listen.assert_called_once_with(own_ros=False)
            self.assertEqual(game.call_args.args[0].name, "left")
            device.execute.assert_not_called()
