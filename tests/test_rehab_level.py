"""Game/peer protocol contract, including a real two-point WebSocket round trip."""
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from io import StringIO
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from bayhack import rehab, rehab_vision
from bayhack.arm_link import ArmLink
from bayhack.arm_peer import serve_peer
from bayhack.rehab_level import LevelSession
from bayhack.rehab_sensor import Sample
from bayhack.rehab_stop import StopInput, StopRequested
from bayhack.rehab_vision import Observation
from bayhack.rgbd import Camera, Frame

try:
    from websockets.sync.server import serve
except ImportError:
    serve = None


def command(action, **args):
    fields = dict(type="arm.command", seq=1, ts=time.time_ns() // 1_000_000, action=action)
    return {**fields, **args}


def start():
    return command("start_level", level_id=5, total_points=2)


def point(n):
    return command("next_point", point_id=n)


class LevelTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(redirect_stdout(StringIO()))
        self.link = Mock()
        self.session = LevelSession(self.link, start="A")
        self.link.drain.return_value = (1, [])
        self.assertTrue(self.session.poll("A", moving=False))

    def submit(self, *commands, origin="A", epoch=1, moving=False):
        self.link.drain.return_value = (epoch, commands)
        return self.session.poll(origin, moving=moving)

    def rejected(self, msg, reason):
        self.assertFalse(self.submit(msg))
        self.link.reply.assert_called_with(1, msg, False, reason)

    def test_strict_commands_no_motion_payload_or_unordered_targets(self):
        self.rejected(point(1), "no_level")
        self.rejected(command("restart_level"), "no_level")
        self.rejected(command("home"), "unknown_action")
        self.rejected(command("start_level", level_id=0, total_points=1), "invalid_level")
        self.rejected(command("start_level", level_id=1), "invalid_level")
        self.rejected({**start(), "total_points": True}, "invalid_level")
        self.rejected({**start(), "ts": 1}, "expired_or_clock_skew")
        self.rejected({**start(), "ts": start()["ts"] + 60000}, "expired_or_clock_skew")
        self.assertTrue(self.submit(start()))
        self.rejected(start(), "level_busy")
        self.rejected({**point(1), "level_id": 6}, "wrong_level")
        self.rejected({**point(1), "joints_target": {"J1": 90}}, "unsupported_fields")
        self.rejected({**point(1), "pose": [0]*6}, "unsupported_fields")
        for value in (0, -1, True, 1., "1", 2, 3):
            self.rejected(point(value), "unexpected_point")
        self.assertEqual(self.session.phase, "point")
        self.assertTrue(self.submit(point(1)))
        self.rejected(point(2), "point_busy")
        self.assertEqual(self.session.point, 1)

    def test_requires_verified_arrival_and_one_touch_per_id(self):
        self.submit(start(), point(1))
        self.assertEqual(self.session.phase, "clear")
        with self.assertRaises(ValueError):
            self.session.hit(510.)
        self.session.reached("B")
        self.assertEqual(self.session.phase, "align")
        self.assertTrue(self.session.hit(510.))
        with self.assertRaises(ValueError):
            self.session.hit(510.)
        self.link.touch.assert_called_once_with(1, 1, .510)
        self.rejected(point(1), "unexpected_point")
        self.submit(point(2), origin="B")
        self.session.reached("A")
        self.session.hit(300.)
        self.link.touch.assert_called_with(1, 2, .300)
        self.assertEqual(self.session.phase, "complete")
        self.rejected(point(3), "unexpected_point")
        self.submit(command("stop_level"))
        self.assertEqual(self.session.phase, "level")
        self.assertEqual(self.session.score, 2)

    def test_restart_discards_progress_and_waits_for_return_before_point_one(self):
        self.submit(start(), point(1))
        self.session.reached("B")
        self.session.hit(640.)
        self.rejected(command("restart_level", total_points=55), "invalid_restart")
        self.submit(command("restart_level"), point(1), origin="B")
        self.assertTrue(self.session.returning)
        self.assertEqual(self.session.score, 0)
        self.session.reached("C")
        self.assertTrue(self.session.returning)
        self.session.reached("A")
        self.assertFalse(self.session.returning)
        self.assertFalse(self.session.arrived)
        with self.assertRaises(ValueError):
            self.session.hit(640.)
        self.session.reached("C")
        self.session.hit(450.)
        self.link.touch.assert_called_with(1, 1, .450)

    def test_stop_supersedes_whole_batch_even_with_old_timestamp(self):
        self.submit(start(), point(1))
        self.session.reached("B")
        self.link.reply.reset_mock()
        self.submit(command("restart_level"), command("stop_level", ts=1), point(1), origin="B")
        calls = self.link.reply.call_args_list
        self.assertEqual([c.args[2] for c in calls], [False, True, False])
        self.assertEqual(calls[1].kwargs["status"], "accepted")
        self.assertIsNone(self.session.point)
        self.assertFalse(self.session.returning)
        self.assertEqual(self.session.phase, "level")
        self.assertTrue(self.submit(command("stop_level"), origin="B"))
        self.assertFalse(self.session.returning)

    def test_no_restart_while_moving_and_stop_aborts_instead_of_starting_return(self):
        self.submit(start(), point(1))
        self.assertFalse(self.submit(command("restart_level"), moving=True))
        self.link.reply.assert_called_with(1, self.link.drain.return_value[1][0], False, "moving")
        with self.assertRaises(StopRequested):
            self.submit(command("stop_level"), moving=True, origin="B")
        self.assertEqual(self.link.reply.call_args.kwargs["status"], "cancel_requested")
        self.assertFalse(self.session.returning)

    def test_reconnect_clears_previous_level_even_if_disconnection_was_brief(self):
        self.submit(start(), point(1))
        self.assertTrue(self.submit(epoch=2))
        self.assertIsNone(self.session.point)
        self.assertEqual(self.session.phase, "level")
        self.assertFalse(self.submit(point(1), epoch=2))
        self.assertTrue(self.submit(start(), point(1), epoch=2))
        with self.assertRaises(StopRequested):
            self.submit(epoch=None, moving=True)

    def test_failed_outgoing_frames_never_arm_or_score(self):
        self.link.reply.return_value = False
        self.submit(start(), point(1))
        self.assertEqual(self.session.phase, "offline")
        self.link.reply.return_value = True
        self.submit(start(), point(1), epoch=2)
        self.session.reached("B")
        self.link.touch.return_value = False
        self.assertFalse(self.session.hit(400.))
        self.assertEqual(self.session.score, 0)
        self.assertEqual(self.session.phase, "offline")

    def test_disconnect_restart_or_stop_revokes_an_existing_next_click(self):
        for epoch, commands in ((None, []), (2, [start()]), (1, [command("restart_level")]),
                                (1, [command("stop_level")])):
            with self.subTest(epoch=epoch, commands=commands):
                game = rehab.Game(Mock(), Mock(), StopInput(), NS(start="A"), link=self.link)
                self.link.drain.return_value = (1, [start(), point(1)])
                game._commands()
                game.phase, game.pending, game.confirmed = "ready", object(), True
                self.link.drain.return_value = (epoch, commands)
                game._commands()
                self.assertFalse(game.confirmed)
                self.assertIsNone(game.pending)
                self.assertNotEqual(game.phase, "ready")


class MirrorTests(unittest.TestCase):
    def test_exact_fresh_positions_are_sent_but_remote_commands_cannot_drive(self):
        with ExitStack() as stack:
            use = stack.enter_context
            use(redirect_stdout(StringIO()))
            use(redirect_stderr(StringIO()))
            camera = use(patch.object(rehab, "gemini"))
            arm = use(patch.object(rehab, "RehabArm"))
            controller = use(patch.object(rehab, "Driver"))
            session = use(patch("bayhack.arm_link.ArmLink"))
            listener = use(patch.object(rehab, "listen"))
            listener.return_value.__enter__.return_value = StopInput()
            client = session.return_value.__enter__.return_value
            driver = controller.return_value.__enter__.return_value
            driver.identity.return_value = "can2"
            ticks = [1] * 7
            q = (.05, .6, .7, .07, -.5, .2, -.01)
            driver.feedback_stamps.side_effect = lambda: tuple(ticks)
            driver.state.return_value = NS(positions=q, state="TRAJ_RUNNING")
            commands = [start(), point(1), command("restart_level"), command("stop_level")]
            client.drain.side_effect = [(4, commands), (4, []), (4, []), StopRequested("停止")]

            def wait(ready, timeout, failure, monitor):
                ticks[0] += 1
                monitor()
                self.assertFalse(ready())
                ticks[1:] = [2]*6
                monitor()
                self.assertTrue(ready())

            driver.wait.side_effect = wait
            url = "ws://localhost:8000/ws/arm"
            self.assertEqual(rehab.main(["--mirror", "can2", "--ws-url", url,
                                         "--device-id", "demo", "--state-hz", "30"]), 0)
            session.assert_called_once_with(url, device="demo", firmware="bayhack-v0", hz=30)
            client.state.assert_called_once_with(q, True)
            self.assertEqual([call.args for call in client.reply.call_args_list],
                             [(4, cmd, False, "monitor_only") for cmd in commands])
            driver.execute.assert_not_called()
            arm.assert_not_called()
            camera.assert_not_called()

    def test_no_silent_fallback_to_live_or_game(self):
        with patch.object(rehab, "Driver") as driver, patch.object(rehab, "gemini") as camera, \
                redirect_stderr(StringIO()):
            self.assertEqual(rehab.main(["--mirror", "can2"]), 1)
            self.assertEqual(rehab.main(["--mirror", "can2", "--ws-url", "ws://pc", "--plan", "f"]), 1)
            with self.assertRaises(SystemExit):
                rehab.main(["--mirror", "can2", "--execute"])
            driver.assert_not_called()
            camera.assert_not_called()


@unittest.skipUnless(serve, "install websockets==15.0.1 for loopback tests")
class GameLoopbackTests(unittest.TestCase):
    def test_center_hits_with_and_without_depth_pc_controls_progression_no_fake_arm_state(self):
        # A synthetic camera feeds real palm centering and dwell, without a gripper.
        # Both WebSocket endpoints, their threads, wire messages and ACKs are real.
        log = StringIO()
        with ExitStack() as stack:
            use = stack.enter_context
            use(redirect_stdout(log))
            use(redirect_stderr(log))
            peer = use(serve_peer(port=0, points=2))
            link = use(ArmLink(f"ws://127.0.0.1:{peer.socket.getsockname()[1]}/ws/arm"))
            stream, view = Mock(), Mock()
            view.poll.return_value = None
            self.clock = 1.
            clock = NS(monotonic=lambda: self.clock)
            use(patch.object(rehab, "time", clock))
            use(patch.object(rehab_vision, "time", clock))
            game = rehab.Game(stream, view, StopInput(), link=link)
            camera = Camera(320, 240, np.array([[500., 0, 160.], [0, 500., 120.], [0, 0, 1.]]),
                            np.zeros(5))
            bgr = np.zeros((240, 320, 3), np.uint8)
            depth = np.full((240, 320), .45, np.float32)
            landmarks = [NS(x=x/319, y=y/239) for x, y in
                         [(160, 184), *((160, 120),)*4, (124, 104), *((160, 120),)*3,
                          (148, 104), *((160, 120),)*3, (172, 104), *((160, 120),)*3,
                          (196, 104), *((160, 120),)*3]]
            tracker = rehab_vision.PalmTracker()

            def tick(hand=False):
                self.clock += .1
                z = None if hand and game.level.point == 2 else depth
                frame = Frame(bgr, z, int(self.clock*1e6), self.clock, None)
                obs = tracker.observe(camera, frame, [landmarks] if hand else [])
                stream.read.return_value = ([Sample(frame, obs, int(hand))], False)
                game.poll()

            def until(check):
                deadline = time.monotonic() + 4
                while not check():
                    self.assertLess(time.monotonic(), deadline, log.getvalue())
                    tick()
                    time.sleep(.005)

            for number in (1, 2):
                until(lambda: game.phase == "align")
                self.assertEqual(game.level.point, number)
                for _ in range(10):
                    tick(True)
                self.assertEqual(game.score, number)
                self.assertFalse(game.confirmed)
            until(lambda: game.phase == "level" and "已收到结束确认" in log.getvalue())
            self.assertEqual(game.score, 2)
            self.assertIn("命中 1/2，手到相机 0.450 m", log.getvalue())
            self.assertIn("命中 2/2\n", log.getvalue())
            self.assertEqual(log.getvalue().count("手到相机"), 1)
            self.assertNotIn("J1–J6", log.getvalue())
