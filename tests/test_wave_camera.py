"""Offline tests for single-hand timing, display and camera-worker lifetime."""
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bayhack import wave_camera as wave


MODEL = Path(__file__)
LEFT = [(t, .32) for t in (100, 220, 340, 450)]
CROSS = [(510, .41), (570, .50), (630, .59)]
RIGHT = [(t, .68) for t in (700, 820, 940, 1050)]
SWEEP = LEFT + CROSS + RIGHT


def packet(stamp, x=.32, y=.5):
    # The detector runs on unmirrored color. Express test paths in screen space.
    palm = None if x is None else [1 - x, y, None]
    return {"ms": stamp, "hand_ms": stamp, "width": 640, "height": 360,
            "bgr": object(), "palm": palm}


def trace(rows):
    cue = wave.Sweep(0)
    for row in rows:
        cue.update(packet(*row), row[0])
    return cue


class SweepTests(unittest.TestCase):
    def test_requires_four_distinct_observations_and_350_ms_on_each_target(self):
        cue = trace([(100, .32), (275, .32), (450, .32)])
        self.assertEqual(cue.phase, "left")
        self.assertLess(cue.progress, 1)
        cue.update(packet(450), 470)
        self.assertEqual(cue.phase, "left")
        cue.update(packet(451), 471)
        self.assertEqual(cue.phase, "right")
        self.assertAlmostEqual(cue.palm[0], .32)
        self.assertEqual(cue.progress, 0)
        cue = trace(SWEEP[:-1] + [(1049, .68)])
        self.assertFalse(cue.matched(1049))
        cue.update(packet(1050, .68), 1050)
        self.assertTrue(cue.matched(1050))
        self.assertTrue(cue.matched(1050 + wave.MAX_AGE_MS))
        self.assertFalse(cue.matched(1051 + wave.MAX_AGE_MS))
        self.assertFalse(cue.matched(1049))

    def test_wrong_order_skipped_middle_and_abrupt_jump_cannot_match(self):
        # .45 -> .55 skips the middle band without a large displacement.
        skipped = [(510, .45), (590, .55)]
        for rows in (RIGHT, LEFT + skipped + RIGHT, LEFT + [(520, .50)] + RIGHT):
            with self.subTest(rows=rows):
                cue = trace(rows)
                self.assertFalse(cue.matched(rows[-1][0]))
        self.assertEqual(trace(LEFT + [(520, .50)]).phase, "left")

    def test_target_distance_in_pixels_and_dwell_restarts_on_leave(self):
        cue = trace(LEFT[:-1] + [(410, .41), (450, .32)])
        self.assertEqual(cue.phase, "left")  # .09 * 640 > .15 * 360
        self.assertEqual(cue.progress, 0)
        cue = trace([(t, x, .64) for t, x in LEFT])
        self.assertEqual(cue.phase, "right")  # .14 * 360 < .15 * 360

    def test_bad_or_missing_detection_revokes_a_pending_match(self):
        for bad in (packet(1080, None), packet(1080, 1.01), packet(1080, .68, float("nan")),
                    packet(1081, .68), packet(900, .68), {**packet(1080), "hand_ms": None}):
            with self.subTest(packet=bad):
                cue = trace(SWEEP)
                cue.update(bad, 1080)
                self.assertFalse(cue.matched(1080))
                self.assertEqual(cue.phase, "left")
                self.assertIsNone(cue.palm)
        cue = wave.Sweep(100)
        cue.update(packet(100), 103)
        self.assertIsNone(cue.palm)
        cue.update(packet(140), 141)
        with self.assertRaisesRegex(ValueError, "倒退"):
            cue.update(packet(130), 142)

    def test_long_gap_or_total_crossing_timeout_discards_first_target(self):
        self.assertEqual(trace(LEFT + [(630, .41)]).phase, "right")
        self.assertEqual(trace(LEFT + [(631, .41)]).phase, "left")
        cue = trace(LEFT + [(510, .41)] + [(t, .5) for t in range(550, 3451, 100)])
        self.assertEqual(cue.phase, "right")
        cue.update(packet(3451, .5), 3451)
        self.assertEqual(cue.phase, "left")


class CameraTests(unittest.TestCase):
    def setUp(self):
        self.now = 0
        clock = patch.object(wave, "time", SimpleNamespace(monotonic=lambda: self.now / 1000))
        clock.start()
        self.addCleanup(clock.stop)
        self.camera = wave.Camera()
        self.view = Mock()

    def start(self, deadline=3.):
        self.camera.packet = packet(self.now)
        self.camera.begin(deadline)

    def test_no_packet_stale_or_future_video_and_shutdown(self):
        self.assertFalse(self.camera.ready())
        with self.assertRaises(ValueError):
            self.camera.begin(3.)
        self.camera.packet = packet(1)
        for now in (0, 602):
            self.now = now
            with self.assertRaisesRegex(ValueError, "相机画面"):
                self.camera.ready()
        self.now = 601
        self.assertTrue(self.camera.ready())
        self.camera.stop.set()
        with self.assertRaises(ValueError):
            self.camera.ready()

    def test_collection_processes_all_hands_without_ui_and_revokes_lost_cue(self):
        self.start()
        closed = []

        def stream():
            try:
                for t, x in SWEEP:
                    self.now = t
                    yield packet(t, x)
                self.camera.require_match()
                self.now = 1100
                yield packet(self.now, None)
                with self.assertRaises(ValueError):
                    self.camera.require_match()
                self.camera.stop.set()
                yield packet(1200)
            finally:
                closed.append(True)

        self.camera.collect(stream())
        self.assertIsNone(self.camera.error)
        self.assertEqual(self.camera.packet["ms"], 1100)
        self.assertEqual(closed, [True])

    def test_worker_stream_end_source_error_and_timestamp_error_reach_caller(self):
        def broken():
            yield packet(100)
            raise RuntimeError("detector offline")

        for stream, reason in ((broken(), "detector offline"), ((p for p in ()), "流意外结束"),
                               ((packet(t) for t in (120, 110)), "倒退")):
            with self.subTest(reason=reason):
                self.camera = wave.Camera()
                self.now = 0
                self.start()
                self.now = 130
                self.camera.collect(stream)
                with self.assertRaisesRegex(ValueError, reason):
                    self.camera.ready()
                with self.assertRaisesRegex(ValueError, reason):
                    self.camera.require_match()

    def test_view_refresh_rate_does_not_extend_hand_freshness_or_timeout(self):
        self.start()
        self.camera.cue = trace(SWEEP)
        self.camera.packet = packet(1050, .68)
        self.now = 1050
        self.assertTrue(self.camera.display(self.view, live=True))
        call = self.view.show.call_args
        self.assertIs(call.args[0], self.camera.packet["bgr"])
        self.assertEqual(call.kwargs["phase"], "right")
        self.assertAlmostEqual(call.kwargs["palm"][0], .68)
        self.assertEqual(call.kwargs["progress"], 1.)
        self.assertAlmostEqual(call.kwargs["remaining"], 1.95)
        self.camera.require_match()
        self.now += 10
        self.assertTrue(self.camera.display(self.view, live=True))
        self.view.show.assert_called_once()
        self.now = 1201
        self.assertFalse(self.camera.display(self.view, live=True))
        self.assertIsNone(self.view.show.call_args.kwargs["palm"])
        self.assertEqual(self.view.show.call_args.kwargs["progress"], 0)
        with self.assertRaises(ValueError):
            self.camera.require_match()

    def test_confirmation_expiry_blocks_match_but_motion_has_own_countdown(self):
        self.start(deadline=1.05)
        self.now = 1050
        self.camera.packet = packet(self.now, .68)
        self.camera.cue = trace(SWEEP)
        with self.assertRaisesRegex(ValueError, "超时"):
            self.camera.require_match()
        with self.assertRaisesRegex(ValueError, "超时"):
            self.camera.display(self.view, live=True)
        self.camera.display(self.view, live=True, moving_until=3.05)
        self.assertEqual(self.view.show.call_args.kwargs["phase"], "moving")
        self.assertAlmostEqual(self.view.show.call_args.kwargs["remaining"], 2.)
        self.now = 1651
        with self.assertRaisesRegex(ValueError, "相机画面"):
            self.camera.display(self.view, live=True, moving_until=3.05)

    def test_wrist_display_uses_only_current_live_motion_feedback_and_does_not_trigger(self):
        self.start()
        for live, until, angles, expected in (
                (False, 3., (1., 6.88), None),
                (True, None, (1., 6.88), None),
                (True, 3., (1., 6.88), (1., 6.88)),
                (True, 3., (3.22, 6.88), (3.22, 6.88)),
                (True, 3., None, None)):
            self.now += 40
            with self.subTest(live=live, until=until, angles=angles):
                matched = self.camera.display(self.view, live=live, moving_until=until, wrist_deg=angles)
                self.assertFalse(matched)
                self.assertEqual(self.view.show.call_args.kwargs.get("wrist_deg"), expected)

    def test_new_start_clears_previous_match_and_abort_propagates_outside_lock(self):
        self.start()
        self.now = 1050
        self.camera.cue = trace(SWEEP)
        self.start()
        with self.assertRaises(ValueError):
            self.camera.require_match()

        def interrupt(*_, **kwargs):
            self.assertFalse(self.camera.lock.locked())
            self.assertEqual(kwargs["phase"], "left")
            self.assertFalse(kwargs["live"])
            raise KeyboardInterrupt

        self.view.show.side_effect = interrupt
        with self.assertRaises(KeyboardInterrupt):
            self.camera.display(self.view, live=False)


class CameraContextTests(unittest.TestCase):
    def setUp(self):
        self.order = []
        slot = patch.object(wave, "capture_slot", self.slot)
        slot.start()
        self.addCleanup(slot.stop)

    @contextmanager
    def slot(self):
        self.order.append("acquired")
        try:
            yield
        finally:
            self.order.append("released")

    def test_normal_exit_and_interrupt_stop_worker_before_slot_release(self):
        def source(model, stop, **kwargs):
            self.order.append("started")
            try:
                yield packet(wave._ms())
                stop.wait(3)
            finally:
                self.order.append("stopped")

        for abort in (False, True):
            self.order.clear()
            with self.subTest(abort=abort), patch.object(wave, "camera_packets", side_effect=source) as packets:
                try:
                    with wave.wave_camera(MODEL, "USB-01", None) as camera:
                        packets.assert_called_once_with(MODEL, camera.stop, serial="USB-01", ip=None,
                                                        color_only=True, local_view=True)
                        self.assertTrue(camera.ready())
                        if abort:
                            raise KeyboardInterrupt
                except KeyboardInterrupt:
                    if not abort:
                        raise
                else:
                    self.assertFalse(abort)
                self.assertTrue(camera.stop.is_set())
                self.assertEqual(self.order, ["acquired", "started", "stopped", "released"])

    def test_startup_error_releases_slot(self):
        with patch.object(wave, "camera_packets", return_value=(p for p in ())):
            with self.assertRaisesRegex(ValueError, "流意外结束"):
                with wave.wave_camera(MODEL, None, "192.0.2.1"):
                    self.fail()
        self.assertEqual(self.order, ["acquired", "released"])

    def test_startup_timeout_and_stuck_worker_are_reported(self):
        with patch.object(wave, "camera_packets") as packets, patch.object(wave, "Thread") as thread, \
                patch.object(wave, "time") as clock:
            thread.return_value.is_alive.return_value = False
            clock.monotonic.side_effect = [0., 20.]
            with self.assertRaisesRegex(ValueError, "启动超时"):
                with wave.wave_camera(MODEL, None, None):
                    self.fail()
            self.assertTrue(packets.call_args.args[1].is_set())
            thread.return_value.join.assert_called_once_with(timeout=4)
            thread.return_value.is_alive.return_value = True
            clock.monotonic.side_effect = [0.]
            with patch.object(wave.Camera, "ready", return_value=True):
                with self.assertRaisesRegex(RuntimeError, "线程退出"):
                    with wave.wave_camera(MODEL, None, None):
                        pass
        self.assertEqual(self.order, ["acquired", "released"] * 2)
