from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from bayhack import calibration_live as live
from bayhack.rgbd import Camera, Frame


class LiveMonitorTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.closed = []
        self.camera = self.mock("RgbdCamera")
        self.frames = self.mock("LatestRgbdFrames")
        self.mock("time", SimpleNamespace(monotonic=lambda: self.now))
        self.source = self.camera.return_value.__enter__.return_value
        self.reader = self.frames.return_value.__enter__.return_value
        self.reader.read.return_value = None
        self.camera.return_value.__exit__.side_effect = lambda *_: self.closed.append("camera")
        self.frames.return_value.__exit__.side_effect = lambda *_: self.closed.append("reader")
        matrix = np.array([[480., 0, 64.], [0, 480., 48.], [0, 0, 1.]])
        self.source.camera = Camera(128, 96, matrix, np.zeros(5))
        self.texture = np.random.default_rng(42).integers(0, 256, (2, 19, 19, 1), dtype=np.uint8)
        self.seeds = ((40, 48), (80, 48))

    def mock(self, name, *args):
        p = patch.object(live, name, *args)
        self.addCleanup(p.stop)
        return p.start()

    def show(self, monitor, *, x=0, depth=.8, gap=.04, stamp=None):
        self.now += gap
        image = np.full((96, 128, 3), 110, np.uint8)
        for (u, v), texture in zip(self.seeds, self.texture):
            image[v-9:v+10, u+x-9:u+x+10] = texture
        meters = np.full((96, 128), depth, np.float32)
        current = Frame(image, meters, round(self.now * 1e6) if stamp is None else stamp, self.now, None)
        self.reader.read.return_value = current
        monitor.step()
        self.assertIs(monitor.frame, current)

    def test_select_tracks_current_frame_and_reselect_keeps_stream_live(self):
        with live.LiveMonitor(serial="usb-test") as monitor:
            self.camera.assert_called_once_with(ip=None, serial="usb-test")
            self.frames.assert_called_once_with(self.source.read)
            monitor.step()
            monitor.select(self.seeds)
            self.assertIsNone(monitor.frame)
            self.assertEqual(monitor.state, "select")
            self.show(monitor, x=20)
            self.show(monitor)
            monitor.select(self.seeds)
            self.assertEqual(monitor.state, "running")
            self.assertTrue(monitor.result.ok)
            self.show(monitor, x=3)
            np.testing.assert_allclose(monitor.result.tips, np.array(self.seeds) + [3, 0], atol=.25)
            np.testing.assert_allclose(monitor.result.points[:, 2], .8)
            monitor.reselect()
            self.assertIsNone(monitor.result)
            self.show(monitor)
            self.assertEqual(monitor.state, "select")
            self.assertFalse(monitor.finished)
        self.assertEqual(self.closed, ["reader", "camera"])

    def test_invalid_seeds_and_persistent_depth_loss_need_new_selections(self):
        with live.LiveMonitor() as monitor:
            self.show(monitor)
            monitor.select(self.seeds[:1])
            self.assertEqual(monitor.state, "select")
            self.assertIsNone(monitor.result)
            monitor.select(self.seeds)
            self.show(monitor, depth=0)
            self.assertEqual(monitor.state, "running")
            self.assertFalse(monitor.result.ok)
            self.assertIsNone(monitor.result.points)
            self.assertIn("深度", monitor.message)
            self.show(monitor)
            self.assertTrue(monitor.result.ok)
            self.show(monitor, depth=0)
            self.show(monitor, depth=0)
            self.assertIn("重新选点", monitor.message)
            self.assertEqual(monitor.state, "select")
            self.show(monitor)
            self.assertIsNone(monitor.result)
            monitor.select(self.seeds)
            self.assertTrue(monitor.result.ok)

    def test_device_and_host_gaps_require_reselection(self):
        with live.LiveMonitor() as monitor:
            self.show(monitor)
            monitor.select(self.seeds)
            self.show(monitor, gap=0, stamp=monitor.frame.device_us + 10_000)
            self.assertTrue(monitor.result.ok)
            self.show(monitor, stamp=monitor.frame.device_us)
            self.assertEqual(monitor.state, "select")
            monitor.select(self.seeds)
            self.show(monitor, gap=.25)
            self.assertEqual(monitor.state, "select")
            self.assertIsNone(monitor.result)

    def test_stale_frame_cannot_be_selected(self):
        with live.LiveMonitor() as monitor:
            self.show(monitor)
            self.now += .3
            monitor.select(self.seeds)
            self.assertIsNone(monitor.frame)
            self.assertIsNone(monitor.result)
            self.assertEqual(monitor.state, "select")

    def test_short_poll_timeout_then_stream_loss_and_recovery(self):
        with live.LiveMonitor() as monitor:
            self.show(monitor)
            monitor.select(self.seeds)
            previous = monitor.result
            self.reader.read.return_value = None
            self.now += .05
            monitor.step()
            self.assertIs(monitor.result, previous)
            self.now += .2
            monitor.step()
            self.assertEqual(monitor.state, "select")
            self.assertIsNone(monitor.frame)
            self.assertIsNone(monitor.result)
            self.show(monitor)
            monitor.select(self.seeds)
            self.assertTrue(monitor.result.ok)

    def test_timeout_closes_stream_and_cannot_restart_without_reopening(self):
        with live.LiveMonitor(ip="192.0.2.1") as monitor:
            self.camera.assert_called_once_with(ip="192.0.2.1", serial=None)
            self.now += 6.1
            monitor.step()
            self.assertTrue(monitor.finished)
            self.assertEqual(monitor.state, "error")
            self.assertIn("6 秒", monitor.message)
            self.assertEqual(self.closed, ["reader", "camera"])
            monitor.step()
            monitor.reselect()
            self.reader.read.assert_called_once()
            self.assertEqual(monitor.state, "error")
        self.assertEqual(self.closed, ["reader", "camera"])

    def test_camera_exception_clears_previous_result(self):
        with live.LiveMonitor() as monitor:
            self.show(monitor)
            monitor.select(self.seeds)
            self.reader.read.side_effect = RuntimeError("取流中断")
            monitor.step()
            self.assertTrue(monitor.finished)
            self.assertEqual(monitor.state, "error")
            self.assertIn("取流中断", monitor.message)
            self.assertIsNone(monitor.result)
            self.assertIsNone(monitor.frame)
        self.assertEqual(self.closed, ["reader", "camera"])

    def test_reader_start_failure_releases_camera(self):
        self.frames.return_value.__enter__.side_effect = RuntimeError("无法启动")
        with self.assertRaises(RuntimeError), live.LiveMonitor():
            self.fail("reader failed to start")
        self.assertEqual(self.closed, ["camera"])

    def test_interruption_stops_reader_before_camera(self):
        self.reader.read.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt), live.LiveMonitor() as monitor:
            monitor.step()
        self.assertEqual(self.closed, ["reader", "camera"])
