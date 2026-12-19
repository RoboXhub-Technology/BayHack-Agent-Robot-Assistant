"""Use synthetic RGB-D and a local detector stub, including both capture threads."""
from contextlib import ExitStack, contextmanager, redirect_stdout
from dataclasses import replace
from io import StringIO
from pathlib import Path
import sys
from threading import Event
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, Mock, patch

import cv2
import numpy as np

from bayhack import rehab_sensor as sensor
from bayhack.rgbd import Camera, Frame


MODEL = Path(__file__)
SERIAL = "G336-01"


class SensorTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        use(redirect_stdout(StringIO()))
        self.order = []
        self.image = np.full((90, 160, 3), (10, 20, 30), np.uint8)
        cv2.circle(self.image, (80, 45), 6, (5, 230, 15), -1)
        self.capture = NS(device_name="Orbbec Gemini 336L", profile={"serial": SERIAL},
                          camera=Camera(160, 90, np.eye(3), np.zeros(5)), read=Mock())
        self.slot = use(patch.object(sensor, "capture_slot", side_effect=lambda: self.resource("slot")))
        self.device = use(patch.object(sensor, "RgbdCamera",
                                       side_effect=lambda serial, preview: self.resource("camera")))
        self.detector = MagicMock()
        self.detector.__enter__.return_value = self.detector
        self.detector.detect_for_video.return_value = NS(hand_landmarks=[])
        self.vision = NS(HandLandmarkerOptions=Mock(side_effect=NS), RunningMode=NS(VIDEO="video"),
                         HandLandmarker=NS(create_from_options=Mock(return_value=self.detector)))
        options = Mock(side_effect=NS, Delegate=NS(CPU="cpu"))
        use(patch.dict(sys.modules, {
            "mediapipe": NS(Image=NS, ImageFormat=NS(SRGB="srgb")),
            "mediapipe.tasks.python": NS(BaseOptions=options, vision=self.vision),
        }))

    @contextmanager
    def resource(self, name):
        self.order.append("open " + name)
        try:
            yield self.capture
        finally:
            self.order.append("close " + name)

    def frame(self, stamp=1000, image=None, epoch=None):
        bgr = self.image if image is None else image
        return Frame(bgr, np.full(bgr.shape[:2], .5, np.float32), stamp, time.monotonic(), epoch)

    def collect(self, stream, stamps):
        # A deterministic frame source permits repeated or out-of-order PTS.
        def frames():
            for stamp in stamps:
                yield self.frame(stamp) if isinstance(stamp, int) else stamp
            stream.stop.set()
            yield None
        with patch.object(sensor, "LatestRgbdFrames") as source:
            source.return_value.__enter__.return_value.read.side_effect = frames()
            stream.collect(self.capture, MODEL)
            source.return_value.__exit__.assert_called_once()

    def test_device_model_and_serial_checked_before_worker_start(self):
        sensor.check_device("Orbbec GEMINI-336L", SERIAL, None)
        for name, actual, expected in (("Femto Mega", SERIAL, SERIAL), ("Gemini 336", SERIAL, SERIAL),
                                       ("Gemini 336LX", SERIAL, SERIAL), ("XXXGemini336L", SERIAL, SERIAL),
                                       ("Gemini 336L", "", None), ("Gemini 336L", SERIAL, "G336-02")):
            with self.subTest(name=name, actual=actual), patch.object(sensor, "Thread") as thread:
                self.capture.device_name = name
                self.capture.profile["serial"] = actual
                with self.assertRaisesRegex(ValueError, "相机型号或序列号"), sensor.gemini(MODEL, expected):
                    self.fail()
                thread.assert_not_called()
                self.assertEqual(self.order[-2:], ["close camera", "close slot"])

    def test_missing_model_never_opens_camera(self):
        with self.assertRaisesRegex(ValueError, "缺少手部模型"), sensor.gemini(MODEL.parent, SERIAL):
            self.fail()
        self.slot.assert_not_called()
        self.device.assert_not_called()

    def test_age_checks_monotonic_and_optional_hardware_host_timestamp(self):
        for epoch, fresh in ((None, True), (99.9, True), (100.3, False), (99.7, False)):
            with self.subTest(epoch=epoch), patch.object(sensor, "time", time=lambda: 100.):
                sample = sensor.Sample(self.frame(epoch=epoch), sensor.Observation(), 0)
                now = sample.frame.received_at
                self.assertEqual(sample.fresh(now+.1), fresh)
                self.assertFalse(sample.fresh(now-.001))
                self.assertFalse(sample.fresh(now+.16))

    def test_real_capture_threads_release_detector_camera_and_slot_on_interrupt(self):
        observed, idle = Event(), Event()
        first = True

        def read():
            nonlocal first
            if first:
                first = False
                return self.frame(33000, np.full((540, 960, 3), (10, 20, 30), np.uint8))
            idle.wait(.005)
            return None

        def detect(image, stamp):
            observed.set()
            return NS(hand_landmarks=[[], []])

        self.capture.read.side_effect = read
        self.detector.detect_for_video.side_effect = detect
        with self.assertRaises(KeyboardInterrupt), sensor.gemini(MODEL, SERIAL) as stream:
            self.assertTrue(observed.wait(3.))
            raise KeyboardInterrupt
        self.device.assert_called_once_with(serial=SERIAL, preview=True)
        self.assertTrue(stream.stop.is_set())
        self.assertEqual(self.order, ["open slot", "open camera", "close camera", "close slot"])
        self.detector.__exit__.assert_called_once()
        options = self.vision.HandLandmarker.create_from_options.call_args.args[0]
        self.assertEqual((options.num_hands, options.running_mode), (2, "video"))
        image, stamp = self.detector.detect_for_video.call_args.args
        self.assertEqual((stamp, image.data.shape), (33, (450, 800, 3)))
        np.testing.assert_array_equal(image.data[0, 0], [30, 20, 10])
        samples, overflow = stream.read()
        self.assertFalse(overflow)
        self.assertEqual(len(samples), 1)
        self.assertEqual((samples[0].hands, samples[0].frame.bgr.shape), (2, (540, 960, 3)))

    def test_deduplicates_millisecond_timestamps_and_signals_overrun_once(self):
        stream = sensor.Stream()
        self.collect(stream, [None, 1000, 1999, 900, 2000, 3000, 4000, 5000, 6000])
        samples, overflow = stream.read()
        self.assertTrue(overflow)
        self.assertEqual([s.frame.device_us for s in samples], [2000, 3000, 4000, 5000, 6000])
        self.assertEqual(self.detector.detect_for_video.call_count, 6)
        self.assertEqual(stream.read(), ([], False))

    def test_preview_fallback_and_empty_depth_cannot_count_as_clear_frames(self):
        stream = sensor.Stream()
        color_only = replace(self.frame(1000), depth_m=None)
        empty = replace(self.frame(2000), depth_m=np.zeros((90, 160), np.float32))
        invalid = replace(self.frame(3000), depth_m=np.full((90, 160), np.nan, np.float32))
        self.collect(stream, [color_only, empty, invalid, 4000])
        samples, overflow = stream.read()
        self.assertFalse(overflow)
        self.assertEqual([s.frame.device_us for s in samples], [4000])
        self.detector.detect_for_video.assert_called_once()

    def test_reselect_discards_pending_and_in_flight_observations(self):
        stream = sensor.Stream()
        previous = stream.tracker
        sample = sensor.Sample(self.frame(), sensor.Observation(), 0)

        def detect(image, stamp):
            if stamp == 2:
                stream.select(sample, (80, 45))
            return NS(hand_landmarks=[])

        self.detector.detect_for_video.side_effect = detect
        self.collect(stream, [1000, 2000, 3000])
        self.assertIsNot(previous, stream.tracker)
        samples, overflow = stream.read()
        self.assertFalse(overflow)
        self.assertEqual([s.frame.device_us for s in samples], [3000])
        self.assertEqual(samples[0].observation.tip, (80, 45))

    def test_worker_failure_is_sticky_and_preempts_queued_samples(self):
        stream = sensor.Stream()
        self.detector.detect_for_video.side_effect = [NS(hand_landmarks=[]), OSError("detector offline")]
        self.collect(stream, [1000, 2000])
        self.detector.__exit__.assert_called_once()
        for _ in range(2):
            with self.assertRaisesRegex(RuntimeError, "detector offline") as error:
                stream.read()
            self.assertIsInstance(error.exception.__cause__, OSError)

    def test_rgbd_source_failure_reaches_consumer_after_context_cleanup(self):
        failed = Event()

        def read():
            failed.set()
            raise RuntimeError("RGB-D disconnected")

        self.capture.read.side_effect = read
        with sensor.gemini(MODEL, SERIAL) as stream:
            self.assertTrue(failed.wait(2.))
            self.assertTrue(self._wait_for_error(stream))
        with self.assertRaisesRegex(RuntimeError, "RGB-D disconnected"):
            stream.read()
        self.assertEqual(self.order[-2:], ["close camera", "close slot"])

    @staticmethod
    def _wait_for_error(stream):
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            try:
                stream.read()
            except RuntimeError:
                return True
            stream.stop.wait(.005)
        return False

    def test_unconfirmed_worker_shutdown_cannot_report_success(self):
        with patch.object(sensor, "Thread") as thread:
            thread.return_value.is_alive.return_value = True
            with self.assertRaisesRegex(ValueError, "未确认相机线程退出"), sensor.gemini(MODEL, SERIAL) as stream:
                pass
            thread.return_value.join.assert_called_once_with(timeout=4)
        self.assertTrue(stream.stop.is_set())
        self.assertEqual(self.order[-2:], ["close camera", "close slot"])
