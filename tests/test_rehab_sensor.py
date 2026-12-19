"""Use synthetic RGB-D and a local detector stub, including both capture threads."""
from contextlib import ExitStack, contextmanager, redirect_stdout
from dataclasses import replace
from io import StringIO
from pathlib import Path
from queue import Empty, Queue
import sys
from threading import Event
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, Mock, call, patch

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

    def collect(self, stream, stamps, *, pose_model=None):
        # A deterministic frame source permits repeated or out-of-order PTS.
        def frames():
            for stamp in stamps:
                yield self.frame(stamp) if isinstance(stamp, int) else stamp
            stream.stop.set()
            yield None
        with patch.object(sensor, "LatestRgbdFrames") as source:
            self.capture.read.side_effect = frames()
            # Run the real SDK-to-preview filter synchronously in these tests.
            source.return_value.__enter__.return_value.read.side_effect = lambda: source.call_args.args[0]()
            stream.collect(self.capture, MODEL, pose_model)
            source.return_value.__exit__.assert_called_once()

    def pose_detector(self):
        detector = MagicMock()
        detector.__enter__.return_value = detector
        self.vision.PoseLandmarkerOptions = Mock(side_effect=NS)
        self.vision.PoseLandmarker = NS(create_from_options=Mock(return_value=detector))
        return detector

    @staticmethod
    def upper_body():
        pose = [NS(x=.5, y=.4, visibility=.9, presence=.9) for _ in range(33)]
        pose[11].x = .4
        pose[12].x = .6
        return pose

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

    def test_missing_pose_model_never_opens_camera(self):
        with self.assertRaisesRegex(ValueError, "缺少人体姿态模型.*--pose-only"), \
                sensor.gemini(MODEL, SERIAL, pose_model=MODEL.parent):
            self.fail()
        self.slot.assert_not_called()
        self.device.assert_not_called()

    def test_pose_checks_same_image_and_only_runs_without_detected_hands(self):
        stream = sensor.Stream()
        pose = self.pose_detector()
        hand = [NS(x=.5, y=.5) for _ in range(21)]
        self.detector.detect_for_video.side_effect = [NS(hand_landmarks=hands) for hands in ([hand], [], [], [])]
        body = self.upper_body()
        pose.detect_for_video.side_effect = [NS(pose_landmarks=detected) for detected in ([body], [], [body, body])]
        self.collect(stream, [1000, 1999, 2000, 3000, 4000], pose_model=MODEL)
        samples, overflow = stream.read()
        self.assertFalse(overflow)
        self.assertEqual([(sample.hands, sample.person_visible) for sample in samples],
                         [(1, False), (0, True), (0, False), (0, False)])
        self.assertEqual(pose.detect_for_video.call_args_list, self.detector.detect_for_video.call_args_list[1:])
        self.assertEqual(self.vision.PoseLandmarkerOptions.call_args.kwargs["num_poses"], 2)
        pose.__exit__.assert_called_once()

    def test_person_needs_visible_in_frame_nose_and_both_shoulders(self):
        for index, field, value in ((0, "x", -.01), (11, "y", 1.1),
                                    (11, "visibility", .64), (12, "presence", None)):
            with self.subTest(index=index, field=field):
                pose = self.upper_body()
                setattr(pose[index], field, value)
                self.assertFalse(sensor._person_visible([pose]))
        self.assertFalse(sensor._person_visible([self.upper_body()[:12]]))

    def test_pose_failure_discards_queued_clearance_evidence(self):
        stream = sensor.Stream()
        pose = self.pose_detector()
        pose.detect_for_video.side_effect = [NS(pose_landmarks=[self.upper_body()]), OSError("pose unavailable")]
        self.collect(stream, [1000, 2000], pose_model=MODEL)
        with self.assertRaisesRegex(RuntimeError, "pose unavailable"):
            stream.read()
        pose.__exit__.assert_called_once()

    def test_age_checks_monotonic_and_optional_hardware_host_timestamp(self):
        for epoch, fresh in ((None, True), (99.9, True), (100.3, False), (99.7, False)):
            with self.subTest(epoch=epoch), patch.object(sensor, "time", time=lambda: 100.):
                sample = sensor.Sample(self.frame(epoch=epoch), sensor.Observation(), 0)
                now = sample.frame.received_at
                self.assertEqual(sample.fresh(now+.1), fresh)
                self.assertFalse(sample.fresh(now-.001))
                self.assertFalse(sample.fresh(now+.16))

    def test_preview_keeps_original_timestamps_across_empty_reads(self):
        stream = sensor.Stream()
        frame = replace(self.frame(epoch=100.), depth_m=None)
        self.capture.read.side_effect = [frame, None]
        self.assertIsNone(stream.preview())
        with patch.object(sensor, "time") as clock:
            clock.monotonic.return_value = frame.received_at+.01
            clock.time.return_value = 100.01
            self.assertIs(stream._capture(self.capture), frame)
            self.assertIs(stream.preview(), frame)
            self.assertIsNone(stream._capture(self.capture))
            self.assertIs(stream.preview(), frame)
            clock.time.return_value = 100.2
            self.assertIsNone(stream.preview())
            clock.time.return_value = 100.01
            clock.monotonic.return_value = frame.received_at+.16
            self.assertIsNone(stream.preview())
        self.assertEqual(stream.read(), ([], False))

    def test_preview_and_inference_take_latest_color_during_model_load_and_inference(self):
        incoming = Queue()
        loading, loaded, detecting, resume, processed = (Event() for _ in range(5))

        def read():
            try:
                item = incoming.get(timeout=.01)
            except Empty:
                return None
            if isinstance(item, Event):
                item.set()
                return None
            return item

        def create(options):
            loading.set()
            loaded.wait(3)
            return self.detector

        def detect(image, stamp):
            if stamp == 2:
                detecting.set()
                resume.wait(3)
            else:
                processed.set()
            return NS(hand_landmarks=[])

        def send(older, preview):
            drained = Event()
            for item in (older, preview, drained):
                incoming.put(item)
            self.assertTrue(drained.wait(2))
            self.assertIs(stream.preview(), preview)
            self.assertEqual(stream.read(), ([], False))

        self.capture.read.side_effect = read
        self.vision.HandLandmarker.create_from_options.side_effect = create
        self.detector.detect_for_video.side_effect = detect
        with sensor.gemini(MODEL, SERIAL) as stream:
            try:
                self.assertTrue(loading.wait(2))
                send(self.frame(1000), replace(self.frame(2000), depth_m=None))
                loaded.set()
                self.assertTrue(detecting.wait(2))
                send(replace(self.frame(3000), depth_m=None), self.frame(4000))
                resume.set()
                self.assertTrue(processed.wait(2))
            finally:
                loaded.set()
                resume.set()
        samples, overflow = stream.read()
        self.assertFalse(overflow)
        self.assertEqual([s.frame.device_us for s in samples], [2000, 4000])
        self.assertEqual([s.paired for s in samples], [False, True])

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

    def test_color_only_and_empty_depth_still_score_but_cannot_confirm_clearance(self):
        stream = sensor.Stream()
        hand = [NS(x=.5, y=.5) for _ in range(21)]
        for i, x, y in ((0, .5, .9), (5, .2, .4), (9, .4, .4), (13, .6, .4), (17, .8, .4)):
            hand[i] = NS(x=x, y=y)
        self.detector.detect_for_video.return_value = NS(hand_landmarks=[hand])
        color_only = replace(self.frame(1000), depth_m=None)
        empty = replace(self.frame(2000), depth_m=np.zeros((90, 160), np.float32))
        invalid = replace(self.frame(3000), depth_m=np.full((90, 160), np.nan, np.float32))
        too_near = replace(self.frame(4000), depth_m=np.full((90, 160), .1, np.float32))
        self.collect(stream, [color_only, empty, invalid, too_near, 5000])
        samples, overflow = stream.read()
        self.assertFalse(overflow)
        self.assertEqual([s.frame.device_us for s in samples], [1000, 2000, 3000, 4000, 5000])
        self.assertEqual([s.paired for s in samples], [False, False, False, False, True])
        self.assertTrue(all(s.hands == 1 and s.observation.inside(160, 90) for s in samples))
        self.assertTrue(all(s.observation.palm_depth_mm is None for s in samples[:-1]))
        self.assertAlmostEqual(samples[-1].observation.palm_depth_mm, 500.)
        self.assertEqual(self.detector.detect_for_video.call_count, 5)

    def test_paired_requires_matching_float_depth_and_color(self):
        frame = self.frame()
        for depth in (np.ones((160, 90)), np.ones((90, 160, 1)), np.ones((90, 160), np.uint16),
                      np.full((90, 160), np.inf), np.full((90, 160), -1.)):
            with self.subTest(shape=depth.shape, dtype=depth.dtype):
                sample = sensor.Sample(replace(frame, depth_m=depth), sensor.Observation(), 0)
                self.assertFalse(sample.paired)
        for image in (None, self.image[:, :, 0], self.image.astype(np.float32)):
            sample = sensor.Sample(replace(frame, bgr=image), sensor.Observation(), 0)
            self.assertFalse(sample.paired)

    def test_paired_is_cached_but_freshness_is_not(self):
        frame = self.frame()
        sample = sensor.Sample(frame, sensor.Observation(), 0)
        with patch.object(sensor.np, "any", wraps=np.any) as scan:
            self.assertTrue(sample.paired and sample.fresh(frame.received_at))
            self.assertTrue(sample.paired)
            self.assertFalse(sample.fresh(frame.received_at + .2))
            scan.assert_called_once()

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

    def test_slow_worker_uses_sdk_stop_and_preserves_the_original_failure(self):
        self.capture.stop = Mock(side_effect=lambda: self.order.append("stop pipeline"))
        with patch.object(sensor, "Thread") as thread:
            thread.return_value.is_alive.return_value = True
            thread.return_value.join.side_effect = lambda **kwargs: self.order.append("join worker")
            with self.assertRaisesRegex(ValueError, "original failure"), sensor.gemini(MODEL, SERIAL) as stream:
                raise ValueError("original failure")
            self.assertEqual(thread.return_value.join.call_args_list, [call(timeout=1), call()])
        self.assertTrue(stream.stop.is_set())
        self.assertEqual(self.order[-5:], ["join worker", "stop pipeline", "join worker", "close camera", "close slot"])
