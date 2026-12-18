"""Offline stage camera tests. No SDK, real MediaPipe model or device needed."""
from base64 import b64decode
from concurrent.futures import wait
from contextlib import contextmanager
from dataclasses import replace
import json
from pathlib import Path
import sys
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from bayhack import rgbd, stage_camera


MODEL = Path(__file__)  # The fake task checks the path only.


class StageCameraTests(unittest.TestCase):
    def setUp(self):
        self.stop = Event()
        self.now = 12.02
        self.order = []
        self.hand = [SimpleNamespace(x=.5625, y=.5) for _ in range(21)]
        self.hand[0] = SimpleNamespace(x=.25, y=.5)
        bgr = np.zeros((540, 960, 3), dtype=np.uint8)
        bgr[:, :480, 2] = 255
        bgr[:, 480:, 0] = 255
        depth = np.full((540, 960), .5, dtype=np.float32)
        depth[:, 235:246] = .75
        self.frame = rgbd.Frame(bgr, depth, 1000, 12., None)
        self.queue = [self.frame]
        self.source = SimpleNamespace(read=Mock(), camera=rgbd.Camera(960, 540, np.eye(3), np.zeros(5)))
        self.reader = SimpleNamespace(read=self.read)
        self.camera = Mock(side_effect=lambda **kw: self.resource("camera", self.source))
        self.frames = Mock(side_effect=lambda source: self.resource("frames", self.reader))
        self.detect = Mock(return_value=SimpleNamespace(hand_landmarks=[self.hand]))
        detector = SimpleNamespace(detect_for_video=self.detect)
        self.options = Mock()
        vision = SimpleNamespace(HandLandmarkerOptions=self.options, RunningMode=SimpleNamespace(VIDEO="video"),
                                 HandLandmarker=SimpleNamespace(create_from_options=lambda options:
                                                                self.resource("detector", detector)))
        options = Mock(Delegate=SimpleNamespace(CPU="cpu"))
        mp = SimpleNamespace(ImageFormat=SimpleNamespace(SRGB="srgb"), Image=SimpleNamespace)
        for patches in (
            patch.dict(sys.modules, {"mediapipe": mp, "mediapipe.tasks": SimpleNamespace(),
                                     "mediapipe.tasks.python": SimpleNamespace(BaseOptions=options, vision=vision)}),
            patch.object(stage_camera, "time", SimpleNamespace(monotonic=lambda: self.now, time=lambda: 500.)),
            patch.multiple(rgbd, RgbdCamera=self.camera, LatestRgbdFrames=self.frames),
        ):
            patches.start()
            self.addCleanup(patches.stop)

    @contextmanager
    def resource(self, name, obj):
        self.order.append("+" + name)
        try:
            yield obj
        finally:
            self.order.append("-" + name)

    def read(self):
        if not self.queue:
            self.stop.set()
            return None
        return self.queue.pop(0)

    def packets(self, **kw):
        # Test each observation regardless of CPU scheduling. Slow inference
        # and bounded waiting are exercised separately with a blocked detector.
        with patch.object(stage_camera, "wait", lambda jobs, timeout: wait(jobs, timeout=3)):
            return list(stage_camera.camera_packets(MODEL, self.stop, **kw))

    def test_jpeg_and_detection_have_same_orientation_and_depth_uses_native_pixels(self):
        packet, = self.packets(serial="CAM-01")
        self.camera.assert_called_once_with(serial="CAM-01", ip=None, preview=True, color_only=False)
        self.frames.assert_called_once_with(self.source.read)
        self.source.read.assert_not_called()
        self.assertEqual(self.options.call_args.kwargs["num_hands"], 2)
        self.assertEqual(self.options.call_args.kwargs["running_mode"], "video")
        self.assertEqual(self.order, ["+detector", "+camera", "+frames", "-frames", "-camera", "-detector"])
        self.assertEqual((packet["id"], packet["ms"], packet["width"], packet["height"]), (1, 12000, 800, 450))
        self.assertEqual(packet["hand_ms"], packet["ms"])
        self.assertAlmostEqual(packet["delay"], 20.)
        self.assertEqual(len(packet["points"]), 21)
        self.assertEqual(packet["palm"], [.5, .5, 500.])
        self.assertEqual(packet["wrist"], [.25, .5, 750.])
        self.assertEqual(packet["points"][0], [.25, .5])
        json.dumps(packet, allow_nan=False)
        jpg = b64decode(packet["jpg"], validate=True)
        self.assertTrue(jpg.startswith(b"\xff\xd8"))
        view = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(view.shape, (450, 800, 3))
        self.assertGreater(view[20, 20, 2], 245)
        self.assertGreater(view[20, -20, 0], 245)
        image, ms = self.detect.call_args.args
        self.assertEqual(ms, packet["ms"])
        self.assertEqual(image.data[20, 20].tolist(), [255, 0, 0])

    def test_missing_depth_retains_2d_and_small_image_is_not_enlarged(self):
        self.source.camera = replace(self.source.camera, width=320, height=180)
        self.queue = [replace(self.frame, bgr=self.frame.bgr[:180, :320], depth_m=None)]
        packet, = self.packets(ip="192.0.2.1", color_only=True)
        self.camera.assert_called_once_with(ip="192.0.2.1", serial=None, preview=True, color_only=True)
        self.assertEqual((packet["width"], packet["height"]), (320, 180))
        self.assertEqual(packet["palm"], [.5, .5, None])
        self.assertEqual(packet["wrist"], [.25, .5, None])
        self.assertEqual(len(packet["points"]), 21)

    def test_local_color_view_keeps_unmirrored_bgr_and_only_detector_gets_rgb(self):
        self.queue = [replace(self.frame, depth_m=None)]
        with patch.object(cv2, "imencode", side_effect=AssertionError("unexpected JPEG")), \
                patch.object(stage_camera, "b64encode", side_effect=AssertionError("unexpected base64")):
            packet, = self.packets(local_view=True, color_only=True, serial="CAM-02")
        self.camera.assert_called_once_with(ip=None, serial="CAM-02", preview=True, color_only=True)
        self.assertNotIn("jpg", packet)
        self.assertNotIn("desk", packet)
        self.assertEqual(packet["bgr"].shape, (450, 800, 3))
        self.assertEqual((packet["width"], packet["height"]), (800, 450))
        self.assertEqual(packet["bgr"][0, 0].tolist(), [0, 0, 255])
        self.assertEqual(packet["bgr"][0, -1].tolist(), [255, 0, 0])
        image, stamp = self.detect.call_args.args
        np.testing.assert_array_equal(image.data, packet["bgr"][:, :, ::-1])
        self.assertEqual((stamp, packet["hand_ms"]), (packet["ms"], packet["ms"]))
        self.assertEqual(packet["palm"], [.5, .5, None])
        self.assertEqual(packet["wrist"], [.25, .5, None])
        self.assertEqual(self.order[-3:], ["-frames", "-camera", "-detector"])

    def test_native_local_frames_keep_their_own_pixels_and_reject_two_hands(self):
        self.source.camera = replace(self.source.camera, width=640, height=360)
        self.queue = [replace(self.frame, device_us=i+1, received_at=12.+.01*i,
                              bgr=np.full((360, 640, 3), 10+i, np.uint8), depth_m=None)
                      for i in range(2)]
        self.detect.side_effect = [SimpleNamespace(hand_landmarks=[self.hand] * n) for n in (1, 2)]
        # A local packet must wait for its own detection even when the web
        # display's short polling budget would have expired.
        with patch.object(stage_camera, "wait", return_value=SimpleNamespace(done=set())):
            first, second = stage_camera.camera_packets(MODEL, self.stop, local_view=True, color_only=True)
        self.assertEqual(first["bgr"].shape, (360, 640, 3))
        self.assertTrue(np.all(first["bgr"] == 10))
        self.assertTrue(np.all(second["bgr"] == 11))
        self.assertIsNotNone(first["palm"])
        self.assertIsNone(second["palm"])
        self.assertEqual([first["hand_ms"], second["hand_ms"]], [first["ms"], second["ms"]])

    def test_expired_local_detection_never_produces_a_packet(self):
        def delayed(*_):
            self.now += .16
            return SimpleNamespace(hand_landmarks=[self.hand])

        self.detect.side_effect = delayed
        self.assertEqual(self.packets(local_view=True, color_only=True), [])
        self.assertEqual(self.order[-3:], ["-frames", "-camera", "-detector"])

    def test_desk_sees_actual_source_frame_and_hand_count_once_per_detection(self):
        self.source.profile = {"synthetic":True}
        self.queue = [replace(self.frame,device_us=i+1,received_at=11.94+i*.02) for i in range(3)]
        self.detect.side_effect = [SimpleNamespace(hand_landmarks=hands)
                                   for hands in ([], [self.hand], [self.hand,self.hand])]
        desk = Mock()
        desk.snapshot.return_value = {"phase":"palm"}
        packets = self.packets(desk=desk,recording=lambda ms:ms>11940)
        calls = desk.observe.call_args_list
        self.assertEqual(len(calls),3)
        self.assertEqual([call.args[4] for call in calls],[0,1,2])
        self.assertEqual([call.args[2].device_us for call in calls],[1,2,3])
        self.assertEqual([call.kwargs["active"] for call in calls],[False,True,True])
        self.assertEqual(calls[1].args[5],packets[1]["palm"])
        self.assertIsNone(calls[2].args[5])
        self.assertEqual(packets[2]["desk"],{"phase":"palm"})

    def test_depth_hole_invalidates_only_that_point(self):
        self.frame.depth_m[:, 470:490] = 0.
        packet, = self.packets()
        self.assertEqual(packet["palm"], [.5, .5, None])
        self.assertEqual(packet["wrist"], [.25, .5, 750.])

    def test_ambiguous_missing_or_invalid_landmarks_never_reuse_previous_hand(self):
        invalid = [self.hand[:-1] + [SimpleNamespace(x=x, y=.5)] for x in (1.01, float("nan"))]
        hands = [[self.hand], [], [self.hand]*2, [self.hand[:20]], [invalid[0]], [invalid[1]]]
        self.queue = [replace(self.frame, device_us=1000+i, received_at=11.9+i*.01) for i in range(len(hands))]
        self.detect.side_effect = [SimpleNamespace(hand_landmarks=h) for h in hands]
        packets = self.packets()
        self.assertEqual(len(packets), len(hands))
        self.assertIsNotNone(packets[0]["palm"])
        for packet in packets[1:]:
            self.assertTrue(packet["jpg"])
            self.assertEqual((packet["points"], packet["palm"], packet["wrist"]), (None, None, None))

    def test_missing_repeated_stale_and_reversed_frames_do_not_advance_the_game(self):
        self.queue = [None, replace(self.frame, received_at=11.7), replace(self.frame, host_epoch_s=499.6),
                      self.frame, replace(self.frame, received_at=12.001), replace(self.frame, device_us=999),
                      replace(self.frame, device_us=1001, received_at=12.0001), None,
                      replace(self.frame, device_us=2000, received_at=12.01, host_epoch_s=499.95)]
        packets = self.packets()
        self.assertEqual([(p["id"], p["ms"]) for p in packets], [(1, 12000), (2, 12010)])
        self.assertEqual(self.detect.call_count, 2)

    def test_frame_that_expires_during_inference_is_not_emitted(self):
        def slow(*args):
            self.now += .16
            return SimpleNamespace(hand_landmarks=[self.hand])
        self.detect.side_effect = slow
        self.assertEqual(self.packets(), [])
        self.assertEqual(self.order[-3:], ["-frames", "-camera", "-detector"])

    def test_video_survives_slow_hand_detection_without_retimestamping_or_queuing_it(self):
        release, started = Event(), Event()
        def blocked(*_):
            started.set()
            if not release.wait(3):
                raise TimeoutError("Video blocked on detector")
            return SimpleNamespace(hand_landmarks=[self.hand])

        self.detect.side_effect = blocked
        self.queue = [replace(self.frame, device_us=1000+i, received_at=12.+.03*i) for i in range(4)]
        stream = stage_camera.camera_packets(MODEL, self.stop)
        try:
            with patch.object(stage_camera, "wait", wraps=wait) as waits:
                first = next(stream)
                self.assertTrue(started.wait(1))
                self.now = 12.05
                second = next(stream)
                self.assertEqual(self.detect.call_count, 1)
                self.assertEqual([first["id"], second["id"]], [1, 2])
                for packet in (first, second):
                    self.assertTrue(packet["jpg"])
                    self.assertIsNone(packet["hand_ms"])
                    self.assertIsNone(packet["palm"])
                task, = waits.call_args.args[0]
                release.set()
                task.result(timeout=2)
                started.clear()
                release.clear()
                self.now = 12.08
                third = next(stream)
                self.assertTrue(started.wait(1))
                self.assertEqual(self.detect.call_args.args[1], third["ms"])
                self.assertEqual(third["hand_ms"], first["ms"])
                self.assertEqual(third["palm"], [.5, .5, 500.])
                self.now = 12.18
                fourth = next(stream)
                self.assertTrue(fourth["jpg"])
                self.assertIsNone(fourth["hand_ms"])
                self.assertIsNone(fourth["palm"])
        finally:
            release.set()
            stream.close()
        self.assertEqual(self.order[-3:], ["-frames", "-camera", "-detector"])

    def test_early_close_stop_and_inference_error_release_resources(self):
        stream = stage_camera.camera_packets(MODEL, self.stop)
        next(stream)
        stream.close()
        self.assertEqual(self.order[-3:], ["-frames", "-camera", "-detector"])
        self.order.clear()
        self.queue = [self.frame]
        self.detect.side_effect = RuntimeError("model failure")
        with self.assertRaisesRegex(RuntimeError, "model failure"):
            self.packets()
        self.assertEqual(self.order[-3:], ["-frames", "-camera", "-detector"])
        self.order.clear()
        self.stop.set()
        self.assertEqual(self.packets(), [])
        self.assertEqual(self.order, [])

    def test_stop_during_inference_prevents_publication(self):
        def finish(*args):
            self.stop.set()
            return SimpleNamespace(hand_landmarks=[self.hand])
        self.detect.side_effect = finish
        self.assertEqual(self.packets(), [])
        self.assertEqual(self.order[-3:], ["-frames", "-camera", "-detector"])

    def test_invalid_input_never_opens_a_camera(self):
        with self.assertRaises(ValueError):
            self.packets(ip="192.0.2.1", serial="CAM-01")
        with self.assertRaises(FileNotFoundError):
            list(stage_camera.camera_packets(MODEL.parent, self.stop))
        self.camera.assert_not_called()
