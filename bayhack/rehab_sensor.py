"""Live Gemini 336L only. Inference and SDK reads never block ROS action supervision."""
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from functools import cached_property
import re
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np

from .orbbec import capture_slot
from .rehab_vision import MIN_DEPTH_M, Observation, PalmTracker
from .rgbd import Frame, LatestRgbdFrames, MAX_FRAME_AGE_S, RgbdCamera
from .rs import require


def frame_fresh(frame: Frame, now: float) -> bool:
    return (0 <= now-frame.received_at <= MAX_FRAME_AGE_S
            and (frame.host_epoch_s is None
                 or abs(time.time()-frame.host_epoch_s) <= MAX_FRAME_AGE_S))


@dataclass(frozen=True)
class Sample:
    frame: Frame
    observation: Observation
    hands: int

    def fresh(self, now):
        return frame_fresh(self.frame, now)

    @cached_property
    def paired(self) -> bool:
        """Check aligned depth once per sample. Freshness is checked separately."""
        bgr, depth = self.frame.bgr, self.frame.depth_m
        # RgbdCamera rejects repeated or out-of-sync depth. A matched packet
        # can still be empty when a hand is very close to the camera.
        return (isinstance(bgr, np.ndarray) and bgr.dtype == np.uint8
                and bgr.ndim == 3 and bgr.shape[2] == 3
                and isinstance(depth, np.ndarray) and depth.dtype.kind == "f"
                and depth.shape == bgr.shape[:2]
                and bool(np.any((depth >= MIN_DEPTH_M) & (depth < 5.))))


def check_device(name, actual_serial, requested_serial):
    require(re.search(r"(?<![a-z0-9])gemini[ _-]*336l(?![a-z0-9])", name.lower()) and actual_serial and
            (not requested_serial or actual_serial == requested_serial),
            f"相机型号或序列号不匹配，实测 {name}，{actual_serial}，需要腕载 Gemini 336L")


class Stream:
    """Keep only the latest preview, but queue observations and report overruns."""
    def __init__(self):
        self.lock = Lock()
        self._preview = None
        self.pending = deque(maxlen=5)
        self.stop = Event()
        self.error = None
        self.overflow = False

    def preview(self) -> Frame | None:
        """Peek at the latest unannotated color frame without consuming a sample."""
        with self.lock:
            frame = self._preview
        if frame is not None and frame_fresh(frame, time.monotonic()):
            return frame
        return None

    def _capture(self, capture):
        frame = capture.read()
        if frame is None:
            return None
        # RgbdCamera owns the decoded image. Share it read-only with the GUI.
        with self.lock:
            self._preview = frame
        return frame

    def read(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError(f"腕部相机异常，{self.error}") from self.error
            samples = list(self.pending)
            self.pending.clear()
            overflow, self.overflow = self.overflow, False
            return samples, overflow

    def collect(self, capture, model):
        try:
            # Drain the SDK even during MediaPipe import and model initialization.
            with LatestRgbdFrames(lambda: self._capture(capture)) as frames:
                self._infer(capture.camera, frames, model)
        except Exception as exc:
            with self.lock:
                self.error = exc

    def _infer(self, camera, frames, model):
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions, vision

        options = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(model), delegate=BaseOptions.Delegate.CPU),
            running_mode=vision.RunningMode.VIDEO, num_hands=2,
            min_hand_detection_confidence=.65, min_hand_presence_confidence=.65,
            min_tracking_confidence=.60)
        tracker = PalmTracker()
        with vision.HandLandmarker.create_from_options(options) as detector:
            last = -1
            while not self.stop.is_set():
                frame = frames.read()
                if frame is None:
                    continue
                stamp = int(frame.device_us // 1000)
                if stamp <= last:
                    continue
                last = stamp
                bgr = frame.bgr
                if bgr.shape[1] > 800:
                    bgr = cv2.resize(bgr, (800, round(800*bgr.shape[0]/bgr.shape[1])),
                                     interpolation=cv2.INTER_AREA)
                image = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                hands = detector.detect_for_video(image, stamp).hand_landmarks
                observation = tracker.observe(camera, frame, hands)
                with self.lock:
                    self.overflow |= len(self.pending) == self.pending.maxlen
                    self.pending.append(Sample(frame, observation, len(hands)))


@contextmanager
def gemini(model, serial):
    require(model.is_file(), f"缺少手部模型 {model}，请先运行 bash scripts/jetson.sh hand-setup")
    # Keep unmatched color frames for 2-D scoring. Motion checks require
    # Sample.paired in addition to fresh observations and operator clearance.
    with capture_slot(), RgbdCamera(serial=serial, preview=True) as capture:
        actual = capture.profile["serial"]
        check_device(capture.device_name, actual, serial)
        print(f"腕部相机 {capture.device_name}，序列号 {actual}", flush=True)
        stream = Stream()
        worker = Thread(target=stream.collect, args=(capture, model), name="rehab-camera", daemon=True)
        worker.start()
        try:
            yield stream
        finally:
            stream.stop.set()
            worker.join(timeout=4)
            require(not worker.is_alive(), "未确认相机线程退出，请核对相机占用")
