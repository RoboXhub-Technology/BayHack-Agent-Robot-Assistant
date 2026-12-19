"""Live Gemini 336L only. Inference and SDK reads never block ROS action supervision."""
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
import re
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np

from .orbbec import capture_slot
from .rehab_vision import Observation, TipTracker
from .rgbd import Frame, LatestRgbdFrames, MAX_FRAME_AGE_S, RgbdCamera
from .rs import require


@dataclass(frozen=True)
class Sample:
    frame: Frame
    observation: Observation
    hands: int

    def fresh(self, now):
        return (0 <= now-self.frame.received_at <= MAX_FRAME_AGE_S
                and (self.frame.host_epoch_s is None
                     or abs(time.time()-self.frame.host_epoch_s) <= MAX_FRAME_AGE_S))


def check_device(name, actual_serial, requested_serial):
    require(re.search(r"(?<![a-z0-9])gemini[ _-]*336l(?![a-z0-9])", name.lower()) and actual_serial and
            (not requested_serial or actual_serial == requested_serial),
            f"相机型号或序列号不匹配，实测 {name}，{actual_serial}，需要腕载 Gemini 336L")


class Stream:
    """Deliver every processed observation. Report a consumer overrun explicitly."""
    def __init__(self):
        self.lock = Lock()
        self.tracker = TipTracker()
        self.pending = deque(maxlen=5)
        self.stop = Event()
        self.error = None
        self.overflow = False

    def select(self, sample, pixel):
        # Replace instead of mutating the tracker's in-flight match.
        tracker = TipTracker()
        tracker.select(sample.frame.bgr, pixel)
        with self.lock:
            self.tracker = tracker
            self.pending.clear()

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
            import mediapipe as mp
            from mediapipe.tasks.python import BaseOptions, vision

            options = vision.HandLandmarkerOptions(
                base_options=BaseOptions(model_asset_path=str(model), delegate=BaseOptions.Delegate.CPU),
                running_mode=vision.RunningMode.VIDEO, num_hands=2,
                min_hand_detection_confidence=.65, min_hand_presence_confidence=.65,
                min_tracking_confidence=.60)
            with vision.HandLandmarker.create_from_options(options) as detector, \
                    LatestRgbdFrames(capture.read) as frames:
                last = -1
                while not self.stop.is_set():
                    frame = frames.read()
                    if frame is None or frame.depth_m is None or not np.any(frame.depth_m > 0):
                        continue
                    stamp = int(frame.device_us // 1000)
                    if stamp <= last:
                        continue
                    last = stamp
                    with self.lock:
                        tracker = self.tracker
                    bgr = frame.bgr
                    if bgr.shape[1] > 800:
                        bgr = cv2.resize(bgr, (800, round(800*bgr.shape[0]/bgr.shape[1])),
                                         interpolation=cv2.INTER_AREA)
                    image = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                    hands = detector.detect_for_video(image, stamp).hand_landmarks
                    observation = tracker.observe(capture.camera, frame, hands)
                    with self.lock:
                        if tracker is self.tracker:
                            self.overflow |= len(self.pending) == self.pending.maxlen
                            self.pending.append(Sample(frame, observation, len(hands)))
        except Exception as exc:
            with self.lock:
                self.error = exc


@contextmanager
def gemini(model, serial):
    require(model.is_file(), f"缺少手部模型 {model}，请先运行 bash scripts/jetson.sh hand-setup")
    # The preview decoder checks D2C timestamps and suppresses repeated depth.
    # collect() drops its color-only fallbacks before inference or clearance.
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
