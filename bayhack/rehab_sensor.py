"""Live Gemini 336L only. Inference and SDK reads never block ROS action supervision."""
from collections import deque
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path
import re
import sys
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np

from .orbbec import capture_slot
from .rehab_vision import MIN_DEPTH_M, Observation, PalmTracker
from .rgbd import Frame, LatestRgbdFrames, MAX_FRAME_AGE_S, RgbdCamera
from .rs import require


POSE_MODEL = Path(__file__).resolve().parents[1] / ".runtime/hand-models/pose_landmarker_lite.task"
# End-to-end age from the original capture through autonomous perception.
# Newly acquired frames still have to meet MAX_FRAME_AGE_S before inference.
AUTONOMOUS_RESULT_AGE_S = .30
_PERSON_CONFIDENCE = .65


def frame_fresh(frame: Frame, now: float, *, max_age=MAX_FRAME_AGE_S) -> bool:
    return (0 <= now-frame.received_at <= max_age
            and (frame.host_epoch_s is None
                 or abs(time.time()-frame.host_epoch_s) <= max_age))


@dataclass(frozen=True)
class Sample:
    frame: Frame
    observation: Observation
    hands: int
    person_visible: bool = False

    def fresh(self, now, *, max_age=MAX_FRAME_AGE_S):
        return frame_fresh(self.frame, now, max_age=max_age)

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


def _person_visible(poses):
    # MediaPipe Pose landmarks 0, 11, and 12 are the nose and shoulders.
    if len(poses) != 1 or len(poses[0]) < 13:
        return False
    for index in (0, 11, 12):
        point = poses[0][index]
        if not (0 <= point.x <= 1 and 0 <= point.y <= 1
                and point.visibility is not None and _PERSON_CONFIDENCE <= point.visibility <= 1
                and point.presence is not None and _PERSON_CONFIDENCE <= point.presence <= 1):
            return False
    return True


class Stream:
    """Keep only the latest preview, but queue observations and report overruns."""
    def __init__(self, *, low_latency=False):
        self.low_latency = low_latency
        self.lock = Lock()
        self._preview = None
        self.pending = deque(maxlen=5)
        self.stop = Event()
        self._person_tracking = Event()
        self._person_tracking.set()
        self.error = None
        self.overflow = False
        self._decoded_frames = 0
        self._depth_frames = 0
        self._empty_reads = 0
        self._detections = 0
        self._stale_results = 0
        self._last_detection = None

    def person_tracking(self, enabled):
        """Enable pose inference only while the game needs person evidence."""
        if enabled:
            self._person_tracking.set()
        else:
            self._person_tracking.clear()

    def preview(self) -> Frame | None:
        """Peek at the latest unannotated color frame without consuming a sample."""
        with self.lock:
            frame = self._preview
        if frame is not None and frame_fresh(frame, time.monotonic()):
            return frame
        return None

    def _capture(self, capture):
        frame = capture.read()
        # RgbdCamera owns the decoded image. Share it read-only with the GUI.
        with self.lock:
            if frame is None:
                self._empty_reads += 1
            else:
                self._decoded_frames += 1
                self._depth_frames += frame.depth_m is not None
                self._preview = frame
        return frame

    def diagnostics(self):
        """Describe capture and inference ages without clearing their state."""
        with self.lock:
            now = time.monotonic()
            capture = (f"已解码 {self._decoded_frames} 帧，其中含对齐深度 {self._depth_frames} 帧，"
                       f"空取帧 {self._empty_reads} 次")
            if self._preview is not None:
                capture += f"，最近图像距今 {now-self._preview.received_at:.2f} 秒"
            detection = f"已完成识别 {self._detections} 帧，其中过期 {self._stale_results} 帧"
            if self._last_detection is not None:
                finished, seconds = self._last_detection
                detection += f"，最近识别距今 {now-finished:.2f} 秒，耗时 {seconds*1000:.0f} 毫秒"
            return f"{capture}。{detection}。"

    def read(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError(f"腕部相机异常，{self.error}") from self.error
            samples = list(self.pending)
            self.pending.clear()
            overflow, self.overflow = self.overflow, False
            return samples, overflow

    def collect(self, capture, model, pose_model=None):
        try:
            # Drain the SDK even during MediaPipe import and model initialization.
            with LatestRgbdFrames(lambda: self._capture(capture), stop=self.stop) as frames:
                self._infer(capture.camera, frames, model, pose_model)
        except Exception as exc:
            with self.lock:
                self.error = exc

    def _infer(self, camera, frames, model, pose_model):
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions, vision

        options = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(model), delegate=BaseOptions.Delegate.CPU),
            running_mode=vision.RunningMode.VIDEO, num_hands=2,
            min_hand_detection_confidence=.65, min_hand_presence_confidence=.65,
            min_tracking_confidence=.60)
        tracker = PalmTracker()
        with ExitStack() as detectors:
            detector = detectors.enter_context(vision.HandLandmarker.create_from_options(options))
            pose_detector = None
            compact_input = self.low_latency or pose_model is not None
            result_age = AUTONOMOUS_RESULT_AGE_S if compact_input else MAX_FRAME_AGE_S
            max_width = 480 if compact_input else 800
            last = -1
            while not self.stop.is_set():
                frame = frames.read()
                started = time.monotonic()
                if frame is None or not frame_fresh(frame, started):
                    continue
                stamp = int(frame.device_us // 1000)
                if stamp <= last:
                    continue
                last = stamp
                bgr = frame.bgr
                if bgr.shape[1] > max_width:
                    bgr = cv2.resize(bgr, (max_width, round(max_width*bgr.shape[0]/bgr.shape[1])),
                                     interpolation=cv2.INTER_AREA)
                image = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                hands = detector.detect_for_video(image, stamp).hand_landmarks
                observation = tracker.observe(camera, frame, hands, max_age=result_age)
                person_visible = False
                if not hands and pose_model is not None and self._person_tracking.is_set():
                    if pose_detector is None:
                        pose_options = vision.PoseLandmarkerOptions(
                            base_options=BaseOptions(model_asset_path=str(pose_model), delegate=BaseOptions.Delegate.CPU),
                            running_mode=vision.RunningMode.VIDEO, num_poses=2,
                            min_pose_detection_confidence=_PERSON_CONFIDENCE,
                            min_pose_presence_confidence=_PERSON_CONFIDENCE,
                            min_tracking_confidence=_PERSON_CONFIDENCE)
                        pose_detector = detectors.enter_context(vision.PoseLandmarker.create_from_options(pose_options))
                    if self._person_tracking.is_set() and frame_fresh(frame, time.monotonic(), max_age=result_age):
                        poses = pose_detector.detect_for_video(image, stamp).pose_landmarks
                        person_visible = self._person_tracking.is_set() and _person_visible(poses)
                finished = time.monotonic()
                fresh = frame_fresh(frame, finished, max_age=result_age)
                with self.lock:
                    self._detections += 1
                    self._stale_results += not fresh
                    self._last_detection = finished, finished-started
                    self.overflow |= len(self.pending) == self.pending.maxlen
                    self.pending.append(Sample(frame, observation, len(hands), person_visible))


@contextmanager
def gemini(model, serial, *, pose_model=None, low_latency=False):
    require(model.is_file(), f"缺少手部模型 {model}，请先运行 bash scripts/jetson.sh hand-setup")
    if pose_model is not None:
        pose_model = Path(pose_model)
        require(pose_model.is_file(), f"缺少人体姿态模型 {pose_model}，请运行 bash scripts/jetson.sh hand-setup --pose-only")
    # Keep unmatched color frames for 2-D scoring. Motion checks require
    # Sample.paired in addition to fresh observations and operator clearance.
    low_latency = low_latency or pose_model is not None
    with capture_slot(), ExitStack() as camera_resources:
        options = {}
        if low_latency:
            camera_resources.callback(cv2.setNumThreads, cv2.getNumThreads())
            cv2.setNumThreads(1)
            options["low_latency"] = True
        capture = camera_resources.enter_context(RgbdCamera(serial=serial, preview=True, **options))
        actual = capture.profile["serial"]
        check_device(capture.device_name, actual, serial)
        print(f"腕部相机 {capture.device_name}，序列号 {actual}", flush=True)
        stream = Stream(low_latency=low_latency)
        if pose_model is not None:
            stream.person_tracking(False)
        if low_latency:
            print(f"取流模式，彩色 {capture.profile['color']}，深度 {capture.profile['depth']}", flush=True)
        worker = Thread(target=stream.collect, args=(capture, model, pose_model), name="rehab-camera")
        worker.start()
        try:
            yield stream
        except BaseException as exc:
            # Keep the initiating error visible even if native cleanup stalls.
            print(f"训练退出原因：{str(exc) or type(exc).__name__}", file=sys.stderr, flush=True)
            raise
        finally:
            stream.stop.set()
            worker.join(timeout=1)
            if worker.is_alive():
                print("相机线程尚未退出，正在停止取流。", file=sys.stderr, flush=True)
                try:
                    capture.stop()
                except Exception as exc:
                    print(f"停止 Orbbec 取流时出错：{exc}", file=sys.stderr, flush=True)
                # The worker joins its RGB-D reader before returning. Do not
                # release the pipeline or the camera slot while either is in use.
                worker.join()
