"""Track two user-seeded tip features and auto-record only stable observations."""
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
import sys
from uuid import uuid4

import cv2
import numpy as np

from .handeye import SCHEMA, save_json
from .rgbd import LatestRgbdFrames, RgbdCamera
from .robot_tf import RobotTF
from .rs_gravity import GUIDING

WINDOW = "BayHack markerless hand-eye"


class TipTracker:
    def __init__(self):
        self.previous = None
        self.tips = []

    def click(self, event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            if len(self.tips) == 2:
                self.tips.clear()
            self.tips.append((x, y))

    def update(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if self.previous is not None and self.tips:
            before = np.asarray(self.tips, dtype=np.float32).reshape(-1, 1, 2)
            settings = {"winSize": (25, 25), "maxLevel": 3}
            after, ok, _ = cv2.calcOpticalFlowPyrLK(self.previous, gray, before, None, **settings)
            back, ok_back = None, None
            if after is not None and ok is not None and ok.all() and np.isfinite(after).all():
                back, ok_back, _ = cv2.calcOpticalFlowPyrLK(gray, self.previous, after, None, **settings)
            if (back is None or ok_back is None or not ok_back.all()
                    or not np.isfinite(back).all() or np.max(np.linalg.norm(back - before, axis=2)) > 1.2):
                self.tips.clear()
            else:
                next_tips = after.reshape(-1, 2)
                h, w = gray.shape
                if (np.any(next_tips < (4, 4)) or np.any(next_tips >= (w-4, h-4))
                        or (len(next_tips) == 2 and np.linalg.norm(next_tips[0] - next_tips[1]) < 8)):
                    self.tips.clear()
                else:
                    self.tips = [tuple(p) for p in next_tips]
        self.previous = gray
        return self.tips


@dataclass(frozen=True)
class Observation:
    timestamp: float
    pose_stamp_ns: int
    camera_stamp_us: int
    camera_point: np.ndarray
    base_from_tool: np.ndarray
    tip_pixels: list


class StableSamples:
    def __init__(self):
        self.window = deque()

    def update(self, observation):
        if observation is None:
            self.window.clear()
            return None
        if self.window:
            last = self.window[-1]
            gap = observation.timestamp - last.timestamp
            if not 0 < gap <= 0.18 or observation.pose_stamp_ns < last.pose_stamp_ns:
                self.window.clear()
            elif observation.pose_stamp_ns == last.pose_stamp_ns:
                # TF can publish slower than RGB. Keep the window without counting a repeat.
                return None
        self.window.append(observation)
        while observation.timestamp - self.window[0].timestamp > 0.75:
            self.window.popleft()
        if len(self.window) < 6 or observation.timestamp - self.window[0].timestamp < 0.35:
            return None
        points = np.asarray([o.camera_point for o in self.window])
        center = np.median(points, axis=0)
        for item, point in zip(self.window, points):
            delta = item.base_from_tool - observation.base_from_tool
            if (np.linalg.norm(point - center) > .004 or np.linalg.norm(delta[:3, 3]) > .0015
                    or np.linalg.norm(delta[:3, :3]) > .014):
                return None
        return self.window[int(np.argmin(np.linalg.norm(points - center, axis=1)))]


def new_pose(transform, recorded):
    for row in recorded:
        delta = transform - np.asarray(row["base_from_tool"])
        if np.linalg.norm(delta[:3, 3]) < .030 and np.linalg.norm(delta[:3, :3]) < .18:
            return False
    return True


def _observe(tips, camera, frame, tf):
    if len(tips) != 2 or tf is None:
        return None
    left = camera.point(tips[0], frame.depth_m)
    right = camera.point(tips[1], frame.depth_m)
    if left is None or right is None:
        return None
    stamp, transform = tf
    return Observation(frame.received_at, stamp, frame.device_us, (left + right) * 0.5,
                       transform, [list(map(float, p)) for p in tips])


def capture_session(path, base_frame, tool_frame, *, ip=None, serial=None, gravity_channel=None):
    if path.exists():
        raise FileExistsError(f"采样文件已存在 {path}，请给本次采样取新文件名")
    tracker, stable = TipTracker(), StableSamples()
    split = "fit"
    last_frame_time = None
    with ExitStack() as stack:
        assist = node = None
        if gravity_channel is not None:
            from .rs import operator_lock
            from .rs_gravity import GravityAssist
            from .rs_ros import Driver

            stack.enter_context(operator_lock())
            try:
                driver = stack.enter_context(Driver())
                assist = GravityAssist(driver, gravity_channel)
            except ImportError as error:
                raise ValueError("请加载 ROS 2 Humble 和 Seeed 工作区，确认可以导入 rclpy、rebotarm_msgs 和 std_srvs") from error
            node = driver.node
            stack.callback(assist.report_exit)
        tf = stack.enter_context(RobotTF(base_frame, tool_frame, node=node))
        camera = stack.enter_context(RgbdCamera(ip=ip, serial=serial))
        frames = stack.enter_context(LatestRgbdFrames(camera.read)) if assist is not None else camera
        data = {"schema": SCHEMA, "units": "m", "camera": camera.profile, "samples": [],
                "base_frame": base_frame, "tool_frame": tool_frame, "session_id": uuid4().hex}
        try:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        except cv2.error as error:
            raise ValueError("现场采样需要支持窗口的 OpenCV，在 Jetson 桌面终端运行") from error
        save_json(path, data)
        cv2.setMouseCallback(WINDOW, tracker.click)
        print("依次点两只夹爪尖端内侧的固定纹理点。停稳后自动保存。"
              "T 拟合，V 验证，R 重选，Q 退出。", flush=True)
        if assist is not None:
            print("G 进入重力补偿，确认终端报告成功后再移动。手离开机械臂并停稳后按 H 恢复位置保持。", flush=True)
        try:
            while True:
                frame = frames.read()
                if frame is not None:
                    if last_frame_time is not None and frame.received_at - last_frame_time > 0.25:
                        tracker.tips.clear()
                    last_frame_time = frame.received_at
                    tips = tracker.update(frame.bgr)
                    transform = tf.read(frame.host_epoch_s)
                    can_sample = assist is None or assist.ready_to_sample()
                    observation = _observe(tips, camera.camera, frame, transform) if can_sample else None
                    candidate = stable.update(observation)
                    if candidate and new_pose(candidate.base_from_tool, data["samples"]):
                        data["samples"].append({"split": split, "point_camera_m": candidate.camera_point.tolist(),
                                                "base_from_tool": candidate.base_from_tool.tolist(),
                                                "camera_timestamp_us": candidate.camera_stamp_us,
                                                "tf_timestamp_ns": candidate.pose_stamp_ns,
                                                "tips_uv": candidate.tip_pixels})
                        save_json(path, data, replace=True)
                        print(f"{split} 样本 {len(data['samples'])} 已保存", flush=True)
                    view = frame.bgr.copy()
                    for x, y in tips:
                        cv2.circle(view, (round(x), round(y)), 5, (50, 210, 255), 2)
                    prompt = "Click both tips" if len(tips) != 2 else "Need valid TF and both depths"
                    if observation:
                        prompt = "Hold still" if candidate is None else "Stable - change pose for next sample"
                    elif not can_sample and assist.mode is None:
                        prompt = "STOP - check controller state"
                    elif not can_sample:
                        prompt = "Release arm and press H" if assist.mode == GUIDING else "Check RS hold and feedback"
                    cv2.putText(view, f"{split}  samples {len(data['samples'])}  {prompt}",
                                (12, 32), cv2.FONT_HERSHEY_SIMPLEX, .65, (40, 220, 245), 2)
                    cv2.putText(view, "T fit | V validation | R reselect | Q quit", (12, 62),
                                cv2.FONT_HERSHEY_SIMPLEX, .6, (40, 220, 245), 1)
                    if assist is not None:
                        locked = assist.mode is None
                        hint = "G/H locked | python -m bayhack.rs status" if locked else "G gravity assist | H position hold"
                        cv2.putText(view, hint, (12, 91), cv2.FONT_HERSHEY_SIMPLEX, .6,
                                    (0, 40, 255) if locked else (40, 220, 245), 1)
                    cv2.imshow(WINDOW, view)
                else:
                    stable.update(None)
                    if assist is not None:
                        tf.read()
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    if assist is not None and assist.mode == GUIDING:
                        print("请让机械臂停稳并把手移开，按 H 恢复位置保持后再退出。", flush=True)
                        continue
                    break
                if assist is not None and key in (ord("g"), ord("h")):
                    if assist.mode is None:
                        continue
                    stable.update(None)
                    try:
                        if key == ord("g"):
                            assist.start()
                            print("重力补偿已确认，可以移动机械臂。", flush=True)
                        else:
                            assist.hold()
                            print("位置保持已确认，指尖深度和位姿稳定后自动保存。", flush=True)
                    except ValueError as error:
                        print(str(error), file=sys.stderr, flush=True)
                    finally:
                        frames.discard()
                if key == ord("r"):
                    tracker.tips.clear()
                    stable.window.clear()
                if key in (ord("t"), ord("v")):
                    split = "fit" if key == ord("t") else "validation"
                    stable.window.clear()
        finally:
            cv2.destroyWindow(WINDOW)
    print(f"采样保存到 {path}，共 {len(data['samples'])} 个样本")
