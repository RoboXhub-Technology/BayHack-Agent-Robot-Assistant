"""Track two user-seeded tip features and auto-record only stable observations."""
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
import time
from uuid import uuid4

import cv2
import numpy as np

from .handeye import SCHEMA, save_json
from .rgbd import LatestRgbdFrames, RgbdCamera
from .robot_tf import RobotTF
from .sample_feedback import SampleFeedback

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


def capture_session(path, base_frame, tool_frame, *, ip=None, serial=None, gravity_channel=None,
                    monitor_channel=None):
    if gravity_channel is not None:
        raise ValueError("--gravity-assist 已停用。官方启动会短暂失能，有坠落风险。")
    if path.exists():
        raise FileExistsError(f"采样文件已存在 {path}，请给本次采样取新文件名")
    tracker, stable, feedback = TipTracker(), StableSamples(), SampleFeedback()
    split = "fit"
    last_frame_time = None
    with ExitStack() as stack:
        monitor = node = None
        if monitor_channel is not None:
            from .rs_guard import monitored_capture

            monitor = stack.enter_context(monitored_capture(monitor_channel))
            node = monitor.driver.node
        tf = stack.enter_context(RobotTF(base_frame, tool_frame, node=node))
        camera = stack.enter_context(RgbdCamera(ip=ip, serial=serial))
        frames = stack.enter_context(LatestRgbdFrames(camera.read))
        data = {"schema": SCHEMA, "units": "m", "camera": camera.profile, "samples": [],
                "base_frame": base_frame, "tool_frame": tool_frame, "session_id": uuid4().hex}
        try:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        except cv2.error as error:
            raise ValueError("现场采样需要支持窗口的 OpenCV，在 Jetson 桌面终端运行") from error
        stack.callback(cv2.destroyWindow, WINDOW)
        save_json(path, data)
        cv2.setMouseCallback(WINDOW, tracker.click)
        print("只读采样。G/H 已停用，不会切换模式或回位。请勿推拉处于位置保持的机械臂。"
              "依次点两个指尖，T 拟合，V 验证，R 重选，Q 退出。", flush=True)
        if monitor:
            print("监测中。P 只暂停或恢复记录。换姿态前先暂停，需使用已验收的独立工位流程。", flush=True)
        last_rgbd = last_tf = time.monotonic()
        last_notice = float("-inf")
        while True:
            frame = frames.read()
            now = time.monotonic()
            transform = tf.read(frame.host_epoch_s if frame is not None else None)
            ready = monitor is None or monitor.poll()
            if frame is not None:
                last_rgbd = now
                if transform is not None:
                    last_tf = now
            if now - last_rgbd > 6:
                raise ValueError("超过 6 秒未收到有效 RGB-D，采样已中止")
            if now - last_tf > 6:
                raise ValueError("超过 6 秒未收到与图像同步的 TF，采样已中止")
            # A 50 ms camera poll can expire between two valid 15 Hz frames.
            # Only break the observation window once the allowed gap is exceeded.
            if frame is None:
                if not ready or now - last_rgbd > .18:
                    stable.update(None)
                if now - last_rgbd > .5 and now - last_notice >= 2:
                    print("等待有效 RGB-D，采样暂停。", flush=True)
                    last_notice = now
            else:
                if last_frame_time is not None and frame.received_at - last_frame_time > .25:
                    tracker.tips.clear()
                last_frame_time = frame.received_at
                tips = tracker.update(frame.bgr)
                candidate, prompt = feedback.evaluate(tips, camera.camera, frame, transform, stable,
                                                      data["samples"], ready=ready)
                if candidate is not None:
                    data["samples"].append({"split": split, "point_camera_m": candidate.camera_point.tolist(),
                                            "base_from_tool": candidate.base_from_tool.tolist(),
                                            "camera_timestamp_us": candidate.camera_stamp_us,
                                            "tf_timestamp_ns": candidate.pose_stamp_ns,
                                            "tips_uv": candidate.tip_pixels})
                    save_json(path, data, replace=True)
                    print(f"{split} 样本 {len(data['samples'])} 已保存", flush=True)
                    last_notice = now
                elif monitor and monitor.paused:
                    prompt = "PAUSED - P to recheck"
                elif now - last_notice >= 2:
                    print(feedback.message, flush=True)
                    last_notice = now
                view = frame.bgr.copy()
                for x, y in tips:
                    cv2.circle(view, (round(x), round(y)), 5, (50, 210, 255), 2)
                cv2.putText(view, f"{split}  samples {len(data['samples'])}  {prompt}",
                            (12, 32), cv2.FONT_HERSHEY_SIMPLEX, .65, (40, 220, 245), 2)
                cv2.putText(view, "T fit | V validation | R reselect | Q quit", (12, 62),
                            cv2.FONT_HERSHEY_SIMPLEX, .6, (40, 220, 245), 1)
                cv2.putText(view, "RS monitor | P pause/resume" if monitor else "Read only | G/H disabled",
                            (12, 91), cv2.FONT_HERSHEY_SIMPLEX, .6, (40, 220, 245), 1)
                cv2.imshow(WINDOW, view)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key in (ord("g"), ord("G"), ord("h"), ord("H")):
                print("G/H 已停用，未发送任何控制命令。", flush=True)
            if monitor and key == ord("p"):
                monitor.toggle_pause()
                print("已暂停记录，仍监测电机。" if monitor.paused else "重新检查停稳状态，请重选指尖。", flush=True)
                key = ord("r")
            if key == ord("r"):
                tracker.tips.clear()
                feedback.reset()
                stable.update(None)
            if key in (ord("t"), ord("v")):
                split = "fit" if key == ord("t") else "validation"
                stable.update(None)
    print(f"采样保存到 {path}，共 {len(data['samples'])} 个样本")
