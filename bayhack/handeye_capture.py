"""Track two user-seeded tip features and auto-record only stable observations."""
from contextlib import ExitStack
import time
from uuid import uuid4

import cv2
import numpy as np

from .handeye import MIN_FIT, MIN_VALIDATION, SCHEMA, save_json
from .handeye_samples import Observation, StableSamples, new_pose
from .orbbec import capture_slot
from .rgbd import LatestRgbdFrames, RgbdCamera
from .robot_tf import RobotTF
from .sample_feedback import SampleFeedback

WINDOW = "BayHack markerless hand-eye"
QUICK_TOTAL = MIN_FIT + MIN_VALIDATION


def _quick_progress(count):
    return f"Fit {min(count, MIN_FIT)}/{MIN_FIT}   Validation {max(0, count-MIN_FIT)}/{MIN_VALIDATION}"


def _quick_abort(key, shown):
    if key in (27, ord("q"), ord("Q")):
        return True
    if not shown:
        return False  # The first RGB-D poll can time out before the first imshow().
    try:
        return cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1
    except cv2.error:
        return True  # Some backends discard the window handle immediately on close.


def _close_window(error_type, *_):
    try:
        cv2.destroyWindow(WINDOW)
    except cv2.error:
        if error_type is None:
            raise  # On abort, preserve the original error, including Ctrl+C.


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


def capture_session(path, base_frame, tool_frame, *, ip=None, serial=None, gravity_channel=None,
                    monitor_channel=None, quick=False):
    if gravity_channel is not None:
        raise ValueError("--gravity-assist 已停用。官方启动会短暂失能，有坠落风险。")
    if quick and not monitor_channel:
        raise ValueError("--quick 需要 --rs-monitor")
    if path.exists() or path.is_symlink():
        raise FileExistsError(f"采样文件已存在 {path}，请给本次采样取新文件名")
    tracker, stable, feedback = TipTracker(), StableSamples(), SampleFeedback()
    split = "fit"
    last_frame_time = None
    with ExitStack() as stack:
        monitor = node = None
        if quick:
            # Detect a local preview before monitored_capture creates its safety latch.
            stack.enter_context(capture_slot())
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
        stack.push(_close_window)
        save_json(path, data)
        cv2.setMouseCallback(WINDOW, tracker.click)
        notice = "只读采样。G/H 已停用，不会切换模式或回位。请勿推拉处于位置保持的机械臂。"
        if quick:
            print(f"{notice}依次点两个指尖。前 {MIN_FIT} 个姿态拟合，后 {MIN_VALIDATION} 个独立验证。"
                  "请覆盖不同深度、高度和末端朝向。自动分组，T/V 无效，R 重选。"
                  "采满后自动结束监测并求解。Q 或 Esc 提前中止会保留动作锁。", flush=True)
        else:
            print(notice + "依次点两个指尖，T 拟合，V 验证，R 重选，Q 退出。", flush=True)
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
                    if quick:
                        split = "fit" if len(data["samples"]) < MIN_FIT else "validation"
                    data["samples"].append({"split": split, "point_camera_m": candidate.camera_point.tolist(),
                                            "base_from_tool": candidate.base_from_tool.tolist(),
                                            "camera_timestamp_us": candidate.camera_stamp_us,
                                            "tf_timestamp_ns": candidate.pose_stamp_ns,
                                            "tips_uv": candidate.tip_pixels})
                    save_json(path, data, replace=True)
                    print(f"{split} 样本 {len(data['samples'])} 已保存", flush=True)
                    if quick:
                        count = len(data["samples"])
                        if count == MIN_FIT:
                            print("拟合组已满。接下来请用未采过的姿态做独立验证。", flush=True)
                        next_step = ("正在复检机械臂状态。" if count == QUICK_TOTAL else
                                     "按 p 暂停，确认 PAUSED 后再通过已验收流程换姿。")
                        print(f"{_quick_progress(count)}。{next_step}", flush=True)
                    last_notice = now
                elif monitor and monitor.paused:
                    prompt = "PAUSED - P to recheck"
                elif now - last_notice >= 2:
                    print(feedback.message, flush=True)
                    last_notice = now
                view = frame.bgr.copy()
                for x, y in tips:
                    cv2.circle(view, (round(x), round(y)), 5, (50, 210, 255), 2)
                count = len(data["samples"])
                progress = _quick_progress(count) if quick else f"{split}  samples {count}"
                cv2.putText(view, f"{progress}  {prompt}",
                            (12, 32), cv2.FONT_HERSHEY_SIMPLEX, .65, (40, 220, 245), 2)
                controls = ("Auto split | R reselect | Q abort" if quick else
                            "T fit | V validation | R reselect | Q quit")
                cv2.putText(view, controls, (12, 62),
                            cv2.FONT_HERSHEY_SIMPLEX, .6, (40, 220, 245), 1)
                hint = "RS monitor | P pause/resume" if monitor else "Read only | G/H disabled"
                if quick:
                    hint = "PAUSED | P after IDLE and still" if monitor.paused else "P to pause before pose change"
                cv2.putText(view, hint, (12, 91), cv2.FONT_HERSHEY_SIMPLEX, .6, (40, 220, 245), 1)
                cv2.imshow(WINDOW, view)
            key = cv2.waitKey(1) & 0xFF
            if quick:
                # Abort inside monitored_capture so its abnormal-exit latch is retained.
                if _quick_abort(key, last_frame_time is not None):
                    raise ValueError(f"快速采样中止，已保存 {len(data['samples'])}/{QUICK_TOTAL}，"
                                     f"未求解，保留动作锁。样本见 {path}")
                if len(data["samples"]) == QUICK_TOTAL:
                    break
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
            if not quick and key in (ord("t"), ord("v")):
                split = "fit" if key == ord("t") else "validation"
                stable.update(None)
    print(f"采样保存到 {path}，共 {len(data['samples'])} 个样本")
    if quick:
        return data
