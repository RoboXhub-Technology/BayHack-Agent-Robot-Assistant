"""Shared automatic sampling logic. Only the transport can issue a real Action."""
from copy import copy
from dataclasses import asdict
from uuid import uuid4

import numpy as np

from .calibration_plan import fk
from .calibration_session import matches
from .handeye import SCHEMA, save_json
from .handeye_samples import Observation, StableSamples, new_pose
from .rgbd import MAX_FRAME_AGE_S
from .rs import require
from .sequence_arm import MOVE_TIMEOUT
from .tip_tracking import MAX_GAP_S, TipTracker

SAMPLE_TIMEOUT = 10.0


class CaptureSequence:
    """One initial pair, one committed observation per sampling waypoint.

    step() emits the next path index at most once. The caller must abort on
    exceptions, including rejection or a failed write, never skip/retry a leg.
    """
    def __init__(self, route, camera, profile, out, *, synthetic=False):
        self.route, self.camera, self.out = route, camera, out
        self.path = route.all_points
        self.targets = [fk(point.q) for point in self.path]
        self.sample_names = {p.name for p in route.points}
        self.fold_start = route.fold_start
        self.state, self.index = ("parked" if route.sample_start else "select"), 0
        self.tips, self.tracker, self.stable = [], TipTracker(), StableSamples()
        self.result = self.deadline = self.last_ok = None
        self.can_start = self.can_unfold = False
        self.last_device = self.last_tf = -1
        self.epoch = None
        self.notice = "Checking folded pose" if route.sample_start else "Click both tips"
        self.data = {"schema": SCHEMA, "units": "m", "camera": dict(profile),
                     "base_frame": "base_link", "tool_frame": "gripper_end",
                     "source": "simulation" if synthetic else "rs-sequence", "synthetic": synthetic,
                     "session_id": uuid4().hex, "fit_count": route.fit_count,
                     "plan": [asdict(p) for p in route.points], "samples": [],
                     "sequence_complete": False}
        if synthetic:
            self.data["camera"]["synthetic"] = True
        if route.sample_start:
            self.data["approach"] = [asdict(p) for p in route.approach]

    @property
    def samples(self):
        return self.data["samples"]

    def reset(self):
        if self.state in ("select", "ready"):
            self.tips.clear()
            self.tracker.reset()
            self.result = self.last_ok = None
            self.can_start = False
            self.state, self.notice = "select", "Click both tips"

    def click(self, pixel):
        if self.state == "select" and len(self.tips) < 2:
            self.tips.append(pixel)
            self.notice = "Click second tip"

    def unfold(self, now):
        require(self.state == "parked" and self.can_unfold and self.index == 0
                and self.route.sample_start > 0 and 0 <= now-self.last_ok <= MAX_FRAME_AGE_S,
                "尚未确认折叠位或图像已过期")
        # Reserve the output before requesting any movement, including unfolding.
        save_json(self.out, self.data)
        self.can_unfold = False
        return self._move(now)

    def start(self, now):
        require(self.index == self.route.sample_start and self.state == "ready"
                and self.can_start and self.last_ok is not None
                and 0 <= now-self.last_ok <= MAX_FRAME_AGE_S, "首点未确认或图像已过期")
        if not self.route.sample_start:
            save_json(self.out, self.data)
        self._begin_sample(now)

    def _begin_sample(self, now):
        self.state, self.deadline = "sample", now+SAMPLE_TIMEOUT
        self.since = now
        self.min_epoch = self.epoch
        self.stable.update(None)
        self.notice = "Waiting for stable RGB-D + TF"

    def _move(self, now):
        self.index += 1
        self.deadline = now+MOVE_TIMEOUT
        if self.index <= self.route.sample_start:
            opening = self.path[self.index].q[6] != self.path[self.index-1].q[6]
            self.state, self.notice = "approach", "Opening gripper" if opening else "Unfolding - gripper closed"
        elif self.index >= self.fold_start:
            self.state, self.notice = "fold", "Closing / folding"
        else:
            self.state, self.notice = "move", "Moving - tracking only"
        return self.index

    def _approach_step(self, now, frame, transform, ready):
        """Check feedback and camera timing without tracking closed fingers."""
        self.can_unfold = False
        if self.state == "parked":
            self.notice = "Checking folded pose + RGB-D + TF"
        if frame is None or not 0 <= now-frame.received_at <= MAX_FRAME_AGE_S:
            return
        require(frame.device_us >= self.last_device, "相机时间戳倒退")
        if frame.device_us == self.last_device:
            return
        self.last_device = frame.device_us
        if transform is None or frame.host_epoch_s is None:
            return
        stamp, matrix = transform
        require(stamp >= self.last_tf, "TF 时间戳倒退")
        if stamp == self.last_tf:
            return
        self.last_tf = stamp
        if (not ready or abs(stamp*1e-9-frame.host_epoch_s) > .15
                or not matches(matrix, self.targets[self.index])):
            return
        if self.state == "parked":
            self.can_unfold = True
            self.last_ok = frame.received_at
            self.notice = "Folded - A to unfold and open"
        elif self.index < self.route.sample_start:
            return self._move(now)
        else:
            self.state, self.deadline = "select", None
            self.notice = "Click both tips"
            print(f"展开完成，已到达「{self.path[self.index].name}」并停稳。请点击两指尖，锁定后按 s 采样。", flush=True)

    def _track(self, frame):
        seeds = None
        if self.state == "select":
            if len(self.tips) != 2:
                return False
            seeds = self.tips
        # A stationary acquisition can retry a depth hole without losing the
        # verified pair. No template re-seeding or extrapolation across motion.
        fixed = self.state == "sample"
        tracker = copy(self.tracker) if fixed else self.tracker
        self.result = result = tracker.update(frame.bgr, frame.depth_m, self.camera,
                                              frame.device_us*1e-6, seeds=seeds, fixed=fixed)
        if result.ok:
            self.tracker = tracker
            self.last_ok = frame.received_at
            return True
        self.stable.update(None)
        if self.state == "move":
            require(result.tips, f"运动中失去跟踪，{result.reason}")
        elif not fixed:
            self.reset()
            print(result.reason, flush=True)
        self.notice = "Check depth / texture" if fixed else "Tracking unavailable"
        return False

    def _save(self, obs):
        require(new_pose(obs.base_from_tool, self.samples), "实测姿态重复，不能跳过点位")
        i = len(self.samples)
        point = self.route.points[i]
        require(point.name == self.path[self.index].name, "采样顺序不符")
        row = {"index": i+1, "name": point.name, "split": "fit" if i < self.route.fit_count else "validation",
               "point_camera_m": obs.camera_point.tolist(), "base_from_tool": obs.base_from_tool.tolist(),
               "tf_timestamp_ns": obs.pose_stamp_ns, "camera_timestamp_us": obs.camera_stamp_us,
               "tips_uv": obs.tip_pixels}
        saved = self.samples+[row]
        save_json(self.out, {**self.data, "samples": saved}, replace=True)
        self.data["samples"] = saved
        print(f"{row['split']} 样本 {i+1}/{len(self.route.points)} 已保存，{point.name}", flush=True)

    def step(self, now, frame, transform, arrived, *, send_ready=True):
        """Use a monotonic wall clock even if the camera or ROS stops publishing."""
        if self.state == "done":
            return
        self.can_start = False
        if self.state == "ready":
            self.notice = "Waiting for fresh RGB-D + TF"
        if self.deadline is not None:
            phase = {"approach": "展开子段", "sample": "相机采样", "move": "换姿子段", "fold": "折叠子段"}[self.state]
            require(now < self.deadline, f"{self.path[self.index].name} {phase}超时（10 秒）")
        if self.state in ("parked", "approach"):
            return self._approach_step(now, frame, transform, arrived and send_ready)
        if self.state == "fold":
            if arrived and send_ready:
                if self.index == len(self.path)-1:
                    self.state, self.deadline = "done", None
                else:
                    return self._move(now)
            return
        if self.state == "move":
            require(now-self.last_ok <= MAX_GAP_S, "换姿中彩深或指尖跟踪中断")
        if self.state == "sample" and not arrived:
            self.stable.update(None)
        if self.state == "ready" and not arrived:
            self.reset()
        if frame is None or not 0 <= now-frame.received_at <= MAX_FRAME_AGE_S:
            if self.state == "ready" and now-self.last_ok > MAX_FRAME_AGE_S:
                self.reset()
            return
        require(frame.device_us >= self.last_device, "相机时间戳倒退")
        if frame.device_us == self.last_device:
            return
        self.last_device = frame.device_us
        if not self._track(frame):
            return
        if transform is None or frame.host_epoch_s is None:
            self.notice = "Waiting for synchronized TF"
            self.stable.update(None)
            if self.state in ("select", "ready"):
                self.reset()
                self.notice = "Check TF / camera clock"
            return
        stamp, matrix = transform
        require(stamp >= self.last_tf, "TF 时间戳倒退")
        synced = abs(stamp*1e-9-frame.host_epoch_s) <= .15
        if self.state in ("select", "ready") and (not arrived or not synced):
            self.reset()
            self.notice = "Check first pose / TF"
            return
        if stamp == self.last_tf and self.state not in ("select", "ready"):
            return
        self.last_tf = stamp
        self.epoch = frame.host_epoch_s
        matched = synced and matches(matrix, self.targets[self.index])
        if self.state in ("select", "ready"):
            if not (arrived and matched):
                self.reset()
                self.notice = "Check first pose / TF"
            else:
                self.state, self.can_start = "ready", send_ready
                self.notice = "Both tips locked - S to start" if send_ready else "Both tips locked - waiting for still arm"
            return
        if self.state == "move":
            if arrived and matched:
                if self.path[self.index].name in self.sample_names:
                    self._begin_sample(now)
                elif send_ready:
                    return self._move(now)
            return
        if not matched or not arrived or frame.received_at <= self.since or stamp*1e-9 < self.min_epoch:
            if not matched:
                self.stable.update(None)
            return
        result = self.result
        sample = self.stable.update(Observation(
            frame.received_at, stamp, frame.device_us, np.mean(result.points, axis=0),
            matrix, [list(tip) for tip in result.tips]))
        self.notice = f"Stable observations {len(self.stable.window)}"
        if sample is not None and send_ready:
            self._save(sample)
            return self._move(now)

    def finish(self, positions):
        require(self.state == "done" and len(self.samples) == len(self.route.points),
                "未完成全部样本和折叠复检")
        finished = {**self.data, "sequence_complete": True, "final_rad": list(positions)}
        save_json(self.out, finished, replace=True)
        self.data = finished
