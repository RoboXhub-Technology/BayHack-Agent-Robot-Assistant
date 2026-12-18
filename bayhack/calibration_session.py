"""Sequential calibration using simulated images or synchronised recordings only."""
from pathlib import Path
from uuid import uuid4

import cv2
import numpy as np

from .calibration_plan import fk, parse_plan, validate_calibration
from .calibration_replay import Replay
from .calibration_sim import Simulator
from .handeye import SCHEMA, save_json, solve
from .handeye_samples import Observation, StableSamples, new_pose
from .tip_tracking import TipTracker


def load_plan(path, fit_count):
    with Path(path).open("rb") as file:
        raw = file.read(256 * 1024 + 1)
    if len(raw) > 256 * 1024:
        raise ValueError("点位文件超过 256 KiB")
    plan = parse_plan(raw.decode("utf-8-sig"))
    validate_calibration(plan, fit_count)
    return plan


def matches(tool, target):
    # The plan is just a reference. Never substitute FK for measured replay TF.
    return (np.linalg.norm(tool[:3, 3]-target[:3, 3]) <= .010
            and np.linalg.norm(tool[:3, :3]-target[:3, :3]) <= .070)


class Session:
    def __init__(self, path, fit_count=18, replay=None, output=None):
        self.plan = load_plan(path, fit_count)
        self.fit_count = fit_count
        self.targets = [fk(p.q) for p in self.plan]
        self.simulation = replay is None
        self.source = Simulator(self.plan) if self.simulation else Replay(replay)
        self.synthetic = self.source.synthetic
        self.frame = self._read()
        self.stable = StableSamples()
        self.tracker = TipTracker()
        self.result = self.report = None
        self._spacing = None
        self._started = self.frame.timestamp
        self.state = "select"
        self.message = "依次点击两个指尖的固定纹理点"
        self.samples = []
        session_id = uuid4().hex
        camera = dict(self.source.profile)
        if self.synthetic:
            camera["synthetic"] = True
        self.data = {"schema": SCHEMA, "units": "m", "base_frame": "base_link",
                     "tool_frame": "gripper_end", "session_id": session_id,
                     "source": "simulation" if self.simulation else "recording",
                     "synthetic": self.synthetic, "camera": camera,
                     "plan": [{"name": p.name, "q": p.q, "seconds": p.seconds} for p in self.plan],
                     "fit_count": fit_count, "samples": self.samples}
        self.folder = None
        self._output = Path(output) if output else Path("runs")

    @property
    def index(self):
        return min(len(self.samples), len(self.plan)-1)

    @property
    def finished(self):
        return self.state in ("passed", "failed", "error")

    def reselect(self, reason="请重新选择相同的两个物理点"):
        if self.finished:
            return
        if not self.samples:
            self._spacing = None
        self.stable.update(None)
        self.tracker.reset()
        self.result = None
        self.state, self.message = "select", reason

    def _read(self):
        frame = self.source.read()
        if frame is None:
            raise ValueError(f"录制结束，未完成第 {self.index+1} 个点位。请核对顺序、停留时间及 TF")
        if abs(frame.gripper-self.plan[0].q[6]) > .08:
            raise ValueError("录制中的夹爪开度与点位不一致，已中止")
        return frame

    def next_frame(self):
        """Skip an obscured recorded frame. Do not advance the target index."""
        if self.simulation or self.state != "select":
            return
        self.reselect()
        try:
            self.frame = self._read()
        except ValueError as error:
            self.state, self.message = "error", str(error)

    def _track(self, seeds=None):
        f = self.frame
        self.result = self.tracker.update(f.bgr, f.depth_m, self.source.camera, f.timestamp, seeds=seeds)
        if not self.result.ok:
            self.stable.update(None)
            self.message = self.result.reason
            if not self.result.tips:
                self.reselect(self.message)
            return False
        d = np.linalg.norm(self.result.points[0]-self.result.points[1])
        if self._spacing is None:
            self._spacing = d
        if abs(d-self._spacing) > max(.006, self._spacing*.12):
            self.reselect("与首帧指间距不符，请重新选点")
            return False
        return True

    def select(self, seeds):
        if self.state == "select" and self._track(seeds):
            self.state, self.message = "ready", "双指已锁定，可以开始"

    def start(self):
        if self.state not in ("ready", "paused"):
            return
        if not self.folder:
            folder = self._output / ("calibration-" + self.data["session_id"][:12])
            folder.mkdir(parents=True, exist_ok=False)
            save_json(folder / "samples.json", self.data)
            self.folder = folder
        self.state = "running"
        self.message = "等待当前点位稳定"

    def pause(self):
        if self.state == "running":
            self.state, self.message = "paused", "已暂停，恢复后重新累计稳定帧"
            self.stable.update(None)

    def step(self):
        if self.state != "running":
            return
        try:
            self._step()
        except (OSError, ValueError, RuntimeError, cv2.error, np.linalg.LinAlgError) as error:
            self.state, self.message = "error", str(error)

    def _step(self):
        i = self.index
        self.frame = f = self._read()
        allowance = self.plan[i-1].seconds if i else 0
        if f.timestamp-self._started > allowance + 8:
            raise ValueError(f"第 {i+1} 个点位等待超时，请核对点位顺序、姿态与深度")
        if not self._track():
            return
        if (self.simulation and f.moving) or not matches(f.transform, self.targets[i]):
            self.message = "虚拟机械臂运动中" if self.simulation else "等待录制位姿与点位匹配"
            self.stable.update(None)
            return
        if not self.simulation:
            self.stable.discard_approach(f.transform)
        sample = self.stable.update(Observation(
            f.timestamp, f.stamp_ns, round(f.timestamp*1e6), self.result.points.mean(axis=0),
            f.transform, [list(tip) for tip in self.result.tips]))
        self.message = "检查指尖深度与位姿稳定性"
        if sample is None:
            return
        if not new_pose(sample.base_from_tool, self.samples):
            raise ValueError(f"第 {i+1} 个实测姿态与已保存姿态过近")
        row = {"name": self.plan[i].name, "index": i+1, "split": "fit" if i < self.fit_count else "validation",
               "point_camera_m": sample.camera_point.tolist(), "base_from_tool": sample.base_from_tool.tolist(),
               "tf_timestamp_ns": sample.pose_stamp_ns, "camera_timestamp_us": sample.camera_stamp_us,
               "tips_uv": sample.tip_pixels}
        # Persist only complete, stable observations. Leave the last valid file
        # intact on cancellation, tracking loss or a failed write.
        save_json(self.folder / "samples.json", {**self.data, "samples": self.samples+[row]}, replace=True)
        self.samples.append(row)
        self.stable.update(None)
        self._started = f.timestamp
        if len(self.samples) == len(self.plan):
            self._finish()
        else:
            if self.simulation:
                self.source.advance(i+1)
            self.message = f"已保存第 {i+1} 个点位"

    def _finish(self):
        report = solve(self.data)
        report.update(source=self.data["source"], synthetic=self.synthetic)
        passed = report["validation_passed"]
        if self.synthetic:
            # Isolate all simulated outputs from hand_view's external calibration format.
            filename = "simulation.json"
            output = {"format": "bayhack.virtual-calibration", "synthetic": True, "report": report}
        else:
            filename = "calibration.json" if passed else "failed.json"
            output = report
        save_json(self.folder / filename, output)
        self.report = report
        self.state = "passed" if passed else "failed"
        self.message = "独立验证通过" if passed else "验证未通过，请检查覆盖范围、跟踪与深度"
        if self.synthetic:
            self.message = "仿真 · " + self.message
