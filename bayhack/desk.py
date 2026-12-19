"""Camera-only virtual gripper targets and voluntary wrist lift above a fixed table."""
import math
import random

import numpy as np

from .desk_plane import fit_plane


RADIUS = .078
MAX_GAP_MS = 250
EPS_MM = 1e-9  # Preserve inclusive limits after converting metres to millimetres.


def _point(camera, landmark):
    if (landmark is None or len(landmark) != 3 or landmark[2] is None
            or not all(math.isfinite(x) for x in landmark) or not 0 < landmark[2] < 5000):
        return None
    x, y, depth = landmark
    if not (0 <= x <= 1 and 0 <= y <= 1):
        return None
    point = camera.ray((x * (camera.width - 1), y * (camera.height - 1))) * depth
    return point if np.isfinite(point).all() else None


class DeskSession:
    """Only receives real RGB-D observations. No base transform or command output."""

    def __init__(self, log, *, count=5, lift_mm=50, tolerance_mm=10, seed=None):
        self.log = log
        self.lift = lift_mm
        self.tol = tolerance_mm
        self.goals = random.Random(seed).sample(
            [(x, y) for y in (.36, .51, .65) for x in (.33, .50, .67)], count)
        self.index = 0
        self.phase = "table"
        self.plane = self.reference = self.baseline = None
        self.previous = -math.inf
        self.window = []
        self.progress = 0.
        self.palm = self.wrist = self.wrist_uv = self.z_error = None
        self.last_lift = -math.inf
        self.lift_rows = 0
        self._table_ms = self._rest_ms = None
        self._palm_errors = []
        self._lift_trace = []
        self._result = None
        self.hint = "请让空桌面覆盖方框，按 S 开始。"

    @property
    def target(self):
        return self.goals[self.index] if self.phase == "palm" else None

    def snapshot(self):
        return dict(phase=self.phase, index=self.index, count=len(self.goals), target=self.target,
                    radius=RADIUS, progress=self.progress, wrist_mm=self.wrist, wrist=self.wrist_uv,
                    palm_mm=self.palm, baseline_mm=self.baseline, lift_mm=self.lift, tolerance_mm=self.tol,
                    reference_mm=self.reference, z_error_mm=self.z_error, hint=self.hint,
                    result=self._result)

    def _record(self, event):
        """Only summarize successfully persisted events. Never include a camera profile."""
        self.log.record(event)
        kind, ms = event["kind"], event["ms"]
        if kind == "table":
            self._table_ms = ms
        elif kind == "palm":
            self._palm_errors.append(event["optical_z_error_mm"])
        elif kind == "rest":
            self._rest_ms = ms
            self._lift_trace.append([0, 0.])
        elif kind in ("lift", "done"):
            # A final sample may coincide with a logged lift or fall between samples.
            elapsed = ms - self._rest_ms
            if elapsed > self._lift_trace[-1][0]:
                self._lift_trace.append([elapsed, event["raised_mm"]])
            if kind == "done":
                self._result = dict(count=len(self._palm_errors), raised_mm=event["raised_mm"],
                                    lateral_mm=event["lateral_mm"], baseline_mm=self.baseline,
                                    wrist_mm=event["wrist_height_mm"], target_mm=self.lift,
                                    tolerance_mm=self.tol, duration_ms=ms-self._table_ms,
                                    palm_errors_mm=self._palm_errors, lift_trace=self._lift_trace)

    def _reset(self, hint):
        self.window.clear()
        self.progress = 0.
        self.hint = hint

    def _table(self, camera, profile, frame, stamp, hands):
        if hands:
            self._reset("请把手移出画面，保持框内桌面平整、无遮挡。")
            return
        try:
            plane = fit_plane(camera, frame.depth_m)
        except ValueError as exc:
            self._reset(str(exc))
            return
        if self.window and not self.window[0].agrees(plane):
            self._reset("桌面位置有变化，请固定相机。")
        self.window.append(plane)
        self.progress = len(self.window) / 5
        self.hint = f"正在测量空桌面 {len(self.window)}/5，请保持相机固定。"
        if len(self.window) == 5:
            self.plane = min(self.window, key=lambda p:p.rms_mm)
            self._record(dict(kind="table", ms=stamp, device_us=int(frame.device_us),
                              camera=profile, plane=self.plane.as_dict(), targets=self.goals))
            self.phase = "palm"
            self._reset("把一只手的掌心移入圆内，停稳后记录第一个高度。")
            print("桌面已记录。请用一只手依次对准虚拟夹爪。", flush=True)

    def _stable(self, row, field, duration):
        # Keep a real paired observation, never form a synthetic pose from multiple frames.
        if self.window:
            delta = np.asarray(row[field]) - self.window[0][field]
            if np.linalg.norm(delta) > 16:
                self.window.clear()
        self.window.append(row)
        span = row["ms"] - self.window[0]["ms"]
        self.progress = min(1., span / duration, len(self.window) / 4)
        return self.progress >= 1.

    def observe(self, camera, profile, frame, stamp, hand_count, palm, wrist, *, active=True):
        if self.phase == "done" or stamp <= self.previous:
            return
        if stamp - self.previous > MAX_GAP_MS:
            self._reset("等待连续测量。")
        self.previous = stamp
        self.wrist = self.palm = self.wrist_uv = self.z_error = None
        if not active:
            self._reset("采样暂停。")
            return
        if frame.depth_m is None:
            self._reset("等待与彩色图匹配的深度帧。")
            return
        if self.phase == "table":
            self._table(camera, profile, frame, stamp, hand_count)
            return
        if hand_count != 1 or palm is None or wrist is None:
            self._reset("画面中只保留一只完整的手，确保手腕也在画面内。")
            return
        p, w = _point(camera, palm), _point(camera, wrist)
        if p is None or w is None:
            self._reset("掌心或手腕深度无效，请稍调手的位置。")
            return
        self.palm = self.plane.height_mm(p * .001)
        self.wrist = self.plane.height_mm(w * .001)
        self.wrist_uv = wrist
        if not (-15 <= self.palm <= 450 and -15 <= self.wrist <= 450):
            self._reset("手部高度异常，请核对相机和桌面是否移动。")
            return
        row = dict(ms=stamp, device_us=int(frame.device_us), palm_uv=palm[:2], wrist_uv=wrist[:2],
                   palm_camera_mm=p.tolist(), wrist_camera_mm=w.tolist(),
                   palm_height_mm=self.palm, wrist_height_mm=self.wrist)
        if self.phase == "palm":
            self._match(camera, row, palm)
        elif self.phase == "rest":
            self._rest(row, w)
        else:
            self._lift(row, w)

    def _match(self, camera, row, palm):
        x, y = self.target
        dx, dy = (palm[0] - x) * camera.width, (palm[1] - y) * camera.height
        if math.hypot(dx, dy) > RADIUS * min(camera.width, camera.height):
            self._reset("将掌心对准圆内的虚拟夹爪中心。")
            return
        if self.reference is not None:
            # Intersect the actual target ray with a plane parallel to the desk.
            ray = camera.ray((x * (camera.width - 1), y * (camera.height - 1)))
            denom = float(self.plane.normal @ ray)
            if denom >= -1e-6:
                self._reset("靶点视线与桌面平行，请调整相机后重新采集。")
                return
            z = (self.reference - 1000 * self.plane.offset_m) / denom
            self.z_error = palm[2] - z
            if abs(self.z_error) > self.tol + EPS_MM:
                direction = "靠近" if self.z_error > 0 else "远离"
                self._reset(f"掌心向{direction}相机的方向调整约 {abs(self.z_error):.0f} mm。")
                return
        if not self._stable(row, "palm_camera_mm", 300):
            self.hint = "掌心已进入目标，请短暂停留。"
            return
        if self.reference is None:
            self.reference = self.palm
        self._record(dict(kind="palm", index=self.index + 1, target_uv=self.target,
                          reference_height_mm=self.reference, optical_z_error_mm=self.z_error, **row))
        self.index += 1
        print(f"掌心样本 {self.index}/{len(self.goals)} 已保存。", flush=True)
        if self.index == len(self.goals):
            self.phase = "rest"
            self._reset("把手自然平放在桌面中央，保持手腕可见。")
        else:
            self._reset("样本已保存，请对准下一处虚拟夹爪。")

    def _rest(self, row, w):
        x, y = row["wrist_uv"]
        if not (.30 <= x <= .70 and .32 <= y <= .73 and -8 - EPS_MM <= self.wrist <= 90 + EPS_MM):
            self._reset("把手自然平放在桌面中央，手腕也要在画面中央。")
            return
        if not self._stable(row, "wrist_camera_mm", 800):
            self.hint = "手腕平放并保持不动，正在测量起始高度。"
            return
        self.baseline = self.wrist
        self.origin = w.copy()
        self._record(dict(kind="rest", **row))
        self.phase = "lift"
        self._reset(f"请自行缓慢抬腕 {self.lift:g} mm，尽量不要横移。")
        print(f"腕部起始高度 {self.baseline:.1f} mm。请自行抬腕 {self.lift:g} mm。", flush=True)

    def _lift(self, row, w):
        delta = self.wrist - self.baseline
        lateral = float(np.linalg.norm(w - self.origin - delta * self.plane.normal))
        if lateral > 100 + EPS_MM:
            self._reset("手腕横向偏移较大，请回到刚才的位置上方。")
            return
        row.update(raised_mm=delta, lateral_mm=lateral)
        if self.lift_rows < 120 and row["ms"] - self.last_lift >= 100:
            self._record(dict(kind="lift", **row))
            self.last_lift = row["ms"]
            self.lift_rows += 1
        err = self.lift - delta
        if abs(err) > self.tol + EPS_MM:
            self._reset(f"请自行{'抬高' if err > 0 else '降低'}手腕约 {abs(err):.0f} mm。")
            return
        if not self._stable(row, "wrist_camera_mm", 350):
            self.hint = "已进入目标高度范围，请短暂停留。"
            return
        self._record(dict(kind="done", **row))
        self.phase = "done"
        self.hint = f"已保存 {self.index} 个掌心样本，实测抬腕 {delta:.1f} mm。按 Ctrl+C 退出。"
        print(f"{self.hint} 文件位于 {self.log.path}", flush=True)
