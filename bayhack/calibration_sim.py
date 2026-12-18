"""Synthetic RGB-D imagery for the offline B601 calibration rehearsal.

The image generator owns its camera extrinsics. The tracker sees BGR and depth
only. Neither true 3D points nor projected tips are passed into the solver.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .calibration_plan import frames, fk, interpolate
from .rgbd import Camera


WIDTH, HEIGHT = 640, 480
RATE = 30
# Fixed synthetic texture on each inner finger, offset from gripper_end.
TIP_CENTER = np.array([-.009, .0005, .002])


@dataclass(frozen=True)
class SyntheticFrame:
    bgr: np.ndarray
    depth_m: np.ndarray
    timestamp: float
    stamp_ns: int
    transform: np.ndarray
    gripper: float
    centers: tuple
    moving: bool


def _tips(tool, opening):
    spread = tool[:3, 1] * (.010 * opening + .000073385)
    center = tool[:3, 3] + tool[:3, :3] @ TIP_CENTER
    return np.array([center - spread, center + spread])


def _view(points):
    # Choose one fixed virtual viewpoint for the entire sweep. Avoid views
    # looking along the line between the two fingers.
    poses = [p.q for p in points]
    for a, b in zip(points, points[1:]):
        poses.extend(interpolate(a.q, b.q, t) for t in (.25, .5, .75))
    joints = np.array([[m[:3, 3] for m in frames(q)] for q in poses])
    pairs = np.array([_tips(fk(q), q[6]) for q in poses])
    cloud = np.vstack((joints.reshape(-1, 3), pairs.reshape(-1, 3)))
    center = (cloud.min(axis=0) + cloud.max(axis=0)) / 2
    best = None
    for azimuth in (46, 28, 62, -36, 10, 90, -70, 145, -135, 178):
        for elevation in (28, 46, 15, 68):
            a, e = np.deg2rad([azimuth, elevation])
            right = np.array([math.sin(a), math.cos(a), 0])
            axis = np.array([-math.cos(a)*math.cos(e), math.sin(a)*math.cos(e), -math.sin(e)])
            rotation = np.vstack((right, np.cross(axis, right), axis))
            local = (cloud - center) @ rotation.T
            z = 1.15 + local[:, 2]
            slopes = local[:, :2] / z[:, None]
            span = np.maximum(np.ptp(slopes, axis=0), .001)
            f = min((WIDTH-104)/span[0], (HEIGHT-100)/span[1], 1250)
            uv = slopes[-len(poses)*2:].reshape(-1, 2, 2)
            gap = np.linalg.norm(uv[:, 0] - uv[:, 1], axis=1).min() * f
            # Prefer enough separation first, then an oblique view of the arm.
            score = min(gap, 29) - abs(azimuth-46)*.018 - abs(elevation-28)*.03 + f*.001
            if best is None or score > best[0]:
                offset = [WIDTH/2, HEIGHT/2] - f * (slopes.min(axis=0)+slopes.max(axis=0))/2
                best = (score, gap, rotation, f, offset)
    _, gap, rotation, focal, (cx, cy) = best
    if gap < 21:
        raise ValueError("合成视角下两指过近或有遮挡，请在虚拟示教器中检查固定开度和朝向")
    matrix = np.array([[focal, 0, cx], [0, focal, cy], [0, 0, 1.]])
    return Camera(WIDTH, HEIGHT, matrix, np.zeros(5)), rotation, np.array([0, 0, 1.15])-rotation@center


class Simulator:
    synthetic = True

    def __init__(self, plan, *, tracking_count=None, tracking_start=0):
        self.plan = plan
        # Only the tracked sweep determines the viewpoint. Both the approach
        # and the subsequent fold can have closed or off-screen fingers.
        self.tracking_start = tracking_start
        self.tracking_count = len(plan) if tracking_count is None else tracking_count
        if (type(tracking_start) is not int or type(self.tracking_count) is not int
                or not 0 <= tracking_start < self.tracking_count <= len(plan)):
            raise ValueError("虚拟跟踪区间须包含至少一个有效点位")
        self.camera, self._r, self._t = _view(plan[tracking_start:self.tracking_count])
        self.profile = {"synthetic": True, "serial": "VIRTUAL-B601", "K": self.camera.matrix.tolist(),
                        "distortion": [0]*5, "color": [WIDTH, HEIGHT, RATE, "SIM"]}
        self._clock = 0
        self._index = self._step = self._steps = 0
        self._rng = np.random.default_rng(413)
        self._textures = []
        for _ in range(2):
            pattern = self._rng.choice([40, 220], (6, 6)).astype("uint8")
            patch = cv2.resize(pattern, (17, 17), interpolation=cv2.INTER_NEAREST)
            self._textures.append(cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR))
        self._background = self._grid()

    def _project(self, xyz):
        camera = np.asarray(xyz) @ self._r.T + self._t
        homogeneous = camera @ self.camera.matrix.T
        return homogeneous[..., :2] / homogeneous[..., 2, None]

    def _grid(self):
        image = np.empty((HEIGHT, WIDTH, 3), np.uint8)
        image[:] = (246, 244, 240)
        for i in range(-20, 21):
            v = .05 * i
            for line in ([(v, -.95, 0), (v, .95, 0)], [(-.95, v, 0), (.95, v, 0)]):
                ends = np.array(line)
                if (ends @ self._r[2] + self._t[2]).min() <= .03:
                    continue
                a, b = np.rint(self._project(ends)).astype(int)
                cv2.line(image, tuple(a), tuple(b), (232, 227, 221) if i % 5 else (221, 216, 205), 1, cv2.LINE_AA)
        return image

    def advance(self, index):
        """Start the next simulated segment in plan order."""
        if index != self._index+1 or index >= len(self.plan):
            raise ValueError("虚拟点位顺序错误")
        a, b = self.plan[index-1], self.plan[index]
        self._index, self._step = index, 0
        # The renderer may oversample fast segments. Preserve their duration.
        path = [self._project(_tips(fk(interpolate(a.q, b.q, i/16)), a.q[6])) for i in range(17)]
        peak = np.linalg.norm(np.diff(path, axis=0), axis=2).max()
        self._steps = max(math.ceil(a.seconds * RATE), math.ceil(peak * 16 / 4))

    def _render(self, q):
        links = frames(q)
        tool = links[-1]
        xyz = _tips(tool, q[6])
        uv = np.rint(self._project(xyz)).astype(int)
        # advance() selects the destination before the motion begins. Do not
        # expose clickable targets while still approaching the first sample.
        tracking = (self.tracking_start <= self._index < self.tracking_count
                    and (self._index > self.tracking_start or self._step == self._steps))
        if tracking and (np.any(uv < 12) or np.any(uv >= (WIDTH-12, HEIGHT-12))
                or np.linalg.norm(uv[0]-uv[1]) < 20):
            raise ValueError("虚拟相机无法同时观测两个指尖，请调整点位或固定开度")
        image = self._background.copy()
        depth = np.zeros((HEIGHT, WIDTH), np.float32)
        joints = self._project([m[:3, 3] for m in links])
        joints = [tuple(p) for p in np.rint(joints).astype(int)]
        steel, dark, green = (198, 185, 164), (76, 63, 49), (83, 192, 162)
        aa = cv2.LINE_AA

        def rod(a, b, width, finish):
            cv2.line(image, a, b, dark, width+4, aa)
            cv2.line(image, a, b, finish, width, aa)

        cv2.ellipse(image, joints[0], (38, 13), 0, 0, 360, (108, 99, 86), -1, aa)
        for j, width in enumerate((33, 24, 21, 21, 15, 13)):
            rod(joints[j], joints[j+1], width, green if j in (2, 3) else steel)
            if j:
                cv2.circle(image, joints[j], width//2+6, dark, -1, aa)
                cv2.circle(image, joints[j], width//2+2, (225, 219, 208), -1, aa)
                cv2.circle(image, joints[j], width//2-2, (124, 112, 99), -1, aa)
        roots = np.rint(self._project(xyz-.065*tool[:3, 0])).astype(int)
        rod(joints[6], tuple(np.rint(np.mean(roots, axis=0)).astype(int)), 17, steel)
        rod(tuple(roots[0]), tuple(roots[1]), 12, green)
        for a, b in zip(roots, uv):
            rod(tuple(a), tuple(b), 10, (101, 88, 75))
        if not tracking:
            return image, depth, tool, ()
        centers = tuple((int(x), int(y)) for x, y in uv)
        for i, (x, y) in enumerate(centers):
            cv2.rectangle(image, (x-9, y-9), (x+9, y+9), dark, -1)
            image[y-8:y+9, x-8:x+9] = self._textures[i]
            z = xyz[i] @ self._r[2] + self._t[2]
            depth[y-8:y+9, x-8:x+9] = z + self._rng.normal(0, .00025, (17, 17))
        return image, depth, tool, centers

    def read(self):
        current = self.plan[self._index]
        if self._step < self._steps:
            self._step += 1
            prev = self.plan[self._index-1]
            self._clock += prev.seconds/self._steps
            q = interpolate(prev.q, current.q, self._step/self._steps)
        else:
            self._clock += 1/RATE
            q = current.q
        image, depth, transform, centers = self._render(q)
        return SyntheticFrame(image, depth, self._clock, round(self._clock*1e9), transform, q[6],
                              centers, self._step < self._steps)
