"""Stability and deduplication shared by capture and offline calibration."""
from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Observation:
    timestamp: float
    pose_stamp_ns: int
    camera_stamp_us: int
    camera_point: np.ndarray
    base_from_tool: np.ndarray
    tip_pixels: list


def still_pose(a, b):
    delta = a-b
    return np.linalg.norm(delta[:3, 3]) <= .0015 and np.linalg.norm(delta[:3, :3]) <= .014


class StableSamples:
    def __init__(self):
        self.window = deque()

    def discard_approach(self, pose):
        """In a recording the end of the move can be inside the target gate.

        Keep only the contiguous tail which is stationary relative to this
        frame. The minimum span, frame count and depth checks still apply.
        """
        for i in range(len(self.window)-1, -1, -1):
            if not still_pose(self.window[i].base_from_tool, pose):
                for _ in range(i+1):
                    self.window.popleft()
                break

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
            if np.linalg.norm(point - center) > .004 or not still_pose(item.base_from_tool, observation.base_from_tool):
                return None
        return self.window[int(np.argmin(np.linalg.norm(points - center, axis=1)))]


def similar_pose(a, b):
    delta = a-b
    return np.linalg.norm(delta[:3, 3]) < .030 and np.linalg.norm(delta[:3, :3]) < .18


def new_pose(transform, recorded):
    return not any(similar_pose(transform, np.asarray(row["base_from_tool"])) for row in recorded)
