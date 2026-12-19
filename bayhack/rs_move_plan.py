"""B601-RS 单段关节目标的离线正运动学预检。

假定 base_link 的 z=0 是安装面。仅检查关节直线上离散采样的连杆与工具
原点，无法判断实体自碰撞、相机、线缆和工位净空或推断控制器的实际轨迹。
"""
import math

import numpy as np

from .calibration_plan import _link_frames, frames
from .rehab_plan import _check_segment, _positions
from .rs import Motion, feedback_pose, require
from .rs_limits import check_duration


_STEP_RAD = .01
_ORIGINS = ("base_link", *(f"link{i}" for i in range(1, 7)), "gripper_end")


def _geometry(start, end, *, measured_start=None):
    peak = max(abs(a - b) for a, b in zip(start[:6], end[:6]))
    samples = math.ceil(peak / _STEP_RAD) + 1
    path = np.linspace(start[:6], end[:6], samples)
    # frames validates a virtual gripper opening, but its six-axis transform
    # is independent of that opening. Only the FK input gets a placeholder.
    chain = [frames((*q, 0.)) for q in path]
    if measured_start is not None and tuple(measured_start[:6]) != tuple(start[:6]):
        # Also check the physical encoder pose before the small correction to
        # the legal first waypoint. The correction is shorter than one FK step.
        require(feedback_pose(measured_start) == tuple(start), "实测零位与轨迹起点不匹配")
        chain.insert(0, _link_frames(measured_start[:6]))
        samples += 1
    chain = np.asarray(chain)
    require(chain.shape == (samples, len(_ORIGINS), 4, 4) and np.isfinite(chain).all(),
            "正运动学返回的连杆位姿不完整或数值非法")
    rotations = chain[:, :, :3, :3]
    require(np.allclose(chain[:, :, 3], (0, 0, 0, 1), atol=1e-8, rtol=0)
            and np.allclose(rotations.swapaxes(-1, -2) @ rotations, np.eye(3), atol=1e-8, rtol=0)
            and np.allclose(np.linalg.det(rotations), 1., atol=1e-8, rtol=0),
            "正运动学返回的连杆位姿不是刚体变换")

    heights = chain[:, 1:, 2, 3] * 1000
    i, j = np.unravel_index(heights.argmin(), heights.shape)
    lowest = float(heights[i, j])
    require(lowest >= 0, f"第 {i+1}/{samples} 个采样点的 {_ORIGINS[j+1]} 原点低于基座安装面，"
                         f"z = {lowest:.4f} mm（假定 base_link 的 z=0 为安装面）")

    xyz = chain[:, -1, :3, 3] * 1000
    relative = rotations[0, -1].T @ rotations[-1, -1]
    angle = math.acos(np.clip((np.trace(relative) - 1) / 2, -1., 1.))
    return {
        "start_xyz_mm": xyz[0].tolist(),
        "end_xyz_mm": xyz[-1].tolist(),
        "min_height_mm": lowest,
        "rotation_deg": math.degrees(angle),
        "samples": samples,
        "path_mm": float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()),
    }


def plan_move(positions, target_rad, seconds, *, measured=False, allow_stationary=False) -> tuple[Motion, dict]:
    """Validate a measured seven-motor start and an explicit six-joint target."""
    start = _positions(feedback_pose(positions) if measured else positions)
    require(isinstance(target_rad, (list, tuple)) and len(target_rad) == 6,
            "目标须按 joint1 到 joint6 输入六个 rad 值，不含夹爪")
    end = _positions((*target_rad, start[6]))
    if allow_stationary:
        check_duration(start, end, seconds)
    else:
        _check_segment(start, end, seconds)
    geometry = _geometry(start, end, measured_start=positions) if measured else _geometry(start, end)
    return Motion("rehab", start, end, seconds), geometry
