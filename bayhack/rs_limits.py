"""Published Seeed B601-RS limits, shared by planning and execution.

Angles: reBot-DevArm 2ee1ab7526ef9ca1efc143666f9bc5298108d0e0,
Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf.
Motion limits: reBotArmController_ROS2 4a2b31b569d7856ea310b90f24f7de82374dbc75,
src/rebotarm_moveit_config/config/joint_limits_rs.yaml.
The gripper entry is MOTOR radians from the official hardware configuration;
the URDF finger travel in metres must not be used as a motor angle.
"""
import math

LIMITS = ((-2.8, 2.8), (0, 3.14), (0, 3.14), (-1.57, 1.57),
          (-1.57, 1.57), (-3.14, 3.14), (0, 5))
MAX_VELOCITY = (1.0,) * 6
MAX_ACCELERATION = (1.0,) * 6


def check_duration(start, end, seconds):
    """Check the peak speed/acceleration of a rest-to-rest quintic segment."""
    if type(seconds) not in (int, float) or not 0 < seconds <= 2_147_483_647:
        raise ValueError("轨迹时长必须为正有限数值")
    for i, (a, b, velocity, acceleration) in enumerate(
            zip(start[:6], end[:6], MAX_VELOCITY, MAX_ACCELERATION), 1):
        distance = abs(b-a)
        if 1.875 * distance / seconds > velocity + 1e-12:
            raise ValueError(f"joint{i} 轨迹峰值速度超过 Seeed 配置 {velocity:g} rad/s，请增加时长")
        if (10 / math.sqrt(3)) * distance / seconds / seconds > acceleration + 1e-12:
            raise ValueError(f"joint{i} 轨迹峰值加速度超过 Seeed 配置 {acceleration:g} rad/s²，请增加时长")
