#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

for arg in "$@"; do
    case "$arg" in
        --recover|-h|--help) exec /usr/bin/python3 -m bayhack.can_diag "$@" ;;
    esac
done

# Match the documented B601-RS launch defaults while preserving an active shell's settings.
if [[ -z ${ROS_DISTRO:-} && -r /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash || echo "加载 ROS 2 Humble 失败，将继续检查 CAN。" >&2
fi
if [[ -r "$HOME/rebotarm_ros2/install/setup.bash" ]] &&
    ! /usr/bin/python3 -c 'from rebotarm_msgs.msg import ArmStatus, JointMotorState' >/dev/null 2>&1; then
    source "$HOME/rebotarm_ros2/install/setup.bash" || echo "加载 Seeed 工作区失败，将继续检查 CAN。" >&2
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
exec /usr/bin/python3 -m bayhack.can_diag "$@"
