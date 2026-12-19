#!/usr/bin/env bash
# Entry point used by both the native executable and source development.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

# Offline development and self-test need neither ROS nor the robot workspace.
offline=0
for argument in "$@"; do
    case "$argument" in --simulate|--self-test|-h|--help) offline=1 ;; esac
done
if (( ! offline )); then
    ros_setup=${BAYHACK_ROS_SETUP:-/opt/ros/humble/setup.bash}
    arm_setup=${BAYHACK_ARM_SETUP:-$HOME/rebotarm_ros2/install/setup.bash}
    for setup in "$ros_setup" "$arm_setup"; do
        if [[ ! -r "$setup" ]]; then
            message="缺少 ROS 环境 $setup。可设置 BAYHACK_ROS_SETUP / BAYHACK_ARM_SETUP，或使用 --simulate。"
            echo "$message" >&2
            if command -v zenity >/dev/null; then zenity --error --text="$message"; fi
            exit 1
        fi
        source "$setup"
    done
fi
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
python=${BAYHACK_PYTHON:-/usr/bin/python3}
if ! "$python" -c 'import numpy, tkinter' 2>/dev/null; then
    message="桌面依赖缺失。请安装 python3-numpy 和 python3-tk，或检查 BAYHACK_PYTHON。"
    echo "$message" >&2
    if command -v zenity >/dev/null; then zenity --error --text="$message"; fi
    exit 1
fi
exec "$python" -m bayhack.desktop "$@"
