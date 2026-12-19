#!/usr/bin/env bash
# Single attended trajectory. The Seeed controller runs in its own terminal.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

for arg in "$@"; do
    case "$arg" in
        unlock)
            echo "unlock 已移除；当前版本不再使用持久动作锁。" >&2
            exit 2 ;;
        -h|--help)
            echo "bash scripts/rs_move.sh [--deg J1 J2 J3 J4 J5 J6 | --rad J1 J2 J3 J4 J5 J6]"
            echo "                        [--seconds 4] [--channel can2] [--execute]"
            echo "默认从官方控制器读取当前位置，按提示输入六个绝对角度（度），只读预览。"
            echo "--deg 使用度，--rad 使用弧度。用 = 保持该轴预览时的角度。"
            echo "--execute 预览后直接执行一段六轴轨迹，无验证码。请保持控制器运行。"
            exit 0 ;;
    esac
done

source /opt/ros/humble/setup.bash
source "$HOME/rebotarm_ros2/install/setup.bash"
set -eo pipefail
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
exec /usr/bin/python3 -m bayhack.rs_move "$@"
