#!/usr/bin/env bash
# Single attended trajectory. The Seeed controller runs in its own terminal.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

for arg in "$@"; do
    case "$arg" in
        -h|--help)
            echo "bash scripts/rs_move.sh [--deg J1 J2 J3 J4 J5 J6 | --rad J1 J2 J3 J4 J5 J6]"
            echo "                        [--seconds 4] [--channel can2] [--execute]"
            echo "默认从官方控制器读取当前位置，按提示输入六个绝对角度（度），只读预览。"
            echo "--deg 使用度，--rad 使用弧度。用 = 保持该轴预览时的角度。"
            echo "--execute 预览并由现场人员确认后执行一段六轴轨迹。请保持控制器终端运行。"
            echo "bash scripts/rs_move.sh unlock  仅在排障、检修和防护验收后单独复检 can2 已有锁，不发动作。"
            exit 0 ;;
    esac
done

source /opt/ros/humble/setup.bash
source "$HOME/rebotarm_ros2/install/setup.bash"
set -eo pipefail
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
if [[ ${1:-} == unlock ]]; then
    if (( $# != 1 )); then
        echo "unlock 只能单独使用，不可组合运动参数。" >&2
        exit 2
    fi
    exec /usr/bin/python3 -m bayhack.rs unlock --channel can2
fi
exec /usr/bin/python3 -m bayhack.rs_move "$@"
