#!/usr/bin/env bash
# Jetson launcher. Never starts the controller or changes a CAN link.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

case "${1:-}" in
    --help|-h)
        echo "bash scripts/rs_wave.sh                 只预览挥手，不需要 ROS"
        echo "bash scripts/rs_wave.sh unlock          仅在检修、防护验收后复检已有锁，不运动"
        echo "bash scripts/rs_wave.sh --execute       手输确认后挥手触发一次空载腕轴动作"
        echo "真机使用 can2 和已运行的官方控制器，默认 ROS 域 42、仅本机。"
        exit 0 ;;
    ""|unlock|--execute) ;;
    *) echo "请用 bash scripts/rs_wave.sh --help 查看用法。" >&2; exit 2 ;;
esac
if (( $# > 1 )); then
    echo "不接受组合参数。复检与运动须分别执行。" >&2
    exit 2
fi
python=.runtime/hand-venv/bin/python
if [[ ! -x "$python" ]]; then
    echo "手部环境缺失。请先运行 bash scripts/jetson.sh hand-setup" >&2
    exit 1
fi
if [[ -n ${1:-} ]]; then
    source /opt/ros/humble/setup.bash
    source "$HOME/rebotarm_ros2/install/setup.bash"
    export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
    if [[ $1 == unlock ]]; then
        exec "$python" -m bayhack.rs unlock --channel can2
    fi
fi
exec "$python" -m bayhack.rs_wave "$@"
