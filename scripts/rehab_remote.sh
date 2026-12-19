#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    exec /usr/bin/python3 -m bayhack.rehab_remote "$@"
fi

python=.runtime/hand-venv/bin/python
if [[ ! -x "$python" ]]; then
    echo "缺少手部环境。请先运行 bash scripts/jetson.sh hand-setup" >&2
    exit 1
fi
source "${BAYHACK_ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "${BAYHACK_ARM_SETUP:-$HOME/rebotarm_ros2/install/setup.bash}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
exec "$python" -m bayhack.rehab_remote "$@"
