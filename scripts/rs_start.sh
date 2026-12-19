#!/usr/bin/env bash
# Two foreground sessions. Ending the interaction must never stop the driver.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

if (( $# > 1 )); then
    echo "每次只接受 controller 或 interact。" >&2
    exit 2
fi
case "${1:-}" in
    ""|-h|--help)
        echo "终端 A  bash scripts/rs_start.sh controller    启动官方 RS 控制器并使能 can2，无验证码"
        echo "终端 B  bash scripts/rs_start.sh interact      控制器就绪后复检、回零和挥手互动"
        echo "终端 B  也可单独运行 bash scripts/rs_move.sh --execute，输入六轴角度执行单段运动"
        echo "已有控制器时不要重复启动。退出终端 A 可能触发闭爪、回零及默认失能。"
        exit 0 ;;
    controller|interact) ;;
    *) echo "请用 bash scripts/rs_start.sh --help 查看用法。" >&2; exit 2 ;;
esac
readonly rs_start_action=$1
source /opt/ros/humble/setup.bash
source "$HOME/rebotarm_ros2/install/setup.bash"
set -eo pipefail
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
echo "can2  ROS_DOMAIN_ID=$ROS_DOMAIN_ID  ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"

if [[ $rs_start_action == interact ]]; then
    python=.runtime/hand-venv/bin/python
    if [[ ! -x "$python" ]]; then
        echo "手部环境缺失。请先运行 bash scripts/jetson.sh hand-setup" >&2
        exit 1
    fi
    exec "$python" -m bayhack.rs_start --channel can2
fi

# Keep the controller slot in flock so ROS children cannot inherit it.
mkdir -p "$HOME/.config/bayhack"
readonly rs_lock_busy=75
if flock --nonblock --close --conflict-exit-code "$rs_lock_busy" \
    "$HOME/.config/bayhack/controller.lock" bash -c '
        set -eo pipefail
        /usr/bin/python3 -m bayhack.rs_start --channel can2 --check-controller-start
        rs_hardware_config=$(/usr/bin/python3 -m bayhack.rs_launch profile --channel can2)
        echo "保持本终端运行。见到 reBotArmController started 后在终端 B 运行 bash scripts/rs_start.sh interact"
        echo "若只调试一段六轴动作，终端 B 单独运行 bash scripts/rs_move.sh --execute，勿同时运行两个客户端。"
        exec ros2 launch rebotarm_bringup bringup.launch.py model:=rs channel:=can2 \
            hardware_config:="$rs_hardware_config" joint_state_rate:=30.0
    '; then
    exit 0
else
    status=$?
fi
if (( status != rs_lock_busy )); then
    exit "$status"
fi
echo "控制器启动槽已占用，正在连接已有实例。"
exec /usr/bin/python3 -m bayhack.rs_connection --channel can2
