#!/usr/bin/env bash
# The official controller and operator protection are managed at the station.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

live=0
for arg in "$@"; do
    case "$arg" in
        -h|--help)
            echo "bash scripts/rehab.sh [--orbbec-serial SERIAL]  仅用 Gemini 336L 和语音计分"
            echo "计分可加 --difficulty instant（即时）、easy（默认轻松）、standard（标准）"
            echo "对准时点击左下角或按 1/2/3 切档，1 为进圈即得分"
            echo "自定义示例 --hold-seconds 0.08 --radius-percent 12，停留 0 至 5 秒，半径占短边 1% 至 40%"
            echo "可加 --display-fps 15 限制窗口刷新频率，默认 20，范围 10 至 30 帧/秒"
            echo "bash scripts/rehab.sh --execute --plan FILE     真机每段须操作员点击 NEXT"
            echo "bash scripts/rehab.sh --autonomous --channel can2  真机折叠归零，得分后双手撤出画面 3 秒再自动换姿"
            echo "相机计分和登记路线模式可加 --ws-url ws://PC_IP:8000/ws/arm 接收网页关卡指令"
            echo "bash scripts/rehab.sh --mirror can2 --ws-url ws://PC_IP:8000/ws/arm  只读同步关节"
            echo "均订阅 /bayhack/voice_text，收到 停止 退出。默认 ROS 域 42、仅本机。"
            echo "首次安装手部环境用 bash scripts/jetson.sh hand-setup"
            exit 0 ;;
        --autonomous|--execute|--mirror|--mirror=*) live=1 ;;
    esac
done
python=.runtime/hand-venv/bin/python
if [[ ! -x "$python" ]]; then
    echo "缺少手部环境。请先运行 bash scripts/jetson.sh hand-setup" >&2
    exit 1
fi
source "${BAYHACK_ROS_SETUP:-/opt/ros/humble/setup.bash}"
if (( live )); then
    source "${BAYHACK_ARM_SETUP:-$HOME/rebotarm_ros2/install/setup.bash}"
fi
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
exec "$python" -m bayhack.rehab "$@"
