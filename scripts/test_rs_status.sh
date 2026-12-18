#!/usr/bin/env bash
set -euo pipefail

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo "运行 bash scripts/test_rs_status.sh"
    echo "只读检查已启动的官方 B601-RS 驱动、两个 Action、七路反馈和 SocketCAN。"
    exit 0
fi
if (( $# != 0 )); then
    echo "运行 bash scripts/test_rs_status.sh" >&2
    exit 2
fi

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
status=$(python3 -m bayhack.rs status --check-actions)
printf '%s\n' "$status"
channel=$(python3 -c 'import json,sys; print(json.load(sys.stdin)["channel"])' <<<"$status")
ip -details -statistics link show dev "$channel"
