#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "运行 bash scripts/test_rs_arm.sh [inspect_pose|retreat] [--example|--preview|--execute]"
    echo "默认离线预览 inspect_pose 示例。--preview 读取本机示教配置，--execute 直接执行，无验证码。"
}

motion=${1:-inspect_pose}
if [[ "$motion" == --help || "$motion" == -h ]]; then
    usage
    exit 0
fi
if (( $# > 2 )) || [[ "$motion" != inspect_pose && "$motion" != retreat ]]; then
    usage >&2
    exit 2
fi

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
case "${2:---example}" in
    --example) exec python3 -m bayhack.rs preview --example --skill "$motion" ;;
    --preview) exec python3 -m bayhack.rs preview --skill "$motion" ;;
    --execute) exec python3 -m bayhack.rs execute "$motion" --verify-motion ;;
    *) usage >&2; exit 2 ;;
esac
