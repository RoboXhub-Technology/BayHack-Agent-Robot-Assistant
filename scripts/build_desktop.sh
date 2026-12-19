#!/usr/bin/env bash
# Build on the target Jetson: no cross-compiled ROS/Python bundle is needed.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
root=$PWD
case "${1:-}" in
    -h|--help)
        echo "bash scripts/build_desktop.sh [--install]"
        echo "Build a native Linux executable; --install adds application and desktop shortcuts."
        exit 0 ;;
    ""|--install) ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
esac
[[ $(uname -s) == Linux ]] || { echo "请在 Jetson/Linux 上构建。" >&2; exit 1; }
cmake -S . -B .runtime/desktop-build -DCMAKE_BUILD_TYPE=Release
cmake --build .runtime/desktop-build --parallel "${JOBS:-2}"
binary="$root/.runtime/desktop-build/bayhack-arm"
"$binary" --self-test
if [[ ${1:-} == --install ]]; then
    applications="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
    mkdir -p "$applications"
    # Desktop Exec uses its own quoting rules, including %% for literal %.
    python=${BAYHACK_PYTHON:-/usr/bin/python3}
    "$python" - "$binary" "$applications/bayhack-arm.desktop" <<'PY'
from pathlib import Path
import sys
from bayhack.desktop import desktop_entry
binary, output = sys.argv[1:]
Path(output).write_text(desktop_entry(binary), encoding='utf-8')
PY
    chmod +x "$applications/bayhack-arm.desktop"
    if command -v xdg-user-dir >/dev/null; then
        desktop=$(xdg-user-dir DESKTOP)
        if [[ -d "$desktop" && "$desktop" != "$HOME" ]]; then
            cp -- "$applications/bayhack-arm.desktop" "$desktop/BayHack Arm.desktop"
            chmod +x "$desktop/BayHack Arm.desktop"
            if command -v gio >/dev/null; then
                gio set "$desktop/BayHack Arm.desktop" metadata::trusted true 2>/dev/null || true
            fi
        fi
    fi
    echo "已安装 BayHack Arm 快捷方式。源码更新后直接重启应用。"
fi
echo "可执行程序：$binary"
