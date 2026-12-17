#!/usr/bin/env bash
# Run from a clone on the SSD. Only the deps step uses sudo.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
runtime="$root/.runtime"
tag=b8157
commit=2943210c1eaa3fc9cc4f0ac6f0ae5f2ce2350f98
src="$runtime/llama.cpp-$tag"
build="$runtime/build-$tag"
nvcc=${CUDACXX:-/usr/local/cuda/bin/nvcc}
jobs=${JOBS:-4}
action=${1:-help}
profile=${2:-8b-q4}

fail() { echo "$*" >&2; exit 1; }

doctor() {
    uname -smr
    if [[ -r /proc/device-tree/model ]]; then tr -d '\0' </proc/device-tree/model; echo; fi
    if [[ -r /etc/os-release ]]; then grep PRETTY_NAME /etc/os-release; fi
    if [[ -r /etc/nv_tegra_release ]]; then head -n 1 /etc/nv_tegra_release; fi
    dpkg-query -W nvidia-l4t-core nvidia-jetpack 2>/dev/null || true
    if [[ -x "$nvcc" ]]; then "$nvcc" --version; else echo "未发现 $nvcc，请检查 JetPack 的 CUDA Toolkit"; fi
    free -h
    findmnt -T "$root" -o SOURCE,FSTYPE,TARGET
    df -h "$root"
    lsblk -o NAME,SIZE,MODEL,MOUNTPOINTS
    python3 --version
    python3 -c 'import cv2,numpy; print("OpenCV",cv2.__version__,"NumPy",numpy.__version__)' || echo "请安装 python3-opencv python3-numpy"
    if command -v nvpmodel >/dev/null; then nvpmodel -q || echo "可用 sudo nvpmodel -q 查看功耗模式"; fi
    if command -v v4l2-ctl >/dev/null; then v4l2-ctl --list-devices || true; fi
}

platform_check() {
    [[ "$(uname -m)" == aarch64 && -r /etc/nv_tegra_release ]] || fail "此步骤仅用于 Jetson ARM64。"
    [[ -x "$nvcc" ]] || fail "未找到 $nvcc。请先安装配套的 CUDA Toolkit 或指定 CUDACXX。"
    [[ "$jobs" =~ ^[1-9][0-9]*$ ]] || fail "JOBS 需要为正整数。"
    df -h "$root"
    if [[ "$(findmnt -no SOURCE -T "$root")" == /dev/mmcblk* ]]; then
        echo "提示，当前仓库位于 eMMC。建议先将仓库放到已挂载的 SSD。" >&2
    fi
}

deps() {
    sudo apt-get update
    sudo apt-get install -y --no-install-recommends build-essential cmake git curl ca-certificates \
        libssl-dev python3 python3-numpy python3-opencv v4l-utils
}

build_server() {
    mkdir -p "$runtime"
    if [[ ! -d "$src" ]]; then
        git clone --depth 1 --branch "$tag" https://github.com/ggml-org/llama.cpp.git "$src"
    fi
    [[ -d "$src/.git" && "$(git -C "$src" rev-parse HEAD)" == "$commit" ]] || fail "源码版本不符，请检查 $src"
    git -C "$src" diff --quiet HEAD -- || fail "llama.cpp 源码已有本地改动，请检查 $src"
    cmake -S "$src" -B "$build" -DCMAKE_BUILD_TYPE=Release \
        -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 -DCMAKE_CUDA_COMPILER="$nvcc" \
        -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_SERVER=ON
    cmake --build "$build" --target llama-server llama-bench --parallel "$jobs"
    "$build/bin/llama-server" --version
    "$build/bin/llama-server" --list-devices
}

case "$action" in
    doctor) doctor ;;
    setup)
        platform_check
        python3 -c 'import sys; from bayhack.weights import PROFILES; sys.exit(0 if sys.argv[1] in PROFILES else "无效模型，请用 list 查看")' "$profile"
        deps
        python3 -m unittest discover -s tests -v
        build_server
        python3 -m bayhack.weights pull "$profile"
        ;;
    build) platform_check; build_server ;;
    list) python3 -m bayhack.weights list ;;
    pull|verify) python3 -m bayhack.weights "$action" "$profile" ;;
    serve) exec python3 -m bayhack.weights serve "$profile" --server "$build/bin/llama-server" ;;
    help|-h|--help)
        echo "bash scripts/jetson.sh {doctor|setup|build|list|pull|verify|serve} [8b-q4]"
        ;;
    *) fail "命令无效。用 bash scripts/jetson.sh help 查看。" ;;
esac
