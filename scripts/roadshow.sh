#!/usr/bin/env bash
# Camera-only demo. No controller, ROS environment, or motion commands.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

if (( $# == 1 )) && [[ $1 == --help || $1 == -h ]]; then
    echo "bash scripts/roadshow.sh    仅用 Orbbec RGB-D 相机，采集 3 个掌心点并自主抬腕 30 ± 10 mm。"
    echo "在 Jetson 桌面运行。固定相机，保持机械臂停机隔离，在工作区外体验。"
    echo "首次准备手部环境和模型请运行 bash scripts/jetson.sh hand-setup"
    echo "浏览器按 S 采空桌，完成后可导出 SVG 成绩图。终端按 Ctrl+C 释放相机。"
    exit 0
fi
if (( $# )); then
    echo "路演模式参数固定。用 bash scripts/roadshow.sh --help 查看用法。" >&2
    exit 2
fi

python=.runtime/hand-venv/bin/python
model=.runtime/hand-models/hand_landmarker.task
if [[ ! -x "$python" ]]; then
    echo "手部环境缺失。请先运行 bash scripts/jetson.sh hand-setup" >&2
    exit 1
fi
if [[ ! -f "$model" || ! -r "$model" || ! -s "$model" ]]; then
    echo "无法读取手部模型 $model。请检查文件并运行 bash scripts/jetson.sh hand-setup" >&2
    exit 1
fi

echo "仅使用相机。清空桌面后在浏览器按 S，依次命中 3 个掌心点，手腕平放后自行抬高 30 mm。"
echo "完成后点击「导出成绩图」保存 SVG，采样记录自动写入 runs/。终端按 Ctrl+C 释放相机。"
exec "$python" -m bayhack.stage --desk --count 3 --lift-mm 30 --tolerance-mm 10
