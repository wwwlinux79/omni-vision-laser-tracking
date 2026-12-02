#!/bin/bash
# 在动态追踪中前进并实时视觉纠偏；默认使用较高起转占空比。
set -e
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec python3 "$script_dir/control.py" laser-aim --speed 0.80 --min-duty 0.65 --pitch-us 1050 "$@"
