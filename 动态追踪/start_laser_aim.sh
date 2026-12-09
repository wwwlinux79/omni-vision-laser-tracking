#!/bin/bash
# 直行时记录标记，停车后原地搜索和追踪。
set -e
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec python3 "$script_dir/control.py" laser-aim "$@"
