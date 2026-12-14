#!/bin/bash
# 每个笔记本新终端执行source本文件，不要在SSH终端执行。
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
if [ ! -f "${TB4_NAV_LAB%/*}/tb4_demo/current.env" ]; then
 printf '请先运行 bash %q\n' "$TB4_NAV_LAB/prepare_demo.sh"
 return 1
fi
source "${TB4_NAV_LAB%/*}/tb4_demo/current.env"
