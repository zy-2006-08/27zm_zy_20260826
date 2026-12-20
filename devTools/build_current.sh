#!/usr/bin/env bash
# 用法：bash devTools/build_current.sh <当前文件>
set -uo pipefail

source "$(dirname "${BASH_SOURCE[0]}")/current_target.sh" || exit 1
resolve_target
if [[ -n "${RUN_CURRENT_DRY:-}" ]]; then
    echo "[dry-run] 将编译 build/$TARGET"
    exit 0
fi

# build/ 不存在说明还没 cmake 配置过，先配一次。
# 直接 make 会报 "No such file or directory"，对新克隆的仓库不友好。
if [ ! -f "$ROOT/build/Makefile" ]; then
    echo "==> build/ 未配置，先跑 cmake"
    cmake -S "$ROOT" -B "$ROOT/build" || exit 1
fi

exec make -C "$ROOT/build" "$TARGET" -j"$(nproc)"
