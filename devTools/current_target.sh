#!/usr/bin/env bash
# build 和 run 共用同一份映射。只接受工程内现存的文件，不能仅凭文件名启动实车。
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)" || exit 1
FILE="${1:-}"
[[ "$FILE" = /* ]] || FILE="$ROOT/$FILE"
FILE="$(realpath "$FILE")" || exit 1
if [[ ! -f "$FILE" || "$FILE" != "$ROOT/"* ]]; then
    echo "!! 请选择本工程内现有的源文件：${1:-无活动文件}" >&2
    exit 1
fi
REL_FILE="${FILE#"$ROOT/"}"

resolve_target() {
    # 根 CMakeLists.txt 中每个入口一行：add_executable(目标 源文件)
    TARGET="$(awk -F '[()[:space:]]+' -v src="$REL_FILE" '
        /^add_executable\(/ && $3 == src { print $2; exit }
    ' "$ROOT/CMakeLists.txt")" || exit 1
    if [[ -n "$TARGET" ]]; then
        echo "==> $REL_FILE 对应目标：$TARGET"
    elif [[ "$REL_FILE" =~ ^((vision|hardware|tools)/.+|src/(RobotDebug|FrameTiming))\.(cpp|hpp)$ ]]; then
        TARGET=rb_auto_aim_debug
        echo "==> $REL_FILE 是库代码，选择实车自瞄程序：$TARGET"
    else
        echo "!! $REL_FILE 没有对应的可执行目标" >&2
        exit 1
    fi
}
