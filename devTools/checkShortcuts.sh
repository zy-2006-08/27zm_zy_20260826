#!/usr/bin/env bash
# 只检查目标选择，不编译、不启动相机和串口。
set -euo pipefail
cd "$(dirname "$0")/.."
export RUN_CURRENT_DRY=1
for script in devTools/{build,run}_current.sh; do
    while read -r target file; do
        result=$(bash "$script" "$file")
        [[ "$result" == *"build/$target" ]] || { echo "$script: $file -> $result" >&2; exit 1; }
    done < <(awk -F '[()[:space:]]+' '/^add_executable\(/ {print $2, $3}' CMakeLists.txt)
    for file in src/RobotMain.cpp src/RobotDebug.{cpp,hpp} src/FrameTiming.hpp vision/detection/models/YoloV8.cpp vision/tracking/ArmorTracker.hpp \
                vision/planning/AimPlanner.cpp hardware/gimbal/gimbal.cpp; do
        [[ $(bash "$script" "$file") == *build/rb_auto_aim_debug ]] || exit 1
    done
    if bash "$script" readme.md 2>/dev/null; then exit 1; fi
done
echo '快捷键目标检查通过（未启动程序）'
