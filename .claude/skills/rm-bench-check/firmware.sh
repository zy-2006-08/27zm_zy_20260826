#!/bin/bash
set -euo pipefail
unset CDPATH
skill=$(cd -P -- "$(dirname -- "$0")" && pwd)
fail() { echo "FAIL: $*" >&2; exit 1; }
[[ $# == 2 && -n $1 && -n $2 ]] || fail 'usage: bash firmware.sh <firmware-repo> <new-empty-output-dir>'
repo=$(cd -P -- "$1" && pwd)
parent=$(cd -P -- "$(dirname -- "$2")" && pwd)
out=$parent/$(basename -- "$2")
cd "$repo"
[[ $(git branch --show-current) == feat/gimbal-time-sync ]] || fail 'expected feat/gimbal-time-sync'
[[ $out != "$repo"/* ]] || fail 'output must be outside firmware repo'
mkdir "$out"
mkdir "$out/build"
trap 'echo "FAIL: line $LINENO; logs: $out" >&2' ERR

{
    git log -1 --oneline
    pitch=$(sed -n '/PITCH::autoAimCalc()/,/^}/p' Control/Pitch.cpp)
    if grep -Eq '^[[:space:]]*return[[:space:]]+0;' <<< "$pitch"; then
        echo 'Mechanical test BLOCKED: Control/Pitch.cpp PITCH::autoAimCalc() returns 0 (zero pitch torque).'
    else
        echo 'Mechanical test BLOCKED: review Control/Pitch.cpp PITCH::autoAimCalc() manually.'
    fi
    grep -E '^#define[[:space:]]+GIMBAL_UPLINK_VERSION[[:space:]]+2[[:space:]]*$' RM2023_Lib_V1.2/communication.h
    for mode in Debug Release; do
        dir=$out/build/$mode
        echo "$mode: $out/$mode.log"
        cmake --preset "$mode" -B "$dir" > "$out/$mode.log" 2>&1
        cmake --build "$dir" >> "$out/$mode.log" 2>&1
        base=$dir/twitch_gimbal
        for file in "$base".{elf,hex,bin}; do
            [[ -s $file ]] || fail "missing or empty: $file"
        done
        # sync_pending exists only in communication.c's V2 branch.
        arm-none-eabi-nm -C "$base.elf" | grep -E ' [bB] sync_pending$'
        arm-none-eabi-size "$base.elf"
        shasum -a 256 "$base".{elf,hex,bin}
        echo "$mode V2 PASS"
    done
    host_flags=(-std=c++17 -DSTM32F405xx -DUSE_HAL_DRIVER -ICore/Inc
        -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F4xx/Include
        -IDrivers/CMSIS/Include -IMath_Lib -IIMU_Lib -IRM2023_Lib_V1.2 -Wl,-dead_strip -x c++)
    clang++ "${host_flags[@]}" "$skill/CheckFrames.cpp" RM2023_Lib_V1.2/communication.c \
        -o "$out/build/check_frames" > "$out/check_frames.log" 2>&1
    clang++ "${host_flags[@]}" tests/pose_time.cpp RM2023_Lib_V1.2/{RM_Lib.cpp,communication.c} \
        -o "$out/build/pose_time" > "$out/pose_time.log" 2>&1
    (cd "$out/build" && ./pose_time) >> "$out/pose_time.log" 2>&1
    echo 'Software PASS: Debug + Release V2, pose_time PASS'
} | tee "$out/summary.log"
