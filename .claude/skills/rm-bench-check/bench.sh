#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
unset DISPLAY WAYLAND_DISPLAY
if [[ $1 == build ]]; then
  if [[ -z ${OpenVINO_DIR:-} && -d /usr/lib/cmake/openvino2024.6.0 ]]; then
    export OpenVINO_DIR=/usr/lib/cmake/openvino2024.6.0
  fi
  opts=(-DWITH_RERUN=OFF -DUSE_TENSORRT=OFF -DCMAKE_BUILD_TYPE=Release)
  cmake -S . -B original "${opts[@]}"
  cmake --build original --target rb_auto_aim_debug -j2
  sha256sum original/rb_auto_aim_debug
  rm original/rb_auto_aim_debug
  # 使用另一份全新构建目录，禁止复用有写串口能力的目标文件。
  cp -R overlay/. .
  cmake -S . -B build "${opts[@]}"
  cmake --build build --target rb_auto_aim_debug -j2
  mv build/rb_auto_aim_debug build/rm_shadow
  mkdir -p build/logs
  sha256sum build/rm_shadow configs/sb_long.yaml > bench.sha256
  cat bench.sha256
  echo RM_BENCH_BUILT
  exit
fi
[[ $1 == shadow ]]
sha256sum -c bench.sha256
exec 9>>"$HOME/.rm-time-check.lock"
flock -n 9 || exit 3
command -v pgrep >/dev/null && command -v fuser >/dev/null || exit 3
if pgrep -x 'rb_auto_aim_deb|rm_shadow|rm_time_check|test_simple|capture|hik_grab|camera_tuning|detect_test|calibrate_input|GxViewer|MVS'; then
  echo '设备可能被占用'; exit 3
else
  [[ $? == 1 ]] || exit 3
fi
port=$(awk -F'"' '/^com_port:/{print $2}' configs/sb_long.yaml)
[[ -c $port && -r $port ]] || exit 3
if fuser "$port"; then echo '串口占用'; exit 3; fi
cd build
[[ ! -e shadow.bin ]]
./rm_shadow
sha256sum shadow.bin
echo RM_SHADOW_DONE
