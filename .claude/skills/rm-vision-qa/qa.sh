#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
unset DISPLAY WAYLAND_DISPLAY
if [[ $1 == build ]]; then
  if [[ -z ${OpenVINO_DIR:-} && -d /usr/lib/cmake/openvino2024.6.0 ]]; then
    export OpenVINO_DIR=/usr/lib/cmake/openvino2024.6.0
  fi
  cp -R quality-overlay/. .
  cat >> CMakeLists.txt <<'EOF'

add_executable(rm_board BoardCheck.cpp)
target_link_libraries(rm_board ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
EOF
  cmake -S . -B build -DWITH_RERUN=OFF -DUSE_TENSORRT=OFF -DCMAKE_BUILD_TYPE=Release
  cmake --build build --target rm_board rb_auto_aim_debug -j2
  mv build/rb_auto_aim_debug build/rm_shadow
  mkdir build/logs
  (cd build && ./rm_board --self-test)
  sha256sum build/rm_board build/rm_shadow configs/sb_long.yaml > qa.sha256
  cat qa.sha256
  echo QA_BUILT
  exit
fi
[[ $1 == board || $1 == vision ]]
sha256sum -c qa.sha256
exec 9>>"$HOME/.rm-time-check.lock"
flock -n 9 || exit 3
if pgrep -x 'rm_board|rb_auto_aim_deb|rm_shadow|rm_time_check|test_simple|capture|hik_grab|camera_tuning|detect_test|calibrate_input|GxViewer|MVS'; then
  echo '设备可能被占用'; exit 3
else
  [[ $? == 1 ]] || exit 3
fi
if [[ $1 == vision ]]; then
  port=$(awk -F'"' '/^com_port:/{print $2}' configs/sb_long.yaml)
  [[ -c $port && -r $port ]] && command -v fuser >/dev/null || exit 3
  if fuser "$port"; then echo '串口占用'; exit 3; fi
fi
cd build
mkdir "$2"
[[ ! -e shadow.bin && ! -e quality.csv && ! -e board.csv ]]
if [[ $1 == board ]]; then
  ./rm_board "$3" "$4" "$5"
  mv board.csv "$2/data.csv"
else
  RM_NAME="$3" RM_COLOR="$4" ./rm_shadow
  mv shadow.bin "$2/"
  mv quality.csv "$2/data.csv"
fi
sha256sum "$2/data.csv"
echo QA_DONE
