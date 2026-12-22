#!/usr/bin/env bash
set -euo pipefail
umask 077
unset DISPLAY WAYLAND_DISPLAY
if [[ $1 == build ]]; then
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
  cmake --build build -j2
  cd build
  mkdir -p logs
  ctest --output-on-failure
  if [[ -x ./rm_motion ]]; then ./testFlowRotation; echo RM_FLOW_TEST_OK; fi
  echo RM_BUILD_DONE
  exit
fi

case "$1" in camera|listen|sync|both|motion|scene) ;; *) exit 2;; esac
exec 9>>"$HOME/.rm-time-check.lock"
flock -n 9 || { echo '另一个对时检查正在运行'; exit 3; }
command -v pgrep >/dev/null
# local mock tests rewrite the next line to a fixture tree
proc_root=/proc
if matches=$(pgrep -x 'rb_auto_aim_deb|rm_time_check|rm_motion|rm_shadow|rm_trt_probe|test_simple|capture|hik_grab|camera_tuning|detect_test|calibrate_input|GxViewer|MVS'); then
  busy=0
  for pid in $matches; do
    comm=$(cat "$proc_root/$pid/comm" 2>/dev/null) || exit 3
    ppid=$(awk '$1 == "PPid:" {print $2}' "$proc_root/$pid/status" 2>/dev/null) || exit 3
    # Jetson 内核线程 capture 的 status 只有 PPid 2、没有 Kthread 字段，不能当成占用设备的用户程序
    [[ $comm == capture && $ppid == 2 ]] || busy=1
  done
  if [[ $busy == 1 ]]; then
    echo '可能有程序正在占用设备，先人工核对'; exit 3
  fi
else
  [[ $? == 1 ]] || exit 3
fi
if [[ $1 != camera && $1 != scene ]]; then
  port=$(awk -F'"' '/^com_port:/{print $2}' configs/sb_long.yaml)
  [[ -c $port && -r $port && -w $port ]] || { echo "串口不可用: $port"; exit 3; }
  command -v fuser >/dev/null
  if fuser "$port"; then echo '串口已被占用'; exit 3; fi
fi
# MVS over SSH: non-login shells do not load the SDK installer's profile.
if [[ ( $1 == camera || $1 == both || $1 == motion || $1 == scene ) && -d /opt/MVS/lib ]]; then
  export MVCAM_SDK_PATH=${MVCAM_SDK_PATH:-/opt/MVS}
  export MVCAM_COMMON_RUNENV=${MVCAM_COMMON_RUNENV:-/opt/MVS/lib}
  export MVCAM_GENICAM_CLPROTOCOL=${MVCAM_GENICAM_CLPROTOCOL:-/opt/MVS/lib/CLProtocol}
  export ALLUSERSPROFILE=${ALLUSERSPROFILE:-/opt/MVS/MVFG}
  case $(uname -m) in
    aarch64) mvs=/opt/MVS/lib/aarch64 ;;
    x86_64) mvs=/opt/MVS/lib/64 ;;
  esac
  if [[ -d ${mvs:-} ]]; then export LD_LIBRARY_PATH="$mvs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"; fi
fi
cd build
if [[ $1 == scene ]]; then
  ./rm_motion --scene
  echo RM_SCENE_DONE
  exit
fi
if [[ $1 == motion ]]; then
  ./rm_motion
  echo RM_MOTION_DONE
  exit
fi
exec ./rm_time_check "$1" "$2"
