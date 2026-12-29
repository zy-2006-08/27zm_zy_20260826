#!/usr/bin/env bash
set -euo pipefail
umask 077
ulimit -c 0
unset DISPLAY WAYLAND_DISPLAY
export LD_LIBRARY_PATH="/usr/local/cuda/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ $1 == build ]]; then
  if [[ -z ${OpenVINO_DIR:-} && -d /usr/lib/cmake/openvino2024.6.0 ]]; then
    export OpenVINO_DIR=/usr/lib/cmake/openvino2024.6.0
  fi
  cp -R quality-overlay/. .
  cat >> CMakeLists.txt <<'EOF'

add_executable(rm_board BoardCheck.cpp)
target_link_libraries(rm_board ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
EOF
  trt=OFF
  if [[ -n ${2:-} ]]; then
    for f in yolov8.xml yolov8.bin tiny_resnet.onnx; do cmp "assets/$f" "$2/assets/$f"; done
    cp "$2/assets/yolov8_fp16.engine" assets/
    test -s assets/yolov8_fp16.engine
    sed -i -E '/^yolov8_(backend|engine_path):/d' configs/AutoAim.yaml
    printf '\nyolov8_backend: tensorrt\n' >>configs/AutoAim.yaml
    trt=ON
  elif [[ $(uname -m) == aarch64 ]] && ! grep -Fxq 'com_port: "/dev/null"' configs/AutoAim.yaml; then
    echo 'Jetson 视觉验收需要 --trt-project，禁止静默改用 CPU' >&2
    exit 2
  fi
  cmake -S . -B build -DWITH_RERUN=OFF -DUSE_TENSORRT="$trt" -DCUDAToolkit_ROOT=/usr/local/cuda -DCMAKE_BUILD_TYPE=Release
  cmake --build build --target rm_board rb_auto_aim_debug -j2
  mv build/rb_auto_aim_debug build/rm_shadow
  if [[ $trt == ON ]]; then
    nm -C build/rm_shadow >build/symbols
    grep -Fq 'auto_aim::YOLOV8TRT::infer(' build/symbols
  fi
  mkdir build/logs
  (cd build && ./rm_board --self-test)
  sha256sum build/rm_board build/rm_shadow configs/AutoAim.yaml assets/* > qa.sha256
  cat qa.sha256
  echo QA_BUILT
  exit
fi
[[ $1 == board || $1 == vision ]]
sha256sum -c qa.sha256
exec 9>>"$HOME/.rm-time-check.lock"
flock -n 9 || exit 3
if matches=$(pgrep -x 'rm_board|rb_auto_aim_deb|rm_shadow|rm_time_check|rm_trt_probe|test_simple|capture|hik_grab|camera_tuning|detect_test|calibrate_input|GxViewer|MVS'); then
  for pid in $matches; do
    # Jetson 有名为 capture 的内核线程；只豁免父进程为 kthreadd 且有 PF_KTHREAD 标志的这一种。
    read -r id comm state ppid group session tty tpgid flags rest < "/proc/$pid/stat" || exit 3
    if [[ $id != "$pid" || $comm != '(capture)' || $ppid != 2 || ! $flags =~ ^[0-9]+$ ]] || ! (( flags & 0x200000 )); then
      echo "设备可能被占用：PID $pid"; exit 3
    fi
  done
else
  [[ $? == 1 ]] || exit 3
fi
if [[ $1 == vision ]]; then
  port=$(awk -F'"' '/^com_port:/{print $2}' configs/AutoAim.yaml)
  [[ -c $port && -r $port ]] && command -v fuser >/dev/null || exit 3
  if fuser "$port"; then echo '串口占用'; exit 3; fi
fi
# 非登录 SSH 不加载海康安装脚本的环境，枚举 USB 相机还需要传输层插件。
if [[ -d /opt/MVS/lib ]]; then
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
mkdir "$2"
[[ ! -e shadow.bin && ! -e quality.csv && ! -e board.csv ]]
if [[ $1 == board ]]; then
  ./rm_board "$3" "$4" "$5"
  mv board.csv "$2/data.csv"
else
  # 仅本轮观测使用已知板色；电控原始敌色仍单独统计。
  [[ $4 == red || $4 == blue ]] || exit 2
  sed "s/^enemy_color:.*/enemy_color: $4/" ../configs/AutoAim.yaml > "$2/AutoAim.yaml"
  [[ $(grep -c '^enemy_color:' "$2/AutoAim.yaml") == 1 ]] || exit 2
  grep -Fxq "enemy_color: $4" "$2/AutoAim.yaml"
  RM_NAME="$3" RM_COLOR="$4" ./rm_shadow "$2/AutoAim.yaml"
  mv shadow.bin "$2/"
  mv quality.csv "$2/data.csv"
fi
sha256sum "$2/data.csv"
echo QA_DONE
