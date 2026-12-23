#!/usr/bin/env bash
# Mac 仓库根目录运行。prepare 不开设备；每次 --ready 只采一轮。
set -euo pipefail
umask 077
export COPYFILE_DISABLE=1
skill=.claude/skills/rm-vision-doctor
[[ -f "$skill/Measure.cpp" && -f configs/AutoAim.yaml ]] || exit 2
if [[ $# == 4 && $1 == prepare ]]; then
  host=$2 sn=$3 project=$4
  [[ $project =~ ^/home/[a-zA-Z0-9_./-]+$ && $project != *..* ]] || exit 2
  out=$(mktemp -d "${TMPDIR:-/tmp}/rm-trt.XXXXXXXX")
  echo "Mac 日志目录: $out"
elif [[ $# == 3 && $1 == collect && $3 == --ready ]] || [[ $# == 2 && $1 == stopped ]]; then
  out=$2
  read -r host sn temp <"$out/session"
  [[ $temp =~ ^/tmp/rm-trt\.[a-zA-Z0-9]{10}$ ]] || exit 2
else
  echo '用法: performance.sh prepare HOST SN /home/.../视觉工程 | collect 日志目录 --ready | stopped 日志目录' >&2
  exit 2
fi
[[ $host =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]*$ && $sn =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]*$ ]] || exit 2
ssh_cmd=(ssh -T -oBatchMode=yes -oStrictHostKeyChecking=yes -oClearAllForwardings=yes -oConnectTimeout=8 -oServerAliveInterval=5 -oServerAliveCountMax=2 "$host")
if [[ $1 == prepare ]]; then
  python3 -B devTools/snapshot_files.py CMakeLists.txt hardware vision tools calibration configs/AutoAim.yaml src assets/{tiny_resnet.onnx,yolov8.xml,yolov8.bin} >"$out/list"
  tar --no-xattrs -czf "$out/src.tgz" --null -T "$out/list" "$skill/Measure.cpp" "$skill/performance.py"
  temp=$("${ssh_cmd[@]}" 'test "$(uname -m)" = aarch64 && mktemp -d /tmp/rm-trt.XXXXXXXXXX' </dev/null)
  [[ $temp =~ ^/tmp/rm-trt\.[a-zA-Z0-9]{10}$ ]] || exit 3
  "${ssh_cmd[@]}" "cd $temp && tar xzf -" <"$out/src.tgz"
  "${ssh_cmd[@]}" "bash -s -- $temp $project $sn" >"$out/build.log" 2>&1 <<'BUILD'
set -euo pipefail
cd "$1"
cp .claude/skills/rm-vision-doctor/{Measure.cpp,performance.py} .
for f in yolov8.xml yolov8.bin tiny_resnet.onnx; do cmp "assets/$f" "$2/assets/$f"; done
cp "$2/assets/yolov8_fp16.engine" assets/
sha256sum assets/*
sed -i -E -e 's/^camera_name:.*/camera_name: "hikrobot"/' -e "s/^camera_sn:.*/camera_sn: \"$3\"/" -e '/^yolov8_(backend|engine_path):/d' configs/AutoAim.yaml
grep -Fxq "camera_sn: \"$3\"" configs/AutoAim.yaml
grep -Fxq 'camera_name: "hikrobot"' configs/AutoAim.yaml
printf '\nyolov8_backend: tensorrt\n' >>configs/AutoAim.yaml
python3 -B performance.py instrument
sed -i -E '/^ +((tracking|planning)\/.*\.cpp|gimbal\/gimbal\.cpp)$/d' vision/CMakeLists.txt hardware/CMakeLists.txt
cat >>CMakeLists.txt <<'CMAKE'

add_executable(rm_trt_probe Measure.cpp)
target_link_libraries(rm_trt_probe ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
CMAKE
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWITH_RERUN=OFF -DUSE_TENSORRT=ON -DCUDAToolkit_ROOT=/usr/local/cuda
timeout -k 10s 600s cmake --build build --target rm_trt_probe -j2
cd build
nm -C rm_trt_probe >symbols
grep -Fq 'auto_aim::YOLOV8TRT::infer(' symbols
if grep -E 'io::Gimbal::|serial::Serial::|auto_aim::(Tracker|Planner)::' symbols; then exit 4; fi
sha256sum rm_trt_probe ../configs/AutoAim.yaml ../assets/* >verified.sha
BUILD
  printf '%s %s %s\n' "$host" "$sn" "$temp" >"$out/session"
  echo '准备完成，未打开设备。'
  exit 0
fi

if [[ $1 == stopped ]]; then
  test -f "$out/complete"
  "${ssh_cmd[@]}" "cd $temp/build && tar cf - converted.tsv detected.tsv tegra.log" </dev/null >"$out/data.tar"
  tar xf "$out/data.tar" -C "$out" converted.tsv detected.tsv tegra.log
  python3 -B "$skill/performance.py" report "$out" | tee "$out/report.txt"
  exit 0
fi
mkdir "$out/round"
fps=.claude/skills/rm-time-check/fps.sh
bash "$fps" "$host" "$sn" >"$out/before.log" 2>&1
python3 -B - "$out/before.log" <<'PY'
import json,sys
lines=open(sys.argv[1]).read().splitlines()
c=json.loads(next(x[9:] for x in lines if x.startswith('ORIGINAL ')))
if ('USB_Mbps 5000' not in lines or not c['AcquisitionFrameRateEnable'] or c['AcquisitionFrameRate']!=120
        or c['Width']!=1440 or c['Height']!=1080 or c['PixelFormat']!=17301513 or c['TriggerMode']!=0 or c['AcquisitionMode']!=2):
    sys.exit('需要 USB 3、1440×1080 BayerRG8、连续自由采集、已启用 120 FPS；不自动改参数')
PY
rc=0
"${ssh_cmd[@]}" "bash -s -- $temp" >"$out/run.log" 2>&1 <<'RUN' || rc=$?
set -euo pipefail
cd "$1/build"
exec 9>>"$HOME/.rm-time-check.lock"
flock -n 9
test ! -e detected.tsv
sha256sum -c verified.sha
ulimit -c 0
unset DISPLAY WAYLAND_DISPLAY
export MVCAM_SDK_PATH=/opt/MVS MVCAM_COMMON_RUNENV=/opt/MVS/lib MVCAM_GENICAM_CLPROTOCOL=/opt/MVS/lib/CLProtocol ALLUSERSPROFILE=/opt/MVS/MVFG
export LD_LIBRARY_PATH=/opt/MVS/lib/aarch64:/usr/local/cuda/lib64
mkdir -p logs
timeout -k 2s 160s tegrastats --interval 1000 >tegra.log 2>&1 9>&- & pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
timeout -k 5s 155s ./rm_trt_probe </dev/null
echo "image_count $(find imgs -type f | wc -l)"
RUN
echo '可以让目标停下了。'
bash "$fps" "$host" "$sn" >"$out/after.log" 2>&1
cmp "$out/before.log" "$out/after.log"
test "$rc" = 0 || exit "$rc"
touch "$out/complete"
