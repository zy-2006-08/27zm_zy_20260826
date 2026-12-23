#!/usr/bin/env bash
# Linux 仓库根目录；编译、配置、日志只在临时副本。无需相机或真实串口。
set -euo pipefail
if [[ $# -gt 1 || ( $# -eq 1 && $1 != --safety ) ]]; then echo 'usage: simulate.sh [--safety]' >&2; exit 2; fi
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cp -a hardware tools calibration src vision configs CMakeLists.txt devTools "$work/"
mkdir -p "$work/assets" "$work/.claude/skills"
cp assets/*.{bin,xml,onnx} "$work/assets/"
cp -R .claude/skills/{rm-vision-doctor,rm-time-check,rm-vision-qa} "$work/.claude/skills/"
cd "$work"
# 只在仿真副本里量 track 内部两处解算调用，避免重复运行 PnP。
tracker=vision/tracking/ArmorTracker.cpp
test "$(grep -c '^ *solver_->solve(armor);$' "$tracker")" = 2
sed -i '1i #include <chrono>\nstd::chrono::steady_clock::duration sim_solve_time{};
  s/^ *solver_->solve(armor);$/const auto solve_start = std::chrono::steady_clock::now();\n&\nsim_solve_time += std::chrono::steady_clock::now() - solve_start;/' "$tracker"
cat >> CMakeLists.txt <<'EOF'

add_executable(rm_sim .claude/skills/rm-vision-doctor/Simulate.cpp)
target_link_libraries(rm_sim ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
add_executable(testArmorIdentity devTools/testArmorIdentity.cpp)
target_compile_options(testArmorIdentity PRIVATE -UNDEBUG)
add_test(NAME ArmorIdentity COMMAND testArmorIdentity)
add_executable(testPlannerState devTools/testPlannerState.cpp)
target_link_libraries(testPlannerState ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
add_test(NAME PlannerState COMMAND testPlannerState)
add_executable(testPublication devTools/testPublication.cpp)
target_compile_options(testPublication PRIVATE -UNDEBUG)
target_link_libraries(testPublication pthread)
add_test(NAME Publication COMMAND testPublication)
add_executable(testWriteDiagnostics devTools/testWriteDiagnostics.cpp)
target_link_libraries(testWriteDiagnostics pthread)
add_test(NAME WriteDiagnostics COMMAND testWriteDiagnostics)
set_tests_properties(Publication WriteDiagnostics PROPERTIES TIMEOUT 20)
add_executable(checkAutoAim devTools/checkAutoAim.cpp)
target_link_libraries(checkAutoAim yaml-cpp)
add_test(NAME ConfigValidation COMMAND checkAutoAim --self-test)
add_executable(rm_board .claude/skills/rm-vision-qa/BoardCheck.cpp)
add_executable(testPreviewValidation devTools/testPreviewValidation.cpp)
foreach(t rm_board testPreviewValidation)
  target_link_libraries(${t} ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
endforeach()
EOF
sed -n '/^enable_testing()/,$p' .claude/skills/rm-time-check/CMakeLists.txt >> CMakeLists.txt
cmake -S . -B build -DWITH_RERUN=OFF -DUSE_TENSORRT=OFF
cmake --build build -j3 --target checkAutoAim
(cd build && ./checkAutoAim ../configs/AutoAim.yaml)
echo 'RM_PASS config'
cmake --build build -j3 --target rb_auto_aim_debug rm_sim rm_board testPreviewValidation testPlannerState testPublication testWriteDiagnostics \
    capture detect_test calibrate_input test{ArmorIdentity,CameraClock,CameraTiming,ClockSync,GimbalFrameParser,PoseHistory,FrameTiming}
echo 'RM_PASS build'
cd build
ctest -V --no-tests=error
echo 'RM_PASS ctest'
./rm_board --self-test
./testPreviewValidation
timeout 45 python3 -B ../devTools/testPreview.py
echo 'RM_PASS preview'
timeout 120 python3 -B ../.claude/skills/rm-vision-doctor/virtual.py
# 单独给出安全检查的退出状态，不把已复现的问题计作回归通过。
if [[ ${1:-} == --safety ]]; then
  ./testPlannerState --safety
  echo 'RM_PASS safety'
fi
