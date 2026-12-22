#!/usr/bin/env bash
# Linux 仓库根目录；编译、配置、日志只在临时副本。无需相机或真实串口。
set -euo pipefail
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
add_executable(rm_board .claude/skills/rm-vision-qa/BoardCheck.cpp)
add_executable(testPreviewValidation devTools/testPreviewValidation.cpp)
foreach(t rm_board testPreviewValidation)
  target_link_libraries(${t} ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
endforeach()
EOF
sed -n '/^enable_testing()/,$p' .claude/skills/rm-time-check/CMakeLists.txt >> CMakeLists.txt
cmake -S . -B build -DWITH_RERUN=OFF -DUSE_TENSORRT=OFF
cmake --build build -j3 --target rm_sim rm_board testPreviewValidation calibrate_input \
    test{CameraClock,CameraTiming,ClockSync,GimbalFrameParser,PoseHistory,FrameTiming}
cd build
ctest --output-on-failure --no-tests=error
./rm_board --self-test
./testPreviewValidation
timeout 45 python3 -B ../devTools/testPreview.py
timeout 120 python3 -B ../.claude/skills/rm-vision-doctor/virtual.py
