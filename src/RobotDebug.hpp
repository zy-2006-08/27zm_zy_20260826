#pragma once

#include <cstdint>
#include <optional>

#include "hardware/gimbal/gimbal.hpp"
#include "tools/plotter.hpp"
#include "vision/planning/AimPlanner.hpp"
#include "vision/tracking/PoseSolver.hpp"

namespace robot_debug
{
  struct AimSnapshot
  {
    Eigen::Vector4d xyza;
    std::uint64_t frame;
    std::uint64_t cmd_seq;
  };

  void plot_plan(
    tools::Plotter & plotter, double elapsed, const io::GimbalState & gs, const auto_aim::Plan & plan,
    const std::optional<auto_aim::Target> & target, float tx_pitch, bool bullet_count_increased);

  void draw_target(
    cv::Mat & img, const auto_aim::Solver & solver, const auto_aim::Target & target,
    const Eigen::Quaterniond & q, std::uint64_t frame, const std::optional<AimSnapshot> & aim);
}
