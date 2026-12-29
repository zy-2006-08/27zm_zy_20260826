#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

#include <algorithm>
#include <array>

namespace auto_aim
{
  const Eigen::Vector4d & Planner::nearest_armor(const std::vector<Eigen::Vector4d> & armors)
  {
    size_t nearest = 0;
    double min_dist = armors.at(0).head<2>().norm();
    for (size_t i = 1; i < armors.size(); ++i)
    {
      const double dist = armors[i].head<2>().norm();
      if (dist < min_dist)
      {
        min_dist = dist;
        nearest = i;
      }
    }
    return armors[nearest];
  }

  int Planner::select_armor(const std::vector<Eigen::Vector4d> & armors) const
  {
    if (armors.empty()) return -1;
    size_t nearest = 0;
    for (size_t i = 1; i < armors.size(); ++i)
      if (armors[i].head<2>().norm() < armors[nearest].head<2>().norm()) nearest = i;
    // 保留上一轮选中的板，只有另一块板明显更近才换，避免两块板距离接近时逐帧来回跳。
    constexpr double kSwitchMargin = 0.05;  // m
    if (aim_id_ >= 0 && aim_id_ < static_cast<int>(armors.size()) &&
        armors[nearest].head<2>().norm() + kSwitchMargin >= armors[aim_id_].head<2>().norm())
      return aim_id_;
    return static_cast<int>(nearest);
  }

  Planner::AimResult Planner::aim_point(const Target & target, double bullet_speed, int armor_id) const
  {
    const auto armors = target.armor_xyza_list();
    // 选板编号由 plan 按整轮锁定，轨迹各采样点只按自己的时刻更新同一块板的预测位置。
    const Eigen::Vector4d point =
      armor_id >= 0 && armor_id < static_cast<int>(armors.size()) ? armors[armor_id] : nearest_armor(armors);
    auto azim = std::atan2(point.y(), point.x());
    auto bullet_traj = tools::Trajectory(bullet_speed, point.head<2>().norm(), point.z());
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

    return {{tools::limit_rad(azim + vehicle_.yaw_offset), bullet_traj.pitch + vehicle_.pitch_offset}, point};
  }

  // 前哨站还没稳定时，仍使用原来的备用瞄准点；禁发由 check_fire 处理。
  Planner::AimResult Planner::outpost_aim(const Target & target, double bullet_speed) const
  {
    const auto ekf_x = target.ekf_x();
    const auto armors = target.armor_xyza_list();
    const auto & nearest = nearest_armor(armors);
    const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
    const double speed = std::abs(ekf_x[7]);
    // 备用点沿用前哨站的单侧判断。
    const bool use_last = speed < 90. / 57.3 && target.last_id >= 0 &&
      target.last_id < static_cast<int>(armors.size()) &&
      tools::limit_rad(armors[target.last_id][3] - center_yaw) < 60. / 57.3;
    Eigen::Vector4d point = use_last ? armors[target.last_id] : nearest;
    if (speed >= 1)
    {
      point.x() = ekf_x[0] - ekf_x[8] * std::cos(center_yaw);
      point.y() = ekf_x[2] - ekf_x[8] * std::sin(center_yaw);
    }
    // 三块板取中间高度，距离仍取最近板的水平距离。
    std::array<double, 3> heights{armors[0].z(), armors[1].z(), armors[2].z()};
    std::sort(heights.begin(), heights.end());
    point.z() = heights[1];
    const auto azim = std::atan2(point.y(), point.x());
    const auto bullet_traj = tools::Trajectory(bullet_speed, nearest.head<2>().norm(), point.z());
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

    return {{tools::limit_rad(azim + vehicle_.yaw_offset), bullet_traj.pitch + vehicle_.pitch_offset}, point};
  }
}
