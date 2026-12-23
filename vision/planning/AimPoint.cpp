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

  // 瞄准和判定使用同一规则，但各自用对应预测时刻的装甲板位置。
  const Eigen::Vector4d & Planner::low_speed_armor(const std::vector<Eigen::Vector4d> & armors, int last_id,
                                                  double center_yaw, double vyaw) const
  {
    if (last_id >= 0 && last_id < static_cast<int>(armors.size()))
    {
      const double d = tools::limit_rad(armors[last_id][3] - center_yaw) * (vyaw >= 0 ? 1.0 : -1.0);
      if (d <= low_speed_leaving_angle_ && d >= -low_speed_coming_angle_) return armors[last_id];
    }
    return nearest_armor(armors);
  }

  Planner::AimResult Planner::aim_point(const Target & target, double bullet_speed) const
  {
    const auto ekf_x = target.ekf_x();
    const auto armor_xyza_list = target.armor_xyza_list();
    const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
    const bool high_spin = is_high_spin(target);
    Eigen::Vector4d point = high_spin ? nearest_armor(armor_xyza_list)
                                     : low_speed_armor(armor_xyza_list, target.last_id, center_yaw, ekf_x[7]);

    // ★2026-09-27 反陀螺(第二版): |vyaw| >= 90deg/s 时 yaw 固定, pitch 按"下一块转到正面的板"选高度。
    //
    // 【为什么不能逐块追板】实测 6020 靶 vyaw 约 -5.5 rad/s(315 deg/s), 四块板每 0.29s 换一块。
    //   原逻辑落回"水平距离最近的板", yaw 每 0.29s 甩约 7 度、pitch 在两层高度间跳,
    //   MPC 又近似 bang-bang(Q/R=9e6) -> 云台狂震。
    //
    // 【为什么第一版(瞄中心 + 高度取 x[4])也不行】
    //   x[4] 只是 id 0/2 那一层的高度。EKF 关联时两层板的 id 奇偶会对调,
    //   x[4] 就在两层之间被来回拉并过冲, 实测发出的 pitch 在 0 度(限幅) 和 -10 度之间每 0.45s 跳一次。
    //   而且只瞄一层, 另一层的板永远打不到。
    //
    // 【本版做法】
    //   yaw  : 瞄"车中心 - r * 指向我方单位向量", 即板正对我方时经过的点, 云台 yaw 基本不动。
    //   pitch: 取【下一块要转到正对位置的那块板】自己的 z(armor_xyza_list[i][2]),
    //          高板来就瞄高、低板来就瞄低 —— 两层都打。用每块板自己的 z,
    //          所以即使 EKF 把两层 id 对调, 瞄的高度仍跟随真实那块板。
    //   换板 : d = (板朝向 - 中心方位) * sign(vyaw), d<0 正在转来, d=0 正对, d>0 已转过。
    //          只在 d <= leaving_angle 的板里取 d 最大的那块(即还没转离、最靠前的那块)。
    //          当前板转过正对 leaving_angle(yaml 20 度)就切到下一块, 下一块此时在 20-90=-70 度,
    //          到进入可打范围(约 -30 度)前 pitch 有约 40/315 = 0.13s 调整到位。
    //   注意: plan 在调 aim_point 之前已 predict(fly_time), 所以这里的板朝向是【子弹到达时刻】的。
    //

    int spin_armor_id = -1;
    if (high_spin)
    {
      const double cx = ekf_x[0];
      const double cy = ekf_x[2];
      const double spin_sign = ekf_x(7) > 0 ? 1.0 : -1.0;

      double best_d = -1e10;
      for (int i = 0; i < static_cast<int>(armor_xyza_list.size()); i++)
      {
        double d = tools::limit_rad(armor_xyza_list[i][3] - center_yaw) * spin_sign;
        if (d > leaving_angle_) continue;  // 已转离正对位置超过 leaving_angle, 不再瞄
        if (d > best_d)
        {
          best_d = d;
          spin_armor_id = i;
        }
      }

      if (spin_armor_id >= 0)
      {
        const auto & p = armor_xyza_list[spin_armor_id];
        const double r_i = std::hypot(p[0] - cx, p[1] - cy);  // 该板自身半径(两层半径可能不同)
        point = Eigen::Vector4d(cx - r_i * std::cos(center_yaw), cy - r_i * std::sin(center_yaw), p[2], center_yaw);
      }
    }

    auto azim = std::atan2(point.y(), point.x());
    auto bullet_traj = tools::Trajectory(bullet_speed, point.head<2>().norm(), point.z());
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

    return {{tools::limit_rad(azim + vehicle_.yaw_offset), bullet_traj.pitch + vehicle_.pitch_offset}, point, spin_armor_id};
  }

  // 前哨站还没稳定时，仍使用原来的备用瞄准点；禁发由 check_fire 处理。
  Planner::AimResult Planner::outpost_aim(const Target & target, double bullet_speed) const
  {
    const auto ekf_x = target.ekf_x();
    const auto armors = target.armor_xyza_list();
    const auto & nearest = nearest_armor(armors);
    const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
    const double speed = std::abs(ekf_x[7]);
    // 前哨站沿用单侧判断，不套普通目标的低速窗口。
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
