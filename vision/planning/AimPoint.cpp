#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
  Eigen::Vector2d Planner::aim_point(const Target & target, double bullet_speed)
  {
    Eigen::Vector3d xyz;
    double yaw;
    auto min_dist = 1e10;

    Eigen::VectorXd ekf_x = target.ekf_x();
    // 如果delta_angle为0，则该装甲板中心和整车中心的连线在世界坐标系的xy平面过原点
    std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();

    auto armor_num = armor_xyza_list.size();
    // 整车旋转中心的球坐标yaw
    auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

    for (const auto & xyza : armor_xyza_list)
    {
      auto dist = xyza.head<2>().norm();
      if (dist < min_dist)
      {
        min_dist = dist;
        xyz = xyza.head<3>();
        yaw = xyza[3];
      }
    }

    // 快慢判定统一走 is_high_spin(): aim_point 在一次 plan 里被轨迹生成调用约 100 次,
    // 用同一个低通判定保证整条轨迹走同一种打法, 不会在轨迹中间切换。
    const bool high_spin = is_high_spin(target);
    if (!high_spin && target.last_id >= 0 &&
        target.last_id < static_cast<int>(armor_xyza_list.size()))
    {  // 判断当前看到的装甲板在预测时间之后是否还在视野内
      const double spin_sign = ekf_x(7) >= 0 ? 1.0 : -1.0;
      const double d = tools::limit_rad(armor_xyza_list[target.last_id][3] - center_yaw) * spin_sign;
      // ★2026-10-03 低速只在 [-low_speed_coming_angle, +low_speed_leaving_angle] 范围内追同一块板,
      //   超出就换下一块。原来是 [-60, +20] 度, 一块板追 80 度, 太大。
      if (d <= low_speed_leaving_angle_ && d >= -low_speed_coming_angle_)
      {
        min_dist = armor_xyza_list[target.last_id].head<2>().norm();
        xyz = armor_xyza_list[target.last_id].head<3>();
        yaw = armor_xyza_list[target.last_id](3);
      }
    }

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

    if (!high_spin) selected_spin_armor_ = -1;
    if (high_spin)
    {
      const double cx = ekf_x[0];
      const double cy = ekf_x[2];
      const double center_azim = std::atan2(cy, cx);
      const double spin_sign = ekf_x(7) > 0 ? 1.0 : -1.0;

      int best = -1;
      double best_d = -1e10;
      for (int i = 0; i < static_cast<int>(armor_num); i++)
      {
        double d = tools::limit_rad(armor_xyza_list[i][3] - center_azim) * spin_sign;
        if (d > leaving_angle_) continue;  // 已转离正对位置超过 leaving_angle, 不再瞄
        if (d > best_d)
        {
          best_d = d;
          best = i;
        }
      }

      selected_spin_armor_ = best;   // 记下瞄的是哪块板, check_fire 高速开火判定用同一块
      if (best >= 0)
      {
        const auto & p = armor_xyza_list[best];
        const double r_i = std::hypot(p[0] - cx, p[1] - cy);  // 该板自身半径(两层半径可能不同)
        xyz = Eigen::Vector3d(cx - r_i * std::cos(center_azim), cy - r_i * std::sin(center_azim), p[2]);
        min_dist = xyz.head<2>().norm();
        yaw = center_azim;  // 仅用于画面显示: 正对我方的板面朝向
      }
    }

    debug_xyza = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);

    auto azim = std::atan2(xyz.y(), xyz.x());
    auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

    return {tools::limit_rad(azim + yaw_offset_), bullet_traj.pitch + pitch_offset_};
  }

  // 前哨站还没稳定时，仍使用原来的备用瞄准点；禁发由 check_fire 处理。
  Eigen::Vector2d Planner::outpost_aim(const Target & target, double bullet_speed)
  {
    Eigen::Vector3d xyz;
    double yaw;
    auto min_dist = 1e10;

    Eigen::VectorXd ekf_x = target.ekf_x();
    std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
    auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

    for (const auto & xyza : armor_xyza_list)
    {
      auto dist = xyza.head<2>().norm();
      if (dist < min_dist)
      {
        min_dist = dist;
        xyz = xyza.head<3>();
        yaw = xyza[3];
      }
    }

    double abs_vyaw = abs(ekf_x(7));
    if (abs_vyaw < 90. / 57.3 && tools::limit_rad(armor_xyza_list[target.last_id][3] - center_yaw) < 60. / 57.3)
    {  // 判断当前看到的装甲板在预测时间之后是否还在视野内
      min_dist = armor_xyza_list[target.last_id].head<2>().norm();
      xyz = armor_xyza_list[target.last_id].head<3>();
      yaw = armor_xyza_list[target.last_id](3);
    }

    auto r = target.ekf_x()(8);
    auto v_yaw = target.ekf_x()(7);

    // 旋转中心的坐标
    auto center_x = target.ekf_x()(0);
    auto center_y = target.ekf_x()(2);

    auto direction_yaw = atan2(center_y, center_x);
    auto aim_point_x = center_x - r * std::cos(direction_yaw);
    auto aim_point_y = center_y - r * std::sin(direction_yaw);
    auto aim_point_z = xyz.z();

    if (abs(v_yaw) < 1)
    {
      aim_point_x = xyz.x();
      aim_point_y = xyz.y();
    }
    auto min_dist1 = min_dist;
    if (target.name == ArmorName::outpost)
    {
      min_dist1 = 1e10;
      double max_h_armor = 10e-6, min_h_armor = 10e+6;
      size_t max_armor_id, min_armor_id;
      for (int i = 0; i < 3; i++)
      {
        const auto & xyza = armor_xyza_list[i];
        auto dist = xyza.head<2>().norm();
        if (dist < min_dist1)
        {
          min_dist1 = dist;
        }
        if (max_h_armor < xyza(2))
        {
          max_h_armor = xyza(2);
          max_armor_id = i;
        }
        if (min_h_armor > xyza(2))
        {
          min_h_armor = xyza(2);
          min_armor_id = i;
        }
      }
      size_t middle_armor_id = 0;
      for (int i = 0; i < 3; i++)
      {
        if (min_armor_id != i && max_armor_id != i) middle_armor_id = i;
      }
      aim_point_z = armor_xyza_list[middle_armor_id](2);
    }
    debug_xyza = Eigen::Vector4d(aim_point_x, aim_point_y, aim_point_z, yaw);

    auto azim = std::atan2(aim_point_y, aim_point_x);
    auto bullet_traj = tools::Trajectory(bullet_speed, min_dist1, aim_point_z);
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

    return {tools::limit_rad(azim + yaw_offset_), bullet_traj.pitch + pitch_offset_};
  }
}
