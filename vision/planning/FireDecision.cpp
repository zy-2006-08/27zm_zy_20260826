#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
  Planner::FireDecision Planner::check_fire(const Target & target, const Eigen::Vector4d & target_armor_xyza,
                                            double gimbal_yaw, double command_yaw, bool outpost_ready)
  {
    const auto & ekf_x = target.ekf_x();
    const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
    const double target_yaw = target_armor_xyza(3);
    const double target_azimuth = atan2(target_armor_xyza(1), target_armor_xyza(0));

    // ★2026-09-28 开火迟滞: 换板 / 丢目标一段时间后, 锁存状态作废, 重新走"进入窗口 + 确认"。
    const auto fire_now_t = now();
    // 预测会推进目标时间，但不会产生新的相机观测。
    const auto measured = target.last_measurement();
    const bool fresh_measurement = measured > last_measurement_ && measured <= fire_now_t;
    if (fresh_measurement) last_measurement_ = measured;
    const bool armor_switched = std::abs(tools::limit_rad(target_yaw - fire_last_armor_yaw_)) > 30. / 57.3;
    const bool target_lost = tools::delta_time(fire_now_t, fire_last_call_t_) > 0.1;
    if (target_lost || armor_switched)
    {
      confirmation_ = Confirmation::idle;
      fire_spent_ = false;  // 换板/丢目标: 新的一块板重新允许开火
    }
    if (armor_switched)
      fire_block_until_t_ = fire_now_t + std::chrono::microseconds(static_cast<int64_t>(fire_switch_settle_time_ * 1e6));
    fire_last_call_t_ = fire_now_t;
    fire_last_armor_yaw_ = target_yaw;

    const double center_speed = std::hypot(ekf_x[1], ekf_x[3]);
    const bool translating = std::abs(ekf_x[7]) < translation_spin_limit_ && center_speed >= trans_fire_speed_;

    bool braking = false;
    if (fire_brake_decel_ > 0.0)
    {
      if (target_lost) fire_speed_hist_.clear();
      fire_speed_hist_.push_back({fire_now_t, center_speed});
      while (fire_speed_hist_.size() > 1 && tools::delta_time(fire_now_t, fire_speed_hist_.front().first) > 0.05)
        fire_speed_hist_.pop_front();
      const auto & old = fire_speed_hist_.front();
      const double dt = tools::delta_time(fire_now_t, old.first);
      if (dt > 0.03 && old.second > 0.3 && (old.second - center_speed) / dt > fire_brake_decel_)
        fire_brake_until_t_ = fire_now_t + std::chrono::microseconds(static_cast<int64_t>(fire_brake_hold_ * 1e6));
      braking = fire_now_t < fire_brake_until_t_;
    }
    // ★2026-10-07 减速不开火(yaml fire_decel_ratio, 0 = 关): 不只拦急刹, 车速 fire_decel_window 秒内
    //   掉了 fire_decel_ratio 以上(且原速 > trans_fire_speed)也不开火。
    //   实车 17-51-50: 开火大多在"刚减速快停下"那一下, EKF 速度还没跟上, 瞄准点仍往前推, 落点在车前面 1~2 度。
    //   慢慢减速(< 3m/s^2)时上面的急刹规则拦不住。
    if (fire_decel_ratio_ > 0.0)
    {
      if (target_lost) fire_decel_hist_.clear();
      fire_decel_hist_.push_back({fire_now_t, center_speed});
      while (fire_decel_hist_.size() > 1 && tools::delta_time(fire_now_t, fire_decel_hist_.front().first) > fire_decel_window_)
        fire_decel_hist_.pop_front();
      double vmax = 0.0;
      for (const auto & p : fire_decel_hist_) vmax = std::max(vmax, p.second);
      if (vmax > trans_fire_speed_ && center_speed < vmax * (1.0 - fire_decel_ratio_))
        fire_brake_until_t_ = std::max(fire_brake_until_t_,
                                       fire_now_t + std::chrono::microseconds(static_cast<int64_t>(fire_brake_hold_ * 1e6)));
      braking = fire_now_t < fire_brake_until_t_;
    }

    // 平移时按指令判窗口，但仍要求云台跟上指令。
    const bool check_gimbal = translating && vehicle_.cmd_gimbal_tol > 0.0;
    const double fire_gimbal_yaw = check_gimbal ? command_yaw : gimbal_yaw;

    double shoot_range = target.armor_type == ArmorType::big ? big_armor_tolerance : small_armor_tolerance;
    if (target.name == ArmorName::base || target.name == ArmorName::outpost) shoot_range = tower_and_base_armor_tolerance_;

    // 已经在开火: 窗口放宽到 fire_exit_scale_ 倍才判"出窗"(施密特触发器)。
    // 否则云台稳态误差 0.1~0.3 度正好压在 ±0.34 度的窗口边上, fire 会被噪声来回翻。
    if (confirmation_ == Confirmation::confirmed) shoot_range *= fire_exit_scale_;

    // 打击范围计算
    double ax = target_armor_xyza(0) - 0.5f * shoot_range * sin(target_yaw);
    double ay = target_armor_xyza(1) + 0.5f * shoot_range * cos(target_yaw);
    double bx = target_armor_xyza(0) + 0.5f * shoot_range * sin(target_yaw);
    double by = target_armor_xyza(1) - 0.5f * shoot_range * cos(target_yaw);
    double angle_a = atan2(ay, ax);
    double angle_b = atan2(by, bx);
    const double allow_fire_ang_max = tools::limit_rad(std::max(angle_a, angle_b) - target_azimuth);
    const double allow_fire_ang_min = tools::limit_rad(std::min(angle_a, angle_b) - target_azimuth);

    // 双角差窗口包含边界，几何窗口不包含；首次确认的中心限制仍按几何窗口算。
    const bool dual_angle = check_gimbal && fire_trans_aim_tol_ > 0.0;
    const double hold = dual_angle && confirmation_ == Confirmation::confirmed ? fire_trans_hold_scale_ : 1.0;
    const double control_delta_angle = tools::limit_rad(target_azimuth - fire_gimbal_yaw);
    const double delta = dual_angle ? tools::limit_rad(command_yaw - target_azimuth) : control_delta_angle;
    const double half_window = dual_angle ? fire_trans_aim_tol_ * hold : (allow_fire_ang_max - allow_fire_ang_min) * 0.5;
    const bool in_window = dual_angle ? std::abs(delta) <= half_window
                                      : delta < allow_fire_ang_max && delta > allow_fire_ang_min;
    const double d_gim = tools::limit_rad(command_yaw - gimbal_yaw);
    const bool cmd_gimbal_far = check_gimbal && std::abs(d_gim) > vehicle_.cmd_gimbal_tol * hold;
    const bool switching = fire_now_t < fire_block_until_t_;
    unsigned int gate = in_window ? 0u : 1u;
    if (cmd_gimbal_far) gate |= 2u;
    if (switching) gate |= 4u;
    if (braking) gate |= 8u;
    if (fire_spent_) gate |= 16u;
    debug_fire_gate_ = static_cast<int>(gate);
    bool suggest_fire = gate == 0u && outpost_ready;
    debug_fire_win_deg_ = half_window * 57.3;
    debug_fire_delta_deg_ = delta * 57.3;
    debug_fire_dgim_deg_ = d_gim * 57.3;
    debug_fire_trans_ = dual_angle;
    debug_fire_pface_deg_ = tools::limit_rad(target_yaw - center_yaw) * (ekf_x[7] >= 0 ? 1.0 : -1.0) * 57.2958;

    if (confirmation_ != Confirmation::confirmed && suggest_fire && fire_center_ratio_ < 1.0)
    {
      // 起火时只认更靠近中心的窄窗口, 避免"还没到中心就开火"。
      const double center = 0.5 * (allow_fire_ang_max + allow_fire_ang_min);
      const double half = 0.5 * (allow_fire_ang_max - allow_fire_ang_min) * fire_center_ratio_;
      if (std::abs(control_delta_angle - center) > half) suggest_fire = false;
    }

    if (!suggest_fire || measured < last_measurement_ || measured > fire_now_t)
    {
      confirmation_ = Confirmation::idle;
    }
    else if (confirmation_ != Confirmation::confirmed && fresh_measurement)
    {
      if (confirmation_ == Confirmation::idle)
      {
        confirmation_ = Confirmation::pending;
        fire_cand_start_t_ = fire_now_t;
        fire_cand_measurement_ = measured;
      }
      // 新观测和实际等待都得满足要求；单帧重读不能完成确认。
      else if (tools::delta_time(fire_now_t, fire_cand_start_t_) >= fire_confirm_time_ &&
               tools::delta_time(measured, fire_cand_measurement_) >= fire_confirm_time_)
      {
        fire_started_t_ = fire_now_t;
        confirmation_ = Confirmation::confirmed;
      }
    }

    if (confirmation_ == Confirmation::confirmed && fire_max_duration_ > 0.0 &&
        tools::delta_time(fire_now_t, fire_started_t_) >= fire_max_duration_)
    {
      confirmation_ = Confirmation::idle;
      fire_spent_ = true;
    }

    return {confirmation_ == Confirmation::confirmed, target_azimuth};
  }
}
