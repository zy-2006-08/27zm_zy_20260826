#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
  bool Planner::check_fire(const Target & target, double gimbal_yaw, double command_yaw, bool outpost_ready)
  {
    const auto armor_xyza = target.armor_xyza_list();
    Eigen::Vector4d target_armor_xyza;
    auto min_dist = 1e10;
    int selected_id = -1;
    for (int i = 0; i < static_cast<int>(armor_xyza.size()); ++i)
    {
      const auto & xyza = armor_xyza[i];
      auto dist = xyza.head<2>().norm();
      if (dist < min_dist)
      {
        min_dist = dist;
        target_armor_xyza = xyza;
        selected_id = i;
      }
    }

    // 低速追板时，开火判断必须和 aim_point() 使用同一块 last_id 装甲板，
    // 不能在这里再次按最近距离选另一块板，否则会出现“瞄旧板、按新板开火”。
    const auto ekf_x = target.ekf_x();
    const bool high_spin = is_high_spin(target);

    // ★2026-10-04 高速反陀螺: 开火判定锁定 aim_point() 选中的那块板(fire_lock_armor_id_), 不再按最近距离选。
    // 这里已加入出膛和固定延迟，不能重新按最近距离换板。
    if (high_spin && fire_lock_armor_id_ >= 0 &&
        fire_lock_armor_id_ < static_cast<int>(armor_xyza.size()))
    {
      selected_id = fire_lock_armor_id_;
      target_armor_xyza = armor_xyza[selected_id];
    }
    if (!high_spin && target.last_id >= 0 &&
        target.last_id < static_cast<int>(armor_xyza.size()))
    {
      const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
      const double spin_sign = ekf_x(7) >= 0 ? 1.0 : -1.0;
      const double d = tools::limit_rad(armor_xyza[target.last_id][3] - center_yaw) * spin_sign;
      // 和 aim_point() 用同一个范围, 保证"瞄的板"和"按哪块板判开火"一致。
      if (d <= low_speed_leaving_angle_ && d >= -low_speed_coming_angle_)
      {
        selected_id = target.last_id;
        target_armor_xyza = armor_xyza[selected_id];
      }
    }

    double target_yaw = target_armor_xyza(3);

    aim_target_yaw = atan2(target_armor_xyza(1), target_armor_xyza(0));  //+ 0.3/57.3;
    // feedback_yaw = gimbal_yaw;

    // ★2026-09-28 开火迟滞: 换板 / 丢目标一段时间后, 锁存状态作废, 重新走"进入窗口 + 确认"。
    const auto fire_now_t = now();
    // 预测会推进目标时间，但不会产生新的相机观测。
    const auto measured = target.last_measurement();
    const bool fresh_measurement = measured > last_measurement_ && measured <= fire_now_t;
    if (fresh_measurement) last_measurement_ = measured;
    const bool armor_switched =
      std::abs(tools::limit_rad(target_yaw - fire_last_armor_yaw_)) > 30. / 57.3;
    const bool target_lost = tools::delta_time(fire_now_t, fire_last_call_t_) > 0.1;
    if (target_lost || armor_switched)
    {
      fire_latched_ = false;
      fire_cand_ = false;
      fire_spent_ = false;  // 换板/丢目标: 新的一块板重新允许开火
    }
    const bool low_speed = !high_spin;
    if (armor_switched && low_speed)
      fire_block_until_t_ = fire_now_t + std::chrono::microseconds(static_cast<int64_t>(fire_switch_settle_time_ * 1e6));
    fire_last_call_t_ = fire_now_t;
    fire_last_armor_yaw_ = target_yaw;

    double shoot_range = target.armor_type == ArmorType::big ? big_armor_tolerance : small_armor_tolerance;

    // ★2026-10-04 高速反陀螺开火窗口单独放宽(yaml high_spin_armor_tolerance, 0 = 沿用原宽度)。
    //   仍然是"装甲板面上左右多宽"换成角度判断, 不按时间。
    //   原来 0.03m(±1.5cm): 8.5rad/s 时板扫过只有 ~11ms, 电控 25Hz(40ms 一发) 只够一发。
    //   小板宽 135mm, 弹落点离板中心 ±(135/2 - 余量) 以内都算打中。窗口取 0.10m(±5cm):
    //   两发首尾落点离中心最多 ±5cm, 留 1.75cm 给散布, 不出板;
    //   8.5rad/s / r=0.29m 时窗口 ~40ms, 刚好两发; 转得更快只剩一发, 转得慢可能三发, 都不会打出板。
    if (high_spin && high_spin_armor_tolerance_ > 0.0 && target.armor_type != ArmorType::big)
    {
      shoot_range = high_spin_armor_tolerance_;
      // ★2026-10-05 高速分支窗口按转速插值(yaml high_spin_armor_tolerance_slow + high_spin_window_vyaw_slow/fast)。
      //   原来高速分支(|vyaw|>=2)一律用 high_spin_armor_tolerance(调好的 0.025 是给 7rad/s+ 一块板一发用的)。
      //   日志 14-23-33: 2.9rad/s 时 ±1.25cm 窗口板扫过只有 ~30ms, 电控 25Hz(40ms) 连发不起来, 0~1 发。
      //   转速 <= vyaw_slow 用宽窗口(连发), >= vyaw_fast 用原窄窗口(一发), 中间线性过渡。
      //   宽窗口上限仍受装甲板宽度约束(小板宽 135mm), 不会打出板。
      if (high_spin_armor_tolerance_slow_ > 0.0 && high_spin_window_vyaw_fast_ > high_spin_window_vyaw_slow_)
      {
        const double v = std::abs(target.ekf_x()(7));
        double k = (v - high_spin_window_vyaw_slow_) / (high_spin_window_vyaw_fast_ - high_spin_window_vyaw_slow_);
        k = std::clamp(k, 0.0, 1.0);
        shoot_range = high_spin_armor_tolerance_slow_ + k * (high_spin_armor_tolerance_ - high_spin_armor_tolerance_slow_);
      }
    }

    //   【急刹】车速 50ms 内掉得比 fire_brake_decel(m/s^2) 快, 认为在急刹, fire_brake_hold 秒内不开火:
    //   急刹时 EKF 的速度还没跟上, 预测点往前冲, 这时打出去的弹基本落在车前面。
    //   回放统计: 减速 > 3m/s^2 在平移段占 2~11% 周期, 静止/慢速小陀螺 < 3%。
    // 观测拟合开着时, target 的速度已被每周期改写(会跳), 急刹/减速判断改用修正前 EKF 自己的车速
    const double center_speed = fire_raw_speed_valid_ ? fire_raw_speed_ : std::hypot(ekf_x[1], ekf_x[3]);
    const bool translating = !high_spin && center_speed >= trans_fire_speed_ &&
                             std::abs(ekf_x[7]) < low_speed_yaw_spin_vyaw_;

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
      braking = !high_spin && fire_now_t < fire_brake_until_t_;
    }
    // ★2026-10-07 减速不开火(yaml fire_decel_ratio, 0 = 关): 不只拦急刹, 车速 fire_decel_window 秒内
    //   掉了 fire_decel_ratio 以上(且原速 > trans_fire_speed)也不开火。
    //   实车 17-51-50: 开火大多在"刚减速快停下"那一下, EKF 速度还没跟上, 瞄准点仍往前推, 落点在车前面 1~2 度。
    //   慢慢减速(< 3m/s^2)时上面的急刹规则拦不住。
    if (fire_decel_ratio_ > 0.0 && !high_spin)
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
    double fire_gimbal_yaw = gimbal_yaw;
    bool cmd_gimbal_far = false;
    if (fire_cmd_gimbal_tol_ > 0.0 && translating)
    {
      fire_gimbal_yaw = command_yaw;
      cmd_gimbal_far = std::abs(tools::limit_rad(command_yaw - gimbal_yaw)) > fire_cmd_gimbal_tol_;
    }

    if (target.name == ArmorName::base || target.name == ArmorName::outpost) shoot_range = tower_and_base_armor_tolerance_;

    // 已经在开火: 窗口放宽到 fire_exit_scale_ 倍才判"出窗"(施密特触发器)。
    // 否则云台稳态误差 0.1~0.3 度正好压在 ±0.34 度的窗口边上, fire 会被噪声来回翻。
    if (fire_latched_) shoot_range *= fire_exit_scale_;

    // 打击范围计算
    double ax = target_armor_xyza(0) - 0.5f * shoot_range * sin(target_yaw);
    double ay = target_armor_xyza(1) + 0.5f * shoot_range * cos(target_yaw);
    double bx = target_armor_xyza(0) + 0.5f * shoot_range * sin(target_yaw);
    double by = target_armor_xyza(1) - 0.5f * shoot_range * cos(target_yaw);
    double angle_a = atan2(ay, ax);
    double angle_b = atan2(by, bx);
    double angle_c = atan2(target_armor_xyza(1), target_armor_xyza(0));
    // double allow_fire_ang_max = angle_c - angle_b;
    // double allow_fire_ang_min = angle_c - angle_a;
    double allow_fire_ang_max = std::max(angle_a, angle_b) - angle_c;
    double allow_fire_ang_min = std::min(angle_a, angle_b) - angle_c;
    allow_fire_ang_max = tools::limit_rad(allow_fire_ang_max);
    allow_fire_ang_min = tools::limit_rad(allow_fire_ang_min);
    // ★2026-10-08 高速小陀螺 + 靶车往左平移: 开火窗口整体往右挪(yaml high_spin_left_shift, 米, 0 = 关)。
    //   实车: 这种工况弹丸落在板左侧 1~2cm, 部分打出板。窗口宽度不变, 只挪位置:
    //   要等板再往左多转一点(板在云台左边)才开火, 落点相对板往右移。
    //   只在 high_spin 且往左横向车速 >= high_spin_left_shift_min_speed 时生效;
    //   原地小陀螺 / 往右平移 / 慢速 / 不转 完全不变。v_lat > 0 = 往左(yaw 增大 = 左)。
    if (high_spin && high_spin_left_shift_ != 0.0)
    {
      const double los_s = std::atan2(ekf_x[2], ekf_x[0]);
      const double v_lat_s = -ekf_x[1] * std::sin(los_s) + ekf_x[3] * std::cos(los_s);
      if (v_lat_s >= high_spin_left_shift_min_speed_)
      {
        const double dist_s = std::max(0.5, std::hypot(target_armor_xyza(0), target_armor_xyza(1)));
        const double sh = high_spin_left_shift_ / dist_s;  // rad, 正 = 落点往右
        allow_fire_ang_max += sh;
        allow_fire_ang_min += sh;
      }
    }

    double control_delta_angle = tools::limit_rad(atan2(target_armor_xyza(1), target_armor_xyza(0)) - fire_gimbal_yaw);
    bool suggest_fire = (control_delta_angle < allow_fire_ang_max && control_delta_angle > allow_fire_ang_min);
    // 诊断: 记下每一道门的结果(只写成员变量, 不改行为)
    debug_fire_gate_ = 0;
    debug_fire_win_deg_ = (allow_fire_ang_max - allow_fire_ang_min) * 0.5 * 57.3;
    debug_fire_delta_deg_ = control_delta_angle * 57.3;
    debug_fire_dgim_deg_ = tools::limit_rad(command_yaw - gimbal_yaw) * 57.3;
    debug_fire_trans_ = false;
    // Predicted-frame face (diagnostic only).
    {
      const double sign_v = ekf_x[7] >= 0 ? 1.0 : -1.0;
      debug_fire_pface_deg_ =
        tools::limit_rad(target_yaw - std::atan2(ekf_x[2], ekf_x[0])) * sign_v * 57.2958;
    }
    if (!suggest_fire) debug_fire_gate_ |= 1;               // 1 指令/枪口不在窗口

    // 同时配置了两个角度阈值时，平移用双角差判定。下方保护仍然生效。
    if (fire_trans_aim_tol_ > 0.0 && translating && fire_cmd_gimbal_tol_ > 0.0)
    {
      const double k = fire_latched_ ? fire_trans_hold_scale_ : 1.0;
      const double d_aim = tools::limit_rad(command_yaw - std::atan2(target_armor_xyza(1), target_armor_xyza(0)));
      const double d_gim = tools::limit_rad(command_yaw - gimbal_yaw);
      suggest_fire = std::abs(d_aim) <= fire_trans_aim_tol_ * k;
      cmd_gimbal_far = std::abs(d_gim) > fire_cmd_gimbal_tol_ * k;
      debug_fire_gate_ = suggest_fire ? 0 : 1;
      debug_fire_win_deg_ = fire_trans_aim_tol_ * k * 57.3;   // 诊断: 这条路径下窗口 = tol
      debug_fire_delta_deg_ = d_aim * 57.3;                   // 诊断: 指令离板预测
      debug_fire_dgim_deg_ = d_gim * 57.3;                    // 诊断: 指令离云台
      debug_fire_trans_ = true;
    }
    if (cmd_gimbal_far) debug_fire_gate_ |= 2;              // 2 云台离指令 > tol
    if (fire_now_t < fire_block_until_t_) debug_fire_gate_ |= 4;  // 4 换板等待
    if (braking) debug_fire_gate_ |= 8;                     // 8 急刹
    if (low_speed && fire_spent_) debug_fire_gate_ |= 16;   // 16 本块板已用完
    if (cmd_gimbal_far) suggest_fire = false;

    if (!outpost_ready) suggest_fire = false;

    // 两档都要有新观测才能完成确认，低速还需满足持续时间。
    if (fire_now_t < fire_block_until_t_)
      suggest_fire = false;
    if (braking) suggest_fire = false;
    // ★2026-10-03 低速"一次开火"状态机:
    //   进窗 -> 连续在窗内 fire_confirm_time_ -> 开火 fire_max_duration_ -> 结束,
    //   结束后标记 fire_spent_, 同一块板即使还在窗口内也不再开火, 直到换板/丢目标。
    //   原来到时只清 fire_latched_, 目标仍在窗内就立刻重新确认又开火, 所以两次开火之间没有间隔。
    //   要求开火时云台已在中心: 起火判定用 fire_center_ratio_ 收窄后的窗口。
    if (low_speed && fire_spent_) suggest_fire = false;

    if (low_speed && !fire_latched_ && suggest_fire && fire_center_ratio_ < 1.0)
    {
      // 起火时只认更靠近中心的窄窗口, 避免"还没到中心就开火"。
      const double center = 0.5 * (allow_fire_ang_max + allow_fire_ang_min);
      const double half = 0.5 * (allow_fire_ang_max - allow_fire_ang_min) * fire_center_ratio_;
      if (std::abs(control_delta_angle - center) > half) suggest_fire = false;
    }

    if (!suggest_fire || measured < last_measurement_ || measured > fire_now_t)
    {
      fire_latched_ = false;
      fire_cand_ = false;
    }
    else if (!fire_latched_ && fresh_measurement)
    {
      if (!fire_cand_)
      {
        fire_cand_ = true;
        fire_cand_start_t_ = fire_now_t;
        fire_cand_measurement_ = measured;
      }
      // 新观测和实际等待都得满足要求；单帧重读不能完成确认。
      else if (!low_speed || (tools::delta_time(fire_now_t, fire_cand_start_t_) >= fire_confirm_time_ &&
                              tools::delta_time(measured, fire_cand_measurement_) >= fire_confirm_time_))
      {
        fire_started_t_ = fire_now_t;
        fire_latched_ = true;
      }
    }

    // 低速开火到时: 结束本次开火并标记已用完。
    if (fire_latched_ && low_speed && fire_max_duration_ > 0.0 &&
        tools::delta_time(fire_now_t, fire_started_t_) >= fire_max_duration_)
    {
      fire_latched_ = false;
      fire_cand_ = false;
      fire_spent_ = true;
    }

    return fire_latched_;
  }
}
