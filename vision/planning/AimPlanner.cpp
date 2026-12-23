#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
  void Planner::begin_track(std::uint64_t id)
  {
    // 同轨短暂失效只撤销确认，不丢弃尚在时间窗内的减速证据。
    if (id != track_id_)
    {
      track_id_ = id;
      last_measurement_ = {};
      fire_spent_ = false;
      fire_speed_hist_.clear();
      fire_decel_hist_.clear();
    }
    invalidated_ = false;
    fire_latched_ = fire_cand_ = false;
    spin_select_init_ = spin_select_high_ = spin_high_prev_ = false;
    last_spin_seen_t_ = {};
    yaw_switch_state_init_ = false;
    obs_fit_last_id_ = -1;
    obs_fit_shift_f_.setZero();
    obs_fit_dv_f_.setZero();
    trans_accel_hist_.clear();

    // 不取消尚未到期的换板、急刹保护；保留上次实际规划的水平指令供限幅。
    // TinyMPC 会沿用上一次迭代，换轨时只清迭代量，不动模型、权重和约束。
    for (auto * solver : {yaw_solver_, pitch_solver_})
    {
      auto & w = *solver->work;
      w.q.setZero();
      w.r.setZero();
      w.p.setZero();
      w.g.setZero();
      w.y.setZero();
      w.v.setZero();
      w.z.setZero();
      w.vnew.setZero();
      w.znew.setZero();
    }
  }

  // 跟随和判定取样时刻不同，只共用角差判据，不共享上一帧状态。
  bool Planner::armor_yaw_changed(double current, double previous)
  {
    return std::abs(tools::limit_rad(current - previous)) > 30. / 57.3;
  }

  // 只预测这份副本，不改跟踪线程的目标。没有目标时不输出控制指令。
  Plan Planner::plan(std::optional<Target> observation, double bullet_speed, double gimbal_yaw)
  {
    if (!observation)
    {
      invalidate_track();
      return {false};
    }
    Target & target = *observation;
    const bool restarting = invalidated_ || target.track_id() != track_id_;
    if (restarting) begin_track(target.track_id());
    const bool fast = std::abs(target.ekf_x()[7]) > decision_speed_;
    const double delay = fast ? high_speed_delay_time_ : low_speed_delay_time_;
    if (fast) tools::logger()->warn("std::abs(target->ekf_x()[7]) > {}", decision_speed_);
    target.predict(now() + std::chrono::microseconds(int(delay * 1e6)));

    update_spin_select(target);
    const bool spin_high_now = is_high_spin(target);
    const auto spin_now_t = now();
    if (spin_high_now && !spin_high_prev_)
    {
      spin_high_since_ = spin_now_t;
      spin_vyaw_at_stable_start_ = spin_select_vyaw_;
      spin_vyaw_stable_since_ = spin_now_t;
    }
    spin_high_prev_ = spin_high_now;

    if (bullet_speed < 10 || bullet_speed > 25)
    {
      bullet_speed = 22;
    }

    // V2 的飞行时间只取决于水平距离和弹速。最终俯仰用预测后装甲板的高度。
    double min_dist = 1e10;
    for (const auto & armor : target.armor_xyza_list())
      min_dist = std::min(min_dist, armor.head<2>().norm());
    min_dist += target_dist_error_;
    const double flight_time = tools::Trajectory(bullet_speed, min_dist, 0.0).fly_time;
    target.predict(flight_time);
    correct_translation(target, flight_time);

    Trajectory traj;
    AimResult aim;
    try
    {
      aim = aim_point(target, bullet_speed);
      traj = make_trajectory(target, aim.yaw_pitch(0), bullet_speed);
    }
    catch (const std::exception & e)
    {
      tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
      invalidate_track();
      return {false};
    }

    // 即使最终用备用角度，也要先推进求解器和跟随历史。
    const Motion mpc = solve_mpc(traj, aim.yaw_pitch(0));
    const Motion followed = follow_target(mpc, target, aim);
    const bool outpost_ready = target.name != ArmorName::outpost ||
                               (target.ekf_x()(5) <= 0.09 && target.update_count_ >= 500);
    const auto output_aim = outpost_ready ? aim : outpost_aim(target, 100000);
    const Motion output = outpost_ready ? followed : Motion::angles_only(output_aim);
    debug_xyza = output_aim.xyza;

    // 只推进判定时刻。判定读最终指令，但板号仍来自原先的选择。
    target.predict(legacy_.decision_delay(min_dist));
    const auto decision = check_fire(target, aim.spin_armor_id, gimbal_yaw / 57.3 - vehicle_.yaw_offset,
                                     tools::limit_rad(output.yaw.angle - vehicle_.yaw_offset), outpost_ready);
    const bool entering_high = spin_high_settle_time_ > 0.0 && spin_high_now &&
                               tools::delta_time(spin_now_t, spin_high_since_) < spin_high_settle_time_;
    bool speed_unsettled = false;
    // 高速刚开始时 vyaw 还在 3->5->8->10 快速变化，fly_time 预测目标也随之跳变。
    // 只有高速状态和 vyaw 同时稳定一段时间，才允许第一发，避免启动阶段的提前/错相位弹。
    if (spin_vyaw_settle_time_ > 0.0 && spin_vyaw_stable_band_ > 0.0 && spin_high_now)
    {
      if (std::abs(spin_select_vyaw_ - spin_vyaw_at_stable_start_) > spin_vyaw_stable_band_)
      {
        spin_vyaw_at_stable_start_ = spin_select_vyaw_;
        spin_vyaw_stable_since_ = spin_now_t;
      }
      speed_unsettled = tools::delta_time(spin_now_t, spin_vyaw_stable_since_) < spin_vyaw_settle_time_;
    }

    const bool fire = decision.fire && !restarting && !entering_high && !speed_unsettled;
    return {true, fire, float(decision.target_yaw + vehicle_.yaw_offset), float(traj(2, HALF_HORIZON)),
            output.yaw.angle, output.yaw.velocity, output.yaw.acceleration,
            output.pitch.angle, output.pitch.velocity, output.pitch.acceleration};
  }

  double Planner::LegacyCompensation::decision_delay(double distance) const
  {
    // 区间外仍按原斜率外推；只对距离表部分取非负值。
    const double k = (distance - near_dist) / (far_dist - near_dist);
    return extra_delay + std::max(0.0, near_delay + k * (far_delay - near_delay));
  }

  void Planner::update_spin_select(const Target & target)
  {
    const double v = std::abs(target.ekf_x()(7));
    const auto now = this->now();
    if (!spin_select_init_ || spin_select_tau_ <= 0.0)
    {
      spin_select_vyaw_ = v;
      spin_select_init_ = true;
    }
    else
    {
      // 非对称一阶低通: 转速往上走时慢慢跟(滤掉换板尖峰), 往下走时立刻跟(真减速/停转马上退出高速)。
      //   换板尖峰只会向上冲, 所以这样既能挡住尖峰, 又不会让"停下来了还在用高速打法"。
      //   回放(慢速日志 08-58 / 12-28, tau=0.6): 慢速误判高速 26.1%/22.9% -> 0.3%/0.0%;
      //   快速段判高速 100% 不变, 停转后仍判高速 0%。对称低通 tau=0.6 时停转后误判高速 19%。
      // dt 按真实调用间隔算, 丢目标后(间隔很长)直接重置, 避免沿用旧目标的转速。
      const double dt = tools::delta_time(now, spin_select_t_);
      if (dt > 0.3)
      {
        spin_select_vyaw_ = v;
        spin_select_high_ = v >= spin_enter_high_;
      }
      else if (v < spin_select_vyaw_) spin_select_vyaw_ = v;
      else
      {
        const double a = dt / (spin_select_tau_ + dt);
        spin_select_vyaw_ += a * (v - spin_select_vyaw_);
      }
    }
    spin_select_t_ = now;
    if (!spin_select_high_ && spin_select_vyaw_ >= spin_enter_high_) spin_select_high_ = true;
    else if (spin_select_high_ && spin_select_vyaw_ < spin_exit_high_) spin_select_high_ = false;
  }

  bool Planner::is_high_spin(const Target & target) const
  {
    if (spin_select_tau_ <= 0.0 || !spin_select_init_)
      return std::abs(target.ekf_x()(7)) >= spin_enter_high_;
    return spin_select_high_;
  }
}
