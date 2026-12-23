#include "AimPlanner.hpp"

#include "tools/logger.hpp"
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
    confirmation_ = Confirmation::idle;
    spin_select_t_.reset();
    spin_select_high_ = false;
    obs_fit_last_id_ = -1;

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

  // 只预测这份副本，不改跟踪线程的目标。没有目标时不输出控制指令。
  Plan Planner::plan(std::optional<Target> observation, double bullet_speed, double gimbal_yaw)
  {
    debug_obs_fit_solved_ = debug_obs_fit_raw_ok_ = debug_obs_fit_used_ = false;
    if (!observation)
    {
      invalidate_track();
      return {false};
    }
    Target & target = *observation;
    const bool restarting = invalidated_ || target.track_id() != track_id_;
    if (restarting) begin_track(target.track_id());
    target.predict(now());

    const auto state = update_motion(target);

    if (bullet_speed < 10 || bullet_speed > 25)
    {
      bullet_speed = 22;
    }

    // V2 的飞行时间只取决于水平距离和弹速。最终俯仰用预测后装甲板的高度。
    double min_dist = 1e10;
    for (const auto & armor : target.armor_xyza_list())
      min_dist = std::min(min_dist, armor.head<2>().norm());
    const double flight_time = tools::Trajectory(bullet_speed, min_dist, 0.0).fly_time;
    target.predict(flight_time);
    correct_translation(target, flight_time, state);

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

    // 普通目标不按转速切换指令来源。前哨站备用期间也继续推进求解器。
    Motion followed = solve_mpc(traj, aim.yaw_pitch(0));
    followed.yaw = limit_yaw(followed.yaw);
    const bool outpost_ready = target.name != ArmorName::outpost ||
                               (target.ekf_x()(5) <= 0.09 && target.update_count_ >= 500);
    const auto output_aim = outpost_ready ? aim : outpost_aim(target, 100000);
    const Motion output = outpost_ready ? followed : Motion::angles_only(output_aim);
    debug_xyza = output_aim.xyza;

    // 判定时刻不同，按同一规则重新选板，不沿用轨迹采样时的板号。
    target.predict(legacy_.delay.at(min_dist));
    const auto decision = check_fire(target, gimbal_yaw / 57.3 - vehicle_.yaw_offset,
                                     tools::limit_rad(output.yaw.angle - vehicle_.yaw_offset), outpost_ready, state);
    const bool fire = decision.fire && !restarting && !state.unsettled;
    return {true, fire, float(decision.target_yaw + vehicle_.yaw_offset), float(traj(2, HALF_HORIZON)),
            output.yaw.angle, output.yaw.velocity, output.yaw.acceleration,
            output.pitch.angle, output.pitch.velocity, output.pitch.acceleration};
  }

  Planner::MotionState Planner::update_motion(const Target & target)
  {
    const auto x = target.ekf_x();
    const double speed = std::hypot(x[1], x[3]);
    const double v = std::abs(x[7]);
    const auto spin_now_t = now();
    const double dt = spin_select_t_ ? tools::delta_time(spin_now_t, *spin_select_t_) : 0.;
    // 只滤上升沿。首帧、断更或关闭滤波时直接按进入阈值分类。
    const bool continuous = spin_select_t_ && dt >= 0 && dt <= 0.3 && spin_select_tau_ > 0;
    if (continuous && v > spin_select_vyaw_)
      spin_select_vyaw_ += dt / (spin_select_tau_ + dt) * (v - spin_select_vyaw_);
    else
      spin_select_vyaw_ = v;
    const bool spin_high_now = spin_select_vyaw_ >= (continuous && spin_select_high_ ? spin_exit_high_ : spin_enter_high_);
    if (spin_high_now && !spin_select_high_)
    {
      spin_high_since_ = spin_vyaw_stable_since_ = spin_now_t;
      spin_vyaw_at_stable_start_ = spin_select_vyaw_;
    }
    spin_select_high_ = spin_high_now;
    spin_select_t_ = spin_now_t;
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

    const bool spinning = spin_high_now || v >= low_speed_yaw_spin_vyaw_;
    return {speed, spin_high_now, spinning, !spinning && speed >= trans_fire_speed_, entering_high || speed_unsettled};
  }
}
