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

    // 不取消尚未到期的换板、急刹保护。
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
    const auto plan_time = now();
    if (!observation || (last_plan_t_ && plan_time <= *last_plan_t_))
    {
      invalidate_track();
      return {false};
    }
    last_plan_t_ = plan_time;
    Target & target = *observation;
    const bool restarting = invalidated_ || target.track_id() != track_id_;
    if (restarting) begin_track(target.track_id());
    target.predict(plan_time);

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
    const Motion followed = solve_mpc(traj, aim.yaw_pitch(0));
    const bool outpost_ready = target.name != ArmorName::outpost ||
                               (target.ekf_x()(5) <= 0.09 && target.update_count_ >= 500);
    const auto output_aim = outpost_ready ? aim : outpost_aim(target, 100000);
    const Motion output = outpost_ready ? followed : Motion::angles_only(output_aim);
    debug_xyza = output_aim.xyza;

    // 与参考点共用同一预测时刻；前哨站未就绪时的备用输出不参与选板。
    const auto decision = check_fire(target, aim.xyza, gimbal_yaw / 57.3 - vehicle_.yaw_offset,
                                     tools::limit_rad(output.yaw.angle - vehicle_.yaw_offset), outpost_ready);
    const bool fire = decision.fire && !restarting;
    return {true, fire, float(decision.target_yaw + vehicle_.yaw_offset), float(traj(2, HALF_HORIZON)),
            output.yaw.angle, output.yaw.velocity, output.yaw.acceleration,
            output.pitch.angle, output.pitch.velocity, output.pitch.acceleration};
  }
}
