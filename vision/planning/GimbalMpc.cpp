#include "AimPlanner.hpp"

#include "tinympc/box.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
  Trajectory Planner::make_trajectory(Target target, double yaw0, double bullet_speed, int armor_id) const
  {
    Trajectory traj;

    target.predict(-DT * (HALF_HORIZON + 1));
    auto yaw_pitch_last = aim_point(target, bullet_speed, armor_id).yaw_pitch;

    target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
    auto yaw_pitch = aim_point(target, bullet_speed, armor_id).yaw_pitch;

    for (int i = 0; i < HORIZON; i++)
    {
      target.predict(DT);
      auto yaw_pitch_next = aim_point(target, bullet_speed, armor_id).yaw_pitch;

      auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
      auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

      traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

      yaw_pitch_last = yaw_pitch;
      yaw_pitch = yaw_pitch_next;
    }

    return traj;
  }

  std::optional<Planner::Motion> Planner::solve_mpc(const Trajectory & traj, double yaw0)
  {
    if (!traj.allFinite() || !std::isfinite(yaw0)) return std::nullopt;
    auto solve_axis = [&](TinySolver * solver, int row) {
      double kkt;
      return tiny_set_x0(solver, traj.block<2, 1>(row, 0)) == TINY_OK &&
             tiny_set_x_ref(solver, traj.middleRows<2>(row)) == TINY_OK &&
             tiny_solve_box(solver, kkt) == TINY_OK && solver->solution->solved;
    };
    if (!solve_axis(yaw_solver_.get(), 0) || !solve_axis(pitch_solver_.get(), 2)) return std::nullopt;

    const auto & yaw = *yaw_solver_->solution;
    const auto & pitch = *pitch_solver_->solution;
    float yaw_velocity = yaw.x(1, HALF_HORIZON);
    if (vehicle_.yaw_vel_limit > 0 && std::abs(yaw_velocity) > vehicle_.yaw_vel_limit)
      yaw_velocity = std::copysign(vehicle_.yaw_vel_limit, yaw_velocity);
    return Motion{{float(tools::limit_rad(yaw.x(0, HALF_HORIZON) + yaw0)),
             yaw_velocity, float(yaw.u(0, HALF_HORIZON))},
            {float(pitch.x(0, HALF_HORIZON)), float(pitch.x(1, HALF_HORIZON)), float(pitch.u(0, HALF_HORIZON))}};
  }
}
