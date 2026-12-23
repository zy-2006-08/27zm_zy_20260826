#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
  Trajectory Planner::make_trajectory(Target target, double yaw0, double bullet_speed) const
  {
    Trajectory traj;

    target.predict(-DT * (HALF_HORIZON + 1));
    auto yaw_pitch_last = aim_point(target, bullet_speed).yaw_pitch;

    target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
    auto yaw_pitch = aim_point(target, bullet_speed).yaw_pitch;

    for (int i = 0; i < HORIZON; i++)
    {
      target.predict(DT);
      auto yaw_pitch_next = aim_point(target, bullet_speed).yaw_pitch;

      auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
      auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

      traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

      yaw_pitch_last = yaw_pitch;
      yaw_pitch = yaw_pitch_next;
    }

    return traj;
  }

  Plan Planner::solve_mpc(const Trajectory & traj, double yaw0)
  {
    auto solve_axis = [&](TinySolver * solver, int row) {
      tiny_set_x0(solver, traj.block<2, 1>(row, 0));
      solver->work->Xref = traj.block(row, 0, 2, HORIZON);
      tiny_solve(solver);
    };
    solve_axis(yaw_solver_, 0);
    solve_axis(pitch_solver_, 2);

    Plan plan{};
    plan.control = true;
    plan.target_pitch = traj(2, HALF_HORIZON);

    plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
    plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
    plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

    plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
    plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
    plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);
    return plan;
  }
}
