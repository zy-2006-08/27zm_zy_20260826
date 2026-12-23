#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
  Planner::AxisCommand Planner::limit_yaw(AxisCommand yaw)
  {
    const auto t = now();
    // 连续调用时以云台上一条指令为基准，换轨不重置；长时间断更后重新起步。
    if (last_yaw_command_t_ && t <= *last_yaw_command_t_)
      return {float(last_yaw_command_), 0, 0};
    if (last_yaw_command_t_ && t - *last_yaw_command_t_ <= std::chrono::milliseconds(200))
    {
      const double step = vehicle_.yaw_slew_rate * tools::delta_time(t, *last_yaw_command_t_);
      const double delta = tools::limit_rad(yaw.angle - last_yaw_command_);
      if (std::abs(delta) > step)
      {
        yaw.angle = tools::limit_rad(last_yaw_command_ + std::copysign(step, delta));
        yaw.velocity = yaw.acceleration = 0;
      }
    }
    if (vehicle_.yaw_vel_limit > 0 && std::abs(yaw.velocity) > vehicle_.yaw_vel_limit)
      yaw.velocity = std::copysign(vehicle_.yaw_vel_limit, yaw.velocity);
    last_yaw_command_ = yaw.angle;
    last_yaw_command_t_ = t;
    return yaw;
  }
}  // namespace auto_aim
