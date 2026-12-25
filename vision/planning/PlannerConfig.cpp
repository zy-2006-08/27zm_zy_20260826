#include "AimPlanner.hpp"

#include "tools/yaml.hpp"

#include <array>

namespace auto_aim
{
  // 缺键才沿用成员初值；写了但类型错误仍须报错。
  template <typename T>
  static void read_optional(const YAML::Node & node, T & value)
  {
    if (node) value = node.as<T>();
  }

  static TinySolverPtr make_solver(double max_acc, const std::array<double, 2> & q, const std::array<double, 1> & r)
  {
    Eigen::MatrixXd A{{1, DT}, {0, 1}};
    Eigen::MatrixXd B{{0}, {DT}};
    Eigen::VectorXd f{{0, 0}};
    Eigen::Vector2d Q(q.data());
    Eigen::Matrix<double, 1, 1> R(r.data());
    TinySolver * raw = nullptr;
    if (tiny_setup(&raw, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0) != TINY_OK)
      throw std::invalid_argument("AutoAim: invalid MPC model or weights");
    TinySolverPtr solver(raw);
    const auto x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
    const auto u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_acc);
    if (tiny_set_bound_constraints(solver.get(), -x_max, x_max, -u_max, u_max) != TINY_OK)
      throw std::invalid_argument("AutoAim: invalid MPC bounds");
    // 一轮处理活动约束，不是旧 ADMM 的迭代次数。
    solver->settings->max_iter = 2 * HORIZON;
    return solver;
  }

  Planner::Planner(const std::string & config_path)
  {
    const auto yaml = tools::load(config_path);
    for (const auto * key : retired_planner_keys)
      if (yaml[key]) throw std::invalid_argument(std::string("AutoAim: retired planner key: ") + key);

    vehicle_.yaw_offset = tools::read<double>(yaml, "yaw_offset") / 57.3;
    vehicle_.pitch_offset = tools::read<double>(yaml, "pitch_offset") / 57.3;
    if (!std::isfinite(vehicle_.yaw_offset) || !std::isfinite(vehicle_.pitch_offset))
      throw std::invalid_argument("AutoAim: nonfinite angle offset");
    if (const auto limit = yaml["yaw_feedforward_limit_deg_s"]) vehicle_.yaw_vel_limit = limit.as<double>() / 57.3;
    if (!std::isfinite(vehicle_.yaw_vel_limit) || vehicle_.yaw_vel_limit < 0)
      throw std::invalid_argument("AutoAim: invalid yaw feedforward limit");
    small_armor_tolerance = tools::read<double>(yaml, "small_armor_tolerance");
    big_armor_tolerance = tools::read<double>(yaml, "big_armor_tolerance");
    tower_and_base_armor_tolerance_ = tools::read<double>(yaml, "tower_and_base_armor_tolerance_");

    read_optional(yaml["fire_exit_scale"], fire_exit_scale_);
    read_optional(yaml["fire_confirm_time"], fire_confirm_time_);
    read_optional(yaml["fire_max_duration"], fire_max_duration_);
    read_optional(yaml["fire_center_ratio"], fire_center_ratio_);

    read_optional(yaml["fire_switch_settle_time"], fire_switch_settle_time_);
    read_optional(yaml["low_speed_yaw_spin_vyaw"], translation_spin_limit_);
    read_optional(yaml["trans_fire_speed"], trans_fire_speed_);
    read_optional(yaml["fire_brake_decel"], fire_brake_decel_);
    read_optional(yaml["fire_brake_hold"], fire_brake_hold_);
    read_optional(yaml["fire_decel_ratio"], fire_decel_ratio_);
    read_optional(yaml["fire_decel_window"], fire_decel_window_);
    if (const auto tol = yaml["fire_cmd_gimbal_tol_deg"]) vehicle_.cmd_gimbal_tol = tol.as<double>() / 57.3;
    if (const auto tol = yaml["fire_trans_aim_tol_deg"]) fire_trans_aim_tol_ = tol.as<double>() / 57.3;
    if (const auto scale = yaml["fire_trans_hold_scale"]) fire_trans_hold_scale_ = std::max(1.0, scale.as<double>());

    tools::logger()->warn("[Planner] 调车配置，规划器不提供硬件禁发保护");

    const auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
    const auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
    if (!std::isfinite(max_yaw_acc) || !std::isfinite(max_pitch_acc) || max_yaw_acc < 0 || max_pitch_acc < 0)
      throw std::invalid_argument("AutoAim: invalid MPC acceleration limits");
    const auto q = tools::read<std::array<double, 2>>(yaml, "mpc_Q");
    const auto r = tools::read<std::array<double, 1>>(yaml, "mpc_R");
    yaw_solver_ = make_solver(max_yaw_acc, q, r);
    pitch_solver_ = make_solver(max_pitch_acc, q, r);
  }
}
