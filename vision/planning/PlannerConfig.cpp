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

  static TinySolver * make_solver(double max_acc, const std::array<double, 2> & q, const std::array<double, 1> & r)
  {
    Eigen::MatrixXd A{{1, DT}, {0, 1}};
    Eigen::MatrixXd B{{0}, {DT}};
    Eigen::VectorXd f{{0, 0}};
    Eigen::Vector2d Q(q.data());
    Eigen::Matrix<double, 1, 1> R(r.data());
    TinySolver * solver = nullptr;
    tiny_setup(&solver, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);
    const auto x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
    const auto u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_acc);
    tiny_set_bound_constraints(solver, -x_max, x_max, -u_max, u_max);
    solver->settings->max_iter = 10;
    return solver;
  }

  Planner::Planner(const std::string & config_path)
  {
    const auto yaml = tools::load(config_path);
    for (const auto * key : retired_planner_keys)
      if (yaml[key]) throw std::invalid_argument(std::string("AutoAim: retired planner key: ") + key);

    vehicle_.yaw_offset = tools::read<double>(yaml, "yaw_offset") / 57.3;
    vehicle_.pitch_offset = tools::read<double>(yaml, "pitch_offset") / 57.3;
    vehicle_.yaw_slew_rate = tools::read<double>(yaml, "yaw_slew_rate_deg_s") / 57.3;
    if (yaml["yaw_feedforward_limit_deg_s"])
      vehicle_.yaw_vel_limit = yaml["yaw_feedforward_limit_deg_s"].as<double>() / 57.3;
    if (!std::isfinite(vehicle_.yaw_slew_rate) || vehicle_.yaw_slew_rate <= 0 ||
        !std::isfinite(vehicle_.yaw_vel_limit) || vehicle_.yaw_vel_limit < 0)
      throw std::invalid_argument("AutoAim: invalid yaw rate limits");
    small_armor_tolerance = tools::read<double>(yaml, "small_armor_tolerance");
    big_armor_tolerance = tools::read<double>(yaml, "big_armor_tolerance");
    tower_and_base_armor_tolerance_ = tools::read<double>(yaml, "tower_and_base_armor_tolerance_");

    read_optional(yaml["fire_exit_scale"], fire_exit_scale_);
    read_optional(yaml["fire_confirm_time"], fire_confirm_time_);
    read_optional(yaml["fire_max_duration"], fire_max_duration_);
    read_optional(yaml["fire_center_ratio"], fire_center_ratio_);

    legacy_.delay = {tools::read<double>(yaml, "decision_delay_intercept"),
                     tools::read<double>(yaml, "decision_delay_slope"),
                     tools::read<double>(yaml, "decision_delay_floor")};
    if (!legacy_.delay.valid()) throw std::invalid_argument("AutoAim: invalid decision delay");
    read_optional(yaml["high_spin_left_shift"], legacy_.high_spin_left_shift);
    read_optional(yaml["high_spin_left_shift_min_speed"], legacy_.high_spin_left_shift_min_speed);
    if (legacy_.high_spin_left_shift != 0.0)
      tools::logger()->warn("[Planner] 旧车单向补偿启用: {:.1f}mm, 阈值 {:.2f}m/s",
                            legacy_.high_spin_left_shift * 1000.0, legacy_.high_spin_left_shift_min_speed);

    read_optional(yaml["high_spin_armor_tolerance"], high_spin_armor_tolerance_);
    read_optional(yaml["high_spin_armor_tolerance_slow"], high_spin_armor_tolerance_slow_);
    read_optional(yaml["high_spin_window_vyaw_slow"], high_spin_window_vyaw_slow_);
    read_optional(yaml["high_spin_window_vyaw_fast"], high_spin_window_vyaw_fast_);
    if (high_spin_armor_tolerance_slow_ > 0.0)
      tools::logger()->warn("[Planner] 高速窗口按转速插值: <= {:.1f}rad/s 用 {:.0f}mm, >= {:.1f}rad/s 用 {:.0f}mm",
                            high_spin_window_vyaw_slow_, high_spin_armor_tolerance_slow_ * 1e3,
                            high_spin_window_vyaw_fast_, high_spin_armor_tolerance_ * 1e3);
    read_optional(yaml["fire_switch_settle_time"], fire_switch_settle_time_);
    read_optional(yaml["spin_select_tau"], spin_select_tau_);
    read_optional(yaml["spin_high_settle_time"], spin_high_settle_time_);
    read_optional(yaml["spin_vyaw_settle_time"], spin_vyaw_settle_time_);
    read_optional(yaml["spin_vyaw_stable_band"], spin_vyaw_stable_band_);
    read_optional(yaml["spin_enter_high"], spin_enter_high_);
    read_optional(yaml["spin_exit_high"], spin_exit_high_);
    if (spin_exit_high_ > spin_enter_high_) spin_exit_high_ = spin_enter_high_;
    if (spin_select_tau_ > 0.0)
      tools::logger()->info("[Planner] 转速滤波 {:.2f}s，进入/退出高速 {:.2f}/{:.2f} rad/s",
                            spin_select_tau_, spin_enter_high_, spin_exit_high_);
    read_optional(yaml["low_speed_yaw_spin_vyaw"], low_speed_yaw_spin_vyaw_);
    read_optional(yaml["trans_fire_speed"], trans_fire_speed_);
    read_optional(yaml["fire_brake_decel"], fire_brake_decel_);
    read_optional(yaml["fire_brake_hold"], fire_brake_hold_);
    read_optional(yaml["fire_decel_ratio"], fire_decel_ratio_);
    read_optional(yaml["fire_decel_window"], fire_decel_window_);
    if (yaml["fire_cmd_gimbal_tol_deg"]) vehicle_.cmd_gimbal_tol = yaml["fire_cmd_gimbal_tol_deg"].as<double>() / 57.3;
    if (yaml["fire_trans_aim_tol_deg"]) fire_trans_aim_tol_ = yaml["fire_trans_aim_tol_deg"].as<double>() / 57.3;
    if (yaml["fire_trans_hold_scale"]) fire_trans_hold_scale_ = std::max(1.0, yaml["fire_trans_hold_scale"].as<double>());

    read_optional(yaml["obs_fit_enable"], obs_fit_enable_);
    read_optional(yaml["obs_fit_window"], obs_fit_window_);
    read_optional(yaml["obs_fit_max_shift"], obs_fit_max_shift_);
    read_optional(yaml["obs_fit_max_dv"], obs_fit_max_dv_);
    tools::logger()->warn("[Planner] 调车配置，规划器不提供硬件禁发保护");

    const auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
    const auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
    const auto q = tools::read<std::array<double, 2>>(yaml, "mpc_Q");
    const auto r = tools::read<std::array<double, 1>>(yaml, "mpc_R");
    yaw_solver_ = make_solver(max_yaw_acc, q, r);
    pitch_solver_ = make_solver(max_pitch_acc, q, r);
  }
}
