#include "AimPlanner.hpp"

#include "tools/yaml.hpp"

#include <array>

namespace auto_aim
{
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
    auto yaml = tools::load(config_path);
    yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
    pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
    target_dist_error_ = tools::read<double>(yaml, "target_dist_error");
    decision_speed_ = tools::read<double>(yaml, "decision_speed");
    high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
    low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
    small_armor_tolerance = tools::read<double>(yaml, "small_armor_tolerance");
    big_armor_tolerance = tools::read<double>(yaml, "big_armor_tolerance");
    tower_and_base_armor_tolerance_ = tools::read<double>(yaml, "tower_and_base_armor_tolerance_");
    leaving_angle_ = tools::read<double>(yaml, "leaving_angle") / 57.3;

    fire_extra_delay_ = tools::read<double>(yaml, "fire_extra_delay");
    fire_exit_scale_ = yaml["fire_exit_scale"] ? yaml["fire_exit_scale"].as<double>() : 1.0;
    fire_confirm_time_ = yaml["fire_confirm_time"] ? yaml["fire_confirm_time"].as<double>() : 0.0;
    fire_max_duration_ = yaml["fire_max_duration"] ? yaml["fire_max_duration"].as<double>() : 0.0;
    fire_center_ratio_ = yaml["fire_center_ratio"] ? yaml["fire_center_ratio"].as<double>() : 1.0;

    // 只保留当前使用的距离表。缺项或两点太近时拒绝启动，不静默切到另一套延迟。
    shoot_latency_near_ = tools::read<double>(yaml, "shoot_latency_near");
    shoot_latency_far_ = tools::read<double>(yaml, "shoot_latency_far");
    shoot_latency_near_dist_ = tools::read<double>(yaml, "shoot_latency_near_dist");
    shoot_latency_far_dist_ = tools::read<double>(yaml, "shoot_latency_far_dist");
    if (!std::isfinite(fire_extra_delay_) || !std::isfinite(shoot_latency_near_) ||
        !std::isfinite(shoot_latency_far_) || !std::isfinite(shoot_latency_near_dist_) ||
        !std::isfinite(shoot_latency_far_dist_) ||
        std::abs(shoot_latency_far_dist_ - shoot_latency_near_dist_) <= 0.1)
      throw std::invalid_argument("AutoAim: invalid fire delay or distance table");

    high_spin_armor_tolerance_ = yaml["high_spin_armor_tolerance"] ? yaml["high_spin_armor_tolerance"].as<double>() : 0.0;
    high_spin_armor_tolerance_slow_ = yaml["high_spin_armor_tolerance_slow"] ? yaml["high_spin_armor_tolerance_slow"].as<double>() : 0.0;
    high_spin_window_vyaw_slow_ = yaml["high_spin_window_vyaw_slow"] ? yaml["high_spin_window_vyaw_slow"].as<double>() : 3.0;
    high_spin_window_vyaw_fast_ = yaml["high_spin_window_vyaw_fast"] ? yaml["high_spin_window_vyaw_fast"].as<double>() : 7.0;
    if (high_spin_armor_tolerance_slow_ > 0.0)
      tools::logger()->warn("[Planner] 高速窗口按转速插值: <= {:.1f}rad/s 用 {:.0f}mm, >= {:.1f}rad/s 用 {:.0f}mm",
                            high_spin_window_vyaw_slow_, high_spin_armor_tolerance_slow_ * 1e3,
                            high_spin_window_vyaw_fast_, high_spin_armor_tolerance_ * 1e3);
    // 缺省值 = 原来写死的 60 / leaving_angle, 不配置时行为不变。
    low_speed_coming_angle_ = (yaml["low_speed_coming_angle"] ? yaml["low_speed_coming_angle"].as<double>() : 60.0) / 57.3;
    low_speed_leaving_angle_ = yaml["low_speed_leaving_angle"] ? yaml["low_speed_leaving_angle"].as<double>() / 57.3 : leaving_angle_;
    fire_switch_settle_time_ = yaml["fire_switch_settle_time"] ? yaml["fire_switch_settle_time"].as<double>() : 0.0;
    spin_select_tau_ = yaml["spin_select_tau"] ? yaml["spin_select_tau"].as<double>() : 0.0;
    spin_high_settle_time_ = yaml["spin_high_settle_time"] ? yaml["spin_high_settle_time"].as<double>() : 0.0;
    spin_vyaw_settle_time_ = yaml["spin_vyaw_settle_time"] ? yaml["spin_vyaw_settle_time"].as<double>() : 0.0;
    spin_vyaw_stable_band_ = yaml["spin_vyaw_stable_band"] ? yaml["spin_vyaw_stable_band"].as<double>() : 0.0;
    spin_enter_high_ = yaml["spin_enter_high"] ? yaml["spin_enter_high"].as<double>() : kSpinThreshold;
    spin_exit_high_ = yaml["spin_exit_high"] ? yaml["spin_exit_high"].as<double>() : kSpinThreshold;
    if (spin_exit_high_ > spin_enter_high_) spin_exit_high_ = spin_enter_high_;
    if (spin_select_tau_ > 0.0)
      tools::logger()->info("[Planner] 转速滤波 {:.2f}s，进入/退出高速 {:.2f}/{:.2f} rad/s",
                            spin_select_tau_, spin_enter_high_, spin_exit_high_);
    if (yaml["low_speed_yaw_step_limit_deg"])
      low_speed_yaw_step_limit_ = yaml["low_speed_yaw_step_limit_deg"].as<double>() / 57.3;
    // 可选键, 缺省 = A 版行为(每周期限幅)
    low_speed_yaw_limit_switch_only_ = yaml["low_speed_yaw_limit_switch_only"] ? yaml["low_speed_yaw_limit_switch_only"].as<bool>() : false;
    if (yaml["low_speed_yaw_switch_jump_deg"])
      low_speed_yaw_switch_jump_ = yaml["low_speed_yaw_switch_jump_deg"].as<double>() / 57.3;
    low_speed_yaw_step_follow_center_ = yaml["low_speed_yaw_step_follow_center"] ? yaml["low_speed_yaw_step_follow_center"].as<bool>() : false;
    low_speed_yaw_vel_follow_cmd_ = yaml["low_speed_yaw_vel_follow_cmd"] ? yaml["low_speed_yaw_vel_follow_cmd"].as<bool>() : false;
    if (low_speed_yaw_vel_follow_cmd_)
      tools::logger()->warn("[Planner] 低速限幅时 yaw 速度前馈 = 指令自己的角速度(不再清零), 仅平移(不在转)时生效");
    if (yaml["low_speed_yaw_follow_min_speed"]) low_speed_yaw_follow_min_speed_ = yaml["low_speed_yaw_follow_min_speed"].as<double>();
    if (yaml["low_speed_yaw_follow_gain"]) low_speed_yaw_follow_gain_ = yaml["low_speed_yaw_follow_gain"].as<double>();
    if (low_speed_yaw_step_follow_center_)
      tools::logger()->warn("[Planner] 低速 yaw 限幅跟随车中心方位变化(平移时不被钉住), 仅平移(不在转)时生效");
    if (yaml["low_speed_yaw_spin_vyaw"])
      low_speed_yaw_spin_vyaw_ = yaml["low_speed_yaw_spin_vyaw"].as<double>();
    if (yaml["low_speed_yaw_spin_hold"])
      low_speed_yaw_spin_hold_ = yaml["low_speed_yaw_spin_hold"].as<double>();
    if (yaml["low_speed_yaw_vel_limit_deg"])
      low_speed_yaw_vel_limit_ = yaml["low_speed_yaw_vel_limit_deg"].as<double>() / 57.3;
    high_spin_center_vel_ff_ = yaml["high_spin_center_vel_ff"] ? yaml["high_spin_center_vel_ff"].as<bool>() : false;
    if (yaml["high_spin_center_ff_min_speed"])
      high_spin_center_ff_min_speed_ = yaml["high_spin_center_ff_min_speed"].as<double>();
    if (high_spin_center_vel_ff_)
      tools::logger()->warn("[Planner] 高速反陀螺+平移: yaw 速度前馈 = 车中心方位角速度(车速 >= {:.2f}m/s, 上限 {:.0f} deg/s)",
                            high_spin_center_ff_min_speed_, low_speed_yaw_vel_limit_ * 57.3);
    high_spin_left_shift_ = yaml["high_spin_left_shift"] ? yaml["high_spin_left_shift"].as<double>() : 0.0;
    if (yaml["high_spin_left_shift_min_speed"])
      high_spin_left_shift_min_speed_ = yaml["high_spin_left_shift_min_speed"].as<double>();
    if (high_spin_left_shift_ != 0.0)
      tools::logger()->warn("[Planner] 高速小陀螺+往左平移: 开火窗口往右挪 {:.1f}mm(往左横向车速 >= {:.2f}m/s)",
                            high_spin_left_shift_ * 1000.0, high_spin_left_shift_min_speed_);
    trans_fire_speed_ = yaml["trans_fire_speed"] ? yaml["trans_fire_speed"].as<double>() : 0.3;
    fire_brake_decel_ = yaml["fire_brake_decel"] ? yaml["fire_brake_decel"].as<double>() : 0.0;
    fire_brake_hold_ = yaml["fire_brake_hold"] ? yaml["fire_brake_hold"].as<double>() : 0.15;
    fire_decel_ratio_ = yaml["fire_decel_ratio"] ? yaml["fire_decel_ratio"].as<double>() : 0.0;
    fire_decel_window_ = yaml["fire_decel_window"] ? yaml["fire_decel_window"].as<double>() : 0.1;
    fire_cmd_gimbal_tol_ = yaml["fire_cmd_gimbal_tol_deg"] ? yaml["fire_cmd_gimbal_tol_deg"].as<double>() / 57.3 : 0.0;
    fire_trans_aim_tol_ = yaml["fire_trans_aim_tol_deg"] ? yaml["fire_trans_aim_tol_deg"].as<double>() / 57.3 : 0.0;
    if (yaml["fire_trans_hold_scale"]) fire_trans_hold_scale_ = std::max(1.0, yaml["fire_trans_hold_scale"].as<double>());
    trans_accel_gain_ = yaml["trans_accel_gain"] ? yaml["trans_accel_gain"].as<double>() : 0.0;
    trans_accel_window_ = yaml["trans_accel_window"] ? yaml["trans_accel_window"].as<double>() : 0.1;
    trans_accel_max_ = yaml["trans_accel_max"] ? yaml["trans_accel_max"].as<double>() : 4.0;
    trans_accel_extra_time_ = yaml["trans_accel_extra_time"] ? yaml["trans_accel_extra_time"].as<double>() : 0.0;
    trans_accel_deadzone_ = yaml["trans_accel_deadzone"] ? yaml["trans_accel_deadzone"].as<double>() : 1.0;
    obs_fit_enable_ = yaml["obs_fit_enable"] ? yaml["obs_fit_enable"].as<bool>() : false;
    if (yaml["obs_fit_window"]) obs_fit_window_ = yaml["obs_fit_window"].as<double>();
    if (yaml["obs_fit_order"]) obs_fit_order_ = std::clamp(yaml["obs_fit_order"].as<int>(), 1, 2);
    if (yaml["obs_fit_max_shift"]) obs_fit_max_shift_ = yaml["obs_fit_max_shift"].as<double>();
    if (yaml["obs_fit_max_dv"]) obs_fit_max_dv_ = yaml["obs_fit_max_dv"].as<double>();
    if (yaml["obs_fit_smooth_tau"]) obs_fit_smooth_tau_ = yaml["obs_fit_smooth_tau"].as<double>();
    if (yaml["obs_fit_blend"]) obs_fit_blend_ = std::clamp(yaml["obs_fit_blend"].as<double>(), 0.0, 1.0);
    if (yaml["obs_fit_fast_thr"]) obs_fit_fast_thr_ = yaml["obs_fit_fast_thr"].as<double>();
    if (yaml["obs_fit_vel_only"]) obs_fit_vel_only_ = yaml["obs_fit_vel_only"].as<bool>();
    if (obs_fit_enable_)
      tools::logger()->warn("[Planner] 平移观测拟合: {} 阶, 窗口 {:.0f}ms, 修正上限 {:.2f}m / {:.1f}m/s",
                            obs_fit_order_, obs_fit_window_ * 1e3, obs_fit_max_shift_, obs_fit_max_dv_);
    if (trans_accel_gain_ > 0.0)
      tools::logger()->warn("[Planner] 平移加速度补偿: gain={:.2f} 窗口 {:.0f}ms 上限 {:.1f}m/s2 额外时间 {:.0f}ms",
                            trans_accel_gain_, trans_accel_window_ * 1e3, trans_accel_max_, trans_accel_extra_time_ * 1e3);
    if (low_speed_yaw_limit_switch_only_)
      tools::logger()->warn("[Planner] 低速 yaw 限幅只在换板时生效(第二版): 换板跳变阈值 {:.2f} deg, |vyaw|>={:.2f}rad/s 走 A 版(保持 {:.2f}s), 速度前馈上限 {:.0f} deg/s",
                            low_speed_yaw_switch_jump_ * 57.3, low_speed_yaw_spin_vyaw_, low_speed_yaw_spin_hold_, low_speed_yaw_vel_limit_ * 57.3);

    tools::logger()->warn("[Planner] 调车配置，附加延迟 {:.1f}ms；规划器不提供硬件禁发保护", fire_extra_delay_ * 1e3);

    const auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
    const auto q_yaw = tools::read<std::array<double, 2>>(yaml, "Q_yaw");
    const auto r_yaw = tools::read<std::array<double, 1>>(yaml, "R_yaw");
    const auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
    const auto q_pitch = tools::read<std::array<double, 2>>(yaml, "Q_pitch");
    const auto r_pitch = tools::read<std::array<double, 1>>(yaml, "R_pitch");
    yaw_solver_ = make_solver(max_yaw_acc, q_yaw, r_yaw);
    pitch_solver_ = make_solver(max_pitch_acc, q_pitch, r_pitch);
  }
}
