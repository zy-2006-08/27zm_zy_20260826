#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "vision/tracking/TargetMotion.hpp"
#include "tinympc/tiny_api.hpp"

namespace auto_aim
{
  constexpr double DT = 0.01;
  constexpr int HALF_HORIZON = 50;
  constexpr int HORIZON = HALF_HORIZON * 2;

  using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

  // 旧配置不能静默套用新模型；启动和离线检查用同一份清单。
  inline constexpr const char * retired_planner_keys[] = {
    "low_speed_yaw_step_limit_deg", "low_speed_yaw_vel_limit_deg", "Q_yaw", "R_yaw", "Q_pitch", "R_pitch",
    "spin_select_tau", "spin_enter_high", "spin_exit_high", "spin_high_settle_time",
    "spin_vyaw_settle_time", "spin_vyaw_stable_band", "high_spin_left_shift", "high_spin_left_shift_min_speed",
    "high_spin_window_vyaw_slow", "high_spin_window_vyaw_fast", "high_spin_armor_tolerance_slow", "high_spin_armor_tolerance",
    "target_dist_error", "decision_speed", "high_speed_delay_time", "low_speed_delay_time",
    "fire_extra_delay", "shoot_latency_near", "shoot_latency_far", "shoot_latency_near_dist", "shoot_latency_far_dist",
    "trans_accel_gain", "trans_accel_window", "trans_accel_max", "trans_accel_extra_time", "trans_accel_deadzone",
    "obs_fit_order", "obs_fit_vel_only", "obs_fit_blend", "obs_fit_smooth_tau", "obs_fit_fast_thr",
    "obs_fit_enable", "obs_fit_window", "obs_fit_max_shift", "obs_fit_max_dv", "yaw_slew_rate_deg_s",
    "decision_delay_intercept", "decision_delay_slope", "decision_delay_floor"};

  struct Plan
  {
    bool control;
    bool fire;
    float target_yaw;  // 与 target_pitch 一样使用弧度，只有画图时换成度。
    float target_pitch;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
  };

  class Planner
  {
    public:
    Eigen::Vector4d debug_xyza;
    Planner(const std::string & config_path);

    // 回放用: 设了 clock_override 就用它当"现在", 否则用系统时钟。车上从不设置 -> 行为不变。
    std::optional<std::chrono::steady_clock::time_point> clock_override;
    std::chrono::steady_clock::time_point now() const
    {
      return clock_override ? *clock_override : std::chrono::steady_clock::now();
    }

    Plan plan(std::optional<Target> target, double bullet_speed, double gimbal_yaw);
    void invalidate_track() { invalidated_ = true; }

    private:
    std::uint64_t track_id_ = 0;
    bool invalidated_ = false;
    int aim_id_ = -1;
    std::optional<std::chrono::steady_clock::time_point> last_plan_t_;
    void begin_track(std::uint64_t id);
    struct AimResult
    {
      Eigen::Vector2d yaw_pitch;
      Eigen::Vector4d xyza;
    };
    static const Eigen::Vector4d & nearest_armor(const std::vector<Eigen::Vector4d> & armors);
    int select_armor(const std::vector<Eigen::Vector4d> & armors) const;
    AimResult aim_point(const Target & target, double bullet_speed, int armor_id) const;
    AimResult outpost_aim(const Target & target, double bullet_speed) const;
    Trajectory make_trajectory(Target target, double yaw0, double bullet_speed, int armor_id) const;
    struct AxisCommand
    {
      float angle, velocity, acceleration;
    };
    struct Motion
    {
      AxisCommand yaw, pitch;

      static Motion angles_only(const AimResult & aim)
      {
        return {{float(aim.yaw_pitch(0)), 0, 0}, {float(aim.yaw_pitch(1)), 0, 0}};
      }
    };
    std::optional<Motion> solve_mpc(const Trajectory & trajectory, double yaw0);
    struct FireDecision
    {
      bool fire;
      double target_yaw;
    };
    FireDecision check_fire(const Target & target, const Eigen::Vector4d & target_armor_xyza, double gimbal_yaw,
                            double command_yaw, bool outpost_ready);

    // 换车核对项。另两个加速度上限只在构造求解器时使用。
    struct VehicleSettings
    {
      double yaw_offset, pitch_offset;  // rad
      double yaw_vel_limit = 60.0 / 57.3;  // rad/s，0 不限
      double cmd_gimbal_tol = 0.0;  // rad，平移时的指令与反馈容差
    } vehicle_;

    double small_armor_tolerance, big_armor_tolerance;
    double tower_and_base_armor_tolerance_;

    // 开火迟滞 + 进窗确认(yaml fire_exit_scale / fire_confirm_time, 均可缺省)
    double fire_exit_scale_ = 1.0;    // 开火后窗口放宽倍数, 1.0 = 无迟滞(原行为)
    double fire_confirm_time_ = 0.0;  // s，确认时间；即使为零也需要第二次观测。
    double fire_max_duration_ = 0.0;   // s, 一次开火最长持续时间, 0 = 不限制
    double fire_switch_settle_time_ = 0.0;  // s, 换板后等待云台到新板中心
    enum class Confirmation { idle, pending, confirmed };
    Confirmation confirmation_ = Confirmation::idle;
    std::chrono::steady_clock::time_point fire_cand_start_t_{};
    std::chrono::steady_clock::time_point fire_cand_measurement_{};
    std::chrono::steady_clock::time_point last_measurement_{};
    std::chrono::steady_clock::time_point fire_last_call_t_{};
    double fire_last_armor_yaw_ = 0.0;
    std::chrono::steady_clock::time_point fire_block_until_t_{};
    std::chrono::steady_clock::time_point fire_started_t_{};
    bool fire_spent_ = false;          // 本块板已开过一次火, 换板/丢目标前不再开火
    double fire_center_ratio_ = 1.0;   // 起火窗口相对开火窗口的比例, 1.0 = 不收窄

    double translation_spin_limit_ = 0.6;  // rad/s，平移判据的转速上限
    double trans_fire_speed_ = 0.3;       // m/s, 车速超过它算平移
    double fire_brake_decel_ = 0.0;       // m/s^2, 50ms 内减速超过它算急刹, 0 = 关
    double fire_brake_hold_ = 0.15;       // s, 急刹后多久不开火
    std::chrono::steady_clock::time_point fire_brake_until_t_{};
    std::deque<std::pair<std::chrono::steady_clock::time_point, double>> fire_speed_hist_;
    double fire_decel_ratio_ = 0.0;    // 车速在窗口内掉了这个比例就不开火, 0 = 关
    double fire_decel_window_ = 0.1;   // s
    std::deque<std::pair<std::chrono::steady_clock::time_point, double>> fire_decel_hist_;
    double fire_trans_aim_tol_ = 0.0;  // rad, 平移时 |指令-板预测| 门限, 0 = 关(用原窗口)
    double fire_trans_hold_scale_ = 1.25;  // 开火中门限放宽倍数

    public:
    int debug_fire_gate_ = 0;           // check_fire 每道门: 1 不在窗口 2 云台离指令远 4 换板等待 8 急刹 16 已用完
    double debug_fire_win_deg_ = 0.0;   // 开火窗口半宽(度)
    double debug_fire_delta_deg_ = 0.0; // 判开火用的角度差(度)
    double debug_fire_dgim_deg_ = 0.0;  // 指令离云台(度)
    bool debug_fire_trans_ = false;
    // Predicted-frame face: plate angle vs facing point AFTER predicting to bullet
    // arrival time. 0 = on time, >0 = late, <0 = early. Never wraps at 90 deg.
    double debug_fire_pface_deg_ = 0.0;     // 本周期走的是平移开火判断
    private:
    TinySolverPtr yaw_solver_;
    TinySolverPtr pitch_solver_;

  };

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP
