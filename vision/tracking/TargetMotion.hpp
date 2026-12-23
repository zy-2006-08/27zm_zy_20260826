#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "vision/detection/ArmorData.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{
  inline constexpr const char * retired_tracker_keys[] = {
    "ekf_angle_r_scale", "ekf_angle_r_max_vyaw", "ekf_angle_r_warmup",
    "ekf_angle_r_gate_deg", "ekf_angle_r_bypass_frames", "ekf_angle_r_min_vyaw"};

  // 定义运动状态枚举
  enum class MotionState
  {
    TRANSLATION,          // 纯平移
    IN_PLACE_ROTATION,    // 原地旋转
    TRANSLATION_ROTATION  // 平移 + 旋转
  };

  class Target
  {
    public:
    ArmorName name;
    ArmorType armor_type;
    int last_id = 0;

    Target() = default;
    Target(const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num, Eigen::VectorXd P0_dig);

    void predict(std::chrono::steady_clock::time_point t);
    void predict(double dt);

    // ★2026-10-07 观测拟合: 最近的原始观测(同一块板, 换板就清空), 给 planner 平移时直接拟合用
    struct ObsSample
    {
      std::chrono::steady_clock::time_point t;
      double x, y;
    };
    std::vector<ObsSample> obs_hist;  // 按时间顺序, 只留最近 0.5s
    std::chrono::steady_clock::time_point last_obs_t() const { return t_; }
    std::chrono::steady_clock::time_point last_measurement() const { return last_update_t_; }
    // 一次建轨一个编号。预测和跨线程复制保留编号，同车号重新建轨也会换号。
    std::uint64_t track_id() const { return track_id_; }
    // 车中心整体平移 (dx, dy), 速度加 (dvx, dvy); 只动 x/y
    void shift_center(double dx, double dy, double dvx, double dvy);
    void update(const Armor & armor);

    const Eigen::VectorXd & ekf_x() const { return ekf_.x; }
    const tools::ExtendedKalmanFilter & ekf() const;
    int last_armor_id() const { return last_id >= 0 && last_id < armor_num_ ? last_id : -1; }
    std::vector<Eigen::Vector4d> armor_xyza_list() const;

    Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;

    bool diverged() const;

    //前哨站
    std::pair<bool, double> tower_armor_hs[3]{};
    double tower_armor_h = 0;
    double tower_armor_hs_datas[3] = {0, 0, 0};
    double last_tower_armor_h[3] = {0, 0, 0};
    int tower_armor_hs_datas_ptr[3] = {0, 0, 0};

    //长短焦
    bool cam_is_short = true;
    bool last_cam_is_short = true;
    std::chrono::steady_clock::time_point cam_is_switch_time_point;  //相机切换时间点；

    int update_count_ = 0;

    private:
    inline static std::atomic<std::uint64_t> next_track_id_{1};
    std::uint64_t track_id_ = next_track_id_.fetch_add(1, std::memory_order_relaxed);
    int armor_num_ = 0;
    bool is_converged_ = false;
    bool converged();

    // 单一 EKF 实例
    tools::ExtendedKalmanFilter ekf_;

    std::chrono::steady_clock::time_point t_;

    // 记录当前的运动状态
    MotionState motion_state_ = MotionState::TRANSLATION;

    Eigen::MatrixXd measurement_noise(const Armor & armor, bool updating);
    int outpost_height_step(int id) const;
    void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle
    Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;

    public:
    // ★2026-10-03 空窗后转速修正限幅 (分支 fix/ekf-switch-vyaw, yaml ekf_gap_vyaw_limit, 缺省关)
    //   详细原因见 TargetMotion.cpp update_ypda() 末尾的注释。
    struct GapVyawConfig
    {
      bool enable = false;
      double gap_s = 0.06;      // 距上次观测超过这么久, 才算"空窗后第一帧"
      double max_dvyaw = 0.3;   // 这一帧 vyaw 最多改多少(rad/s)
      double vyaw_q = 0;        // >0 时覆盖转速过程噪声 v2(原值 400); 0 = 原行为
      double trans_q = 0;       // >0 时覆盖平移过程噪声 v1(原值 100); 0 = 原行为
    };
    GapVyawConfig gap_vyaw_cfg;

    private:
    std::chrono::steady_clock::time_point last_update_t_{};  // 上一次观测更新的时刻
  };

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
