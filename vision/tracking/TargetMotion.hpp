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
    "ekf_angle_r_gate_deg", "ekf_angle_r_bypass_frames", "ekf_angle_r_min_vyaw",
    "ekf_gap_vyaw_limit", "ekf_gap_s", "ekf_gap_max_dvyaw"};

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

    std::chrono::steady_clock::time_point last_measurement() const { return last_update_t_; }
    // 一次建轨一个编号。预测和跨线程复制保留编号，同车号重新建轨也会换号。
    std::uint64_t track_id() const { return track_id_; }
    bool tentative = false;  // 跟踪器尚在确认新目标，只供观测，不参与控制。
    int armor_count() const { return armor_num_; }
    void update(const Armor & armor, const Armor * extra = nullptr);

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

    struct ProcessNoise
    {
      double trans_q = 100.;
      double vyaw_q = 400.;
    } noise;

    private:
    inline static std::atomic<std::uint64_t> next_track_id_{1};
    std::uint64_t track_id_ = next_track_id_.fetch_add(1, std::memory_order_relaxed);
    int armor_num_ = 0;
    bool is_converged_ = false;

    // 单一 EKF 实例
    tools::ExtendedKalmanFilter ekf_;

    std::chrono::steady_clock::time_point t_;

    Eigen::MatrixXd measurement_noise(const Armor & armor);
    Eigen::Vector4d predicted_observation(const Eigen::VectorXd & x, int id) const;
    int outpost_height_step(int id) const;
    Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
    std::chrono::steady_clock::time_point last_update_t_{};  // 上一次观测更新的时刻
  };

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
