#include "RobotDebug.hpp"

#include <cmath>
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>

#include "FrameTiming.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace robot_debug
{
  void plot_plan(
    tools::Plotter & plotter, double elapsed, const io::GimbalState & gs, const auto_aim::Plan & plan,
    const std::optional<auto_aim::Target> & target, float tx_pitch, bool bullet_count_increased)
  {
    nlohmann::json data;
    data["t"] = elapsed;

    const bool fresh_rx = frame_timing::fresh(frame_timing::Clock::now(), gs.received_at);
    data["gimbal_rx_fresh"] = fresh_rx ? 1 : 0;
    if (fresh_rx)
    {
      data["gimbal_yaw"] = gs.yaw;
      data["gimbal_pitch"] = gs.pitch;
      data["bullet_count_increased"] = bullet_count_increased ? 1 : 0;
    }

    if (target.has_value())
    {
      data["plan_mode"] = plan.control ? (plan.fire ? 2 : 1) : 0;
      data["plan_yaw"] = plan.yaw / CV_PI * 180.;
      data["plan_yaw_vel"] = plan.yaw_vel;
      data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"] = plan.pitch * 57.3;  // 弹道原始值（正 = 抬头）
      // 请求值，负 = 抬头，已取反并限幅；不表示对端采用。
      data["tx_pitch"] = tx_pitch * 57.3;
      data["plan_pitch_vel"] = plan.pitch_vel;
      data["plan_pitch_acc"] = plan.pitch_acc;

      data["fire"] = plan.fire ? 1 : 0;

      // ★单位: plan.target_* 是弧度, 必须乘 57.3 转成度。
      //   否则和同图的 plan_yaw / plan_pitch (已转度) 差 57 倍, 曲线看起来
      //   "压在 0 附近不动", 会被误判成 MPC 参考轨迹恒为 0 / 求解器发散。
      data["target_yaw"] = plan.target_yaw * 57.3;
      data["target_pitch"] = plan.target_pitch * 57.3;
      const auto ekf = target->ekf_x();
      data["target_z"] = ekf[4];
      data["target_vz"] = ekf[5];
      data["tower_h1"] = target->tower_armor_hs[0];
      data["tower_h2"] = target->tower_armor_hs[1];
      data["tower_h3"] = target->tower_armor_hs[2];
      data["tower_armor_h"] = target->tower_armor_h;

      data["ekf_x"] = ekf(0);
      data["ekf_vx"] = ekf(1);
      data["ekf_y"] = ekf(2);
      data["ekf_vy"] = ekf(3);
      data["ekf_z"] = ekf(4);
      data["ekf_vz"] = ekf(5);
      data["ekf_yaw"] = ekf(6) * 57.3;
      data["ekf_vyaw"] = ekf(7) * 57.3;
      data["ekf_r"] = ekf(8);
    }

    plotter.plot(data);
  }

  static void draw_motion(cv::Mat & img, const auto_aim::Solver & solver, const auto_aim::Target & target)
  {
    // 黄线只显示匀速运动半秒的位移，不参与规划。
    const auto ekf_x = target.ekf_x();
    Eigen::Vector3d center_world(ekf_x[0], ekf_x[2], ekf_x[4]);
    Eigen::Vector3d velocity(ekf_x[1], ekf_x[3], ekf_x[5]);
    Eigen::Vector3d pred_center = center_world + velocity * 0.5;
    Eigen::Vector3d v_yaw_axis_tvec = center_world;
    v_yaw_axis_tvec[2] += ekf_x[7] * 0.1;

    auto center_img = solver.reproject_armor(center_world, 0.0, target.armor_type, target.name);
    auto pred_point_img = solver.reproject_armor(pred_center, 0.0, target.armor_type, target.name);
    auto v_yaw_axis_point_img = solver.reproject_armor(v_yaw_axis_tvec, 0.0, target.armor_type, target.name);

    //判空保护，必须有
    if (!center_img.empty() && !pred_point_img.empty())
    {
      // 绘制旋转中心
      cv::circle(img, center_img[0], 5, cv::Scalar(51, 153, 237), -1);

      // 绘制预测点（速度方向）
      cv::circle(img, pred_point_img[0], 8, cv::Scalar(0, 0, 255), -1);

      // 绘制速度方向线
      cv::line(img, center_img[0], pred_point_img[0], cv::Scalar(0, 255, 255), 2);

      // 绘制角速度方向线
      if (!v_yaw_axis_point_img.empty())
      {
        cv::line(img, center_img[0], v_yaw_axis_point_img[0], cv::Scalar(0, 255, 0), 2);
      }
    }
  }

  void draw_target(
    cv::Mat & img, const auto_aim::Solver & solver, const auto_aim::Target & target,
    const Eigen::Quaterniond & q, std::uint64_t frame, const std::optional<AimSnapshot> & aim)
  {
    draw_motion(img, solver, target);
    std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
    for (const Eigen::Vector4d & xyza : armor_xyza_list)
    {
      auto image_points = solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
      tools::draw_points(img, image_points, {235, 206, 135});
    }

    // 淡蓝框是跟踪结果，红框是最近一次完成的规划结果。
    if (!aim) return;
    const auto & aim_xyza = aim->xyza;
    auto image_points = solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
    tools::draw_points(img, image_points, {0, 0, 255});

    if (target.last_id < 0 || static_cast<size_t>(target.last_id) >= armor_xyza_list.size()) return;
    const auto & estimate = armor_xyza_list[target.last_id];
    auto gp = tools::eulers(q, 2, 1, 0)[1] * 57.2958;  // 本帧使用的云台 pitch(度)
    // ★2026-10-05 平移诊断: EKF 中心位置/速度。状态 [x,vx,y,vy,z,vz,yaw,vyaw,r,dr,dz]
    //   v_lat = 垂直于视线的横向速度(左右平移, 影响 yaw 提前量); v_rad = 沿视线的径向速度(靠近/远离)
    const auto ekx = target.ekf_x();
    const double los = std::atan2(ekx(2), ekx(0));
    const double v_rad = ekx(1) * std::cos(los) + ekx(3) * std::sin(los);
    const double v_lat = -ekx(1) * std::sin(los) + ekx(3) * std::cos(los);
    tools::logger()->info(
      "PROBE gp={:.2f} ekf=({:.4f},{:.4f},{:.4f},a={:.2f}) aim=({:.4f},{:.4f},{:.4f},a={:.2f}) "
      "d_ekf_aim=({:.4f},{:.4f},{:.4f}) vyaw={:.3f} r={:.3f} last_id={} "
      "cx={:.3f} cy={:.3f} vx={:.3f} vy={:.3f} v={:.3f} v_lat={:.3f} v_rad={:.3f} "
      "frame={} aim_frame={} cmd_seq={} same_frame={}",
      gp, estimate(0), estimate(1), estimate(2), estimate(3) * 57.2958,
      aim_xyza(0), aim_xyza(1), aim_xyza(2), aim_xyza(3) * 57.2958,
      aim_xyza(0) - estimate(0), aim_xyza(1) - estimate(1), aim_xyza(2) - estimate(2),
      ekx(7), ekx(8), target.last_id,
      ekx(0), ekx(2), ekx(1), ekx(3), std::hypot(ekx(1), ekx(3)), v_lat, v_rad,
      frame, aim->frame, aim->cmd_seq, frame == aim->frame ? 1 : 0);
  }
}  // namespace robot_debug
