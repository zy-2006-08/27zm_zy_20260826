#include <fstream>
#include <iostream>
#include <regex>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>
#include "hardware/gimbal/gimbal.hpp"
#include "src/FrameTiming.hpp"
#include "vision/detection/YoloSelector.hpp"
#include "vision/tracking/ArmorTracker.hpp"
#include "vision/planning/AimPlanner.hpp"

using namespace auto_aim;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
extern Clock::duration sim_solve_time;

static cv::Point2f center(const std::vector<cv::Point2f> & points)
{
  return (points.at(0) + points.at(1) + points.at(2) + points.at(3)) * 0.25f;
}

int main(int argc, char ** argv)
{
  if (argc != 2 || !std::regex_match(argv[1], std::regex("/dev/pts/[0-9]+"))) return 2;
  const std::string config = "../configs/AutoAim.yaml";
  auto yaml = YAML::LoadFile(config);
  yaml["com_port"] = argv[1];
  std::ofstream("virtual.yaml") << yaml;
  io::Gimbal gimbal("virtual.yaml");
  const auto pose = gimbal.state();
  if (!pose.has_pose_time || pose.enemy_color != 0) return 3;
  auto q = gimbal.try_q(pose.received_at, 10ms);
  if (!q) return 4;
  YOLO model(config, false);
  Solver solver(config);
  solver.set_R_gimbal2world(*q);
  Tracker tracker(config, &solver);
  Planner planner(config);
  std::ofstream log("frames.tsv");
  std::ofstream timings("stages.tsv");
  const auto start = frame_timing::Clock::now();
  const auto project = [&](const Eigen::Vector4d & p) {
    return center(solver.reproject_armor(p.head<3>(), p[3], ArmorType::small, ArmorName::three));
  };
  std::uint64_t original_track = 0;
  for (int i = 0; i < 400; ++i) {
    const auto t = start + i * 20ms;
    const double phase = std::max(0, i - 60) * 0.04;
    const Eigen::Vector3d truth(3, 0.42 * std::sin(phase), 0.12);
    auto points = solver.reproject_armor(truth, 0, ArmorType::small, ArmorName::three);
    const bool visible = !(i >= 140 && i < 143) && !(i >= 240 && i < 260);
    log << i << '\t' << visible;
    for (auto p : points) log << '\t' << p.x << '\t' << p.y;

    // 模型单独看合成图。即便返回空，也不把注入的角点算作模型检出。
    int boxes = -1;
    if (visible && i % 25 == 0) {
      cv::Mat image(1080, 1440, CV_8UC3, cv::Scalar(22, 22, 22));
      cv::line(image, points[0], points[3], {40, 40, 255}, 7);
      cv::line(image, points[1], points[2], {40, 40, 255}, 7);
      cv::putText(image, "3", center(points) + cv::Point2f(-12, 13), cv::FONT_HERSHEY_SIMPLEX,
                  1.2, {255, 255, 255}, 3);
      boxes = model.detect(image).size();
    }
    std::list<Armor> armors;
    if (visible) {
      armors.emplace_back(10, 0.99f, cv::boundingRect(points), points);
      armors.back().priority = ArmorPriority::third;
    }
    sim_solve_time = {};
    const auto track_start = Clock::now();
    const auto track_state = gimbal.state();
    const auto targets = tracker.track(armors, t, TrackSample{track_state.enemy_color, track_state.mode});
    const auto track_time = Clock::now() - track_start;
    log << '\t' << boxes << '\t' << tracker.state();
    if (!armors.empty() && armors.front().pose_valid) {
      const auto & p = armors.front().xyz_in_world;
      log << '\t' << p[0] << '\t' << p[1] << '\t' << p[2] << '\t' << (p - truth).norm() * 1000;
    } else log << "\t\t\t\t";
    std::optional<Target> target;
    if (!targets.empty()) {
      const auto & a = targets.front();
      auto tracked = project(a.armor_xyza_list().at(a.last_id));
      log << '\t' << tracked.x << '\t' << tracked.y;
      // 固定姿态始终新鲜；只测图像观测过期，不模拟线程调度与实际传输延迟。
      if (frame_timing::usable(t, a.last_measurement(), t, {})) target = a;
    } else log << "\t\t";
    planner.clock_override = t;
    const auto plan_start = Clock::now();
    const auto plan = planner.plan(target, pose.bullet_speed, 0);
    if ((!target && plan.control) || (plan.fire && !plan.control)) return 6;
    // 短时缺图沿用旧观测；长时缺图先过期，再丢轨，重建时不能沿用旧确认。
    if (i == 139 && target) original_track = target->track_id();
    if (i >= 140 && i <= 143 && (!target || target->track_id() != original_track ||
        target->last_measurement() != start + (i == 143 ? 143 : 139) * 20ms)) return 8;
    if (i == 243 && (!target || target->track_id() != original_track)) return 9;
    if (i >= 244 && i < 260 && (target || plan.control || plan.fire)) return 10;
    if (i == 244 && targets.empty()) return 11;
    if (i == 259 && (!targets.empty() || tracker.state() != "lost")) return 12;
    if (i == 260 && (!target || target->track_id() == original_track || plan.fire)) return 13;
    if (plan.control) {
      for (float value : {plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel, plan.pitch_acc})
        if (!std::isfinite(value)) return 7;
    }
    const auto plan_time = Clock::now() - plan_start;
    const auto ns = [](Clock::duration d) { return std::chrono::duration_cast<std::chrono::nanoseconds>(d).count(); };
    timings << ns(sim_solve_time) << '\t' << ns(track_time) << '\t' << (target ? ns(plan_time) : 0) << '\n';
    log << '\t' << bool(target);
    if (plan.control) {
      const auto aim = project(planner.debug_xyza);
      log << '\t' << aim.x << '\t' << aim.y << '\t' << plan.yaw * 180 / CV_PI << '\t' << plan.pitch * 180 / CV_PI;
    } else log << "\t\t\t\t";
    log << '\n';
  }
  log.close();
  std::cout << "PASS short gap, stale cutoff, lost track and independent reacquisition\n";
  timings.close();
  return log.fail() || timings.fail() ? 5 : 0;
}
