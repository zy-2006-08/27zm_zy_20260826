// 用 Ozone 实测异常窗口和主机日志里的 EKF 快照回放规划器。
// 数据由 2026-12-25 主机日志（PROBE）与 Ozone yaw.csv 的 13 段异常窗口提取，
// 检验真实异常波形下规划器不再在相邻两块板之间来回跳。
#include "vision/planning/AimPlanner.hpp"
#include "tools/math_tools.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace auto_aim;

namespace
{
  struct Row
  {
    int seg = 0;
    bool in_window = false;
    double t = 0, cx = 0, cy = 0, vx = 0, vy = 0, vyaw = 0, r = 0, l = 0;
    double ez = 0, ea_deg = 0;
    int last_id = 0;
  };

  auto to_time(double seconds)
  {
    using Clock = std::chrono::steady_clock;
    return Clock::time_point{} + std::chrono::duration_cast<Clock::duration>(
             std::chrono::duration<double>(seconds));
  }
}  // namespace

int main(int argc, char ** argv)
{
  if (argc > 3) return 2;
  const std::string fixture = argc > 1 ? argv[1] : "../devTools/ozone_yaw_replay.csv";
  const std::string config = argc > 2 ? argv[2] : "../configs/AutoAim.yaml";
  std::ifstream in(fixture);
  if (!in)
  {
    std::cerr << "cannot open " << fixture << '\n';
    return 2;
  }
  int failures = 0;
  auto check = [&](bool ok, const std::string & name) {
    std::cout << (ok ? "PASS " : "FAIL ") << name << '\n';
    if (!ok) ++failures;
  };

  std::string line;
  if (!std::getline(in, line)) return 2;
  Planner * planner = nullptr;
  std::optional<Target> target;
  int seg = -1;
  int segments = 0, rows = 0, window_rows = 0, control_failures = 0;
  int window_jumps = 0;
  double max_window_step = 0;
  bool has_prev_window = false;
  double prev_window_yaw = 0;

  while (std::getline(in, line))
  {
    if (line.empty()) continue;
    std::stringstream ss(line);
    std::string field;
    std::vector<std::string> f;
    while (std::getline(ss, field, ',')) f.push_back(field);
    if (f.size() < 22) continue;
    Row row;
    row.seg = std::stoi(f[0]);
    row.t = std::stod(f[1]);
    row.cx = std::stod(f[3]);
    row.cy = std::stod(f[4]);
    row.vx = std::stod(f[5]);
    row.vy = std::stod(f[6]);
    row.vyaw = std::stod(f[7]);
    row.r = std::stod(f[8]);
    row.l = std::stod(f[9]);
    row.last_id = std::stoi(f[10]);
    row.ez = std::stod(f[11]);
    row.ea_deg = std::stod(f[12]);
    row.in_window = std::stoi(f[21]) != 0;

    const auto t = to_time(row.t);
    if (row.seg != seg)
    {
      seg = row.seg;
      ++segments;
      delete planner;
      planner = new Planner(config);
      Armor a(10, 0.99f, {1, 1, 50, 20}, {{1, 1}, {51, 1}, {51, 21}, {1, 21}});
      a.name = ArmorName::three;
      a.type = ArmorType::small;
      a.xyz_in_world = {row.cx, row.cy, row.ez};
      a.ypr_in_world.setZero();
      a.ypd_in_world = tools::xyz2ypd(a.xyz_in_world);
      target.emplace(a, t, row.r, 4, Eigen::VectorXd::Ones(11));
      has_prev_window = false;
    }
    target->predict(t);
    Eigen::VectorXd & x = const_cast<Eigen::VectorXd &>(target->ekf_x());
    x.setZero();
    x[0] = row.cx;
    x[1] = row.vx;
    x[2] = row.cy;
    x[3] = row.vy;
    x[4] = row.ez;
    x[6] = tools::limit_rad(row.ea_deg / 57.29577951308232 - row.last_id * CV_PI / 2);
    x[7] = row.vyaw;
    x[8] = row.r;
    x[9] = row.l;
    target->last_id = row.last_id;
    planner->clock_override = t;
    const Plan plan = planner->plan(*target, 24.4, 0.0);
    ++rows;
    if (!plan.control) ++control_failures;

    if (row.in_window)
    {
      ++window_rows;
      const double yaw = plan.yaw * 57.29577951308232;
      if (has_prev_window)
      {
        const double step = std::abs(tools::limit_rad(
          (yaw - prev_window_yaw) / 57.29577951308232)) * 57.29577951308232;
        max_window_step = std::max(max_window_step, step);
        if (step >= 2.0) ++window_jumps;
      }
      prev_window_yaw = yaw;
      has_prev_window = true;
    }
  }
  delete planner;

  check(segments == 13, "13 real Ozone anomaly segments loaded");
  check(rows == 627, "627 real host frames loaded");
  check(window_rows == 51, "51 frames inside real anomaly windows");
  check(control_failures == 0, "planner controls every replay frame");
  check(window_jumps == 0, "no Yaw jump >= 2 deg inside Ozone anomaly windows");
  std::cout << "INFO max in-window Yaw step = " << max_window_step << " deg\n";
  return failures ? 1 : 0;
}
