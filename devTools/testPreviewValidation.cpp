#define main calibration_input_main
#include "calibration/calibrate_input.cpp"
#undef main

int main()
{
  const auto dir = fs::temp_directory_path() / ("preview-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  if (!fs::create_directory(dir)) return 1;
  const auto source = dir / "source.yaml";
  const std::string original = "pattern_cols: 9\npattern_rows: 6\nsquare_size_mm: 30\nR_gimbal2imubody: [-1,0,0,0,-1,0,0,0,1]\n";
  std::ofstream(source) << original;
  const auto config = load_config(source.string());
  const auto & B = config.R_gimbal2imubody;
  const cv::Matx33d K(920, 0, 640, 0, 905, 480, 0, 0, 1);
  const Eigen::Matrix3d R{{0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
  const Eigen::Vector3d t(60, 15, -35), origin(1350, -120, -75);
  std::vector<Sample> fit, holdout;
  for (int i = 0; i < 15; ++i)
  {
    const Eigen::Matrix3d G = (Eigen::AngleAxisd(0.14 * (i % 5 - 2), Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(0.19 * (i / 5 - 1), Eigen::Vector3d::UnitY())).toRotationMatrix();
    Sample s{i, {}, Eigen::Quaterniond(B * G * B.transpose()), {}};
    cv::Mat rot, trans;
    cv::eigen2cv(Eigen::Matrix3d(R.transpose() * G.transpose()), rot);
    cv::eigen2cv(Eigen::Vector3d(R.transpose() * (G.transpose() * origin - t)), trans);
    cv::projectPoints(handeye_board_points(config), rot, trans, K, cv::Mat(), s.corners);
    (i % 6 == 1 ? holdout : fit).push_back(s);
  }
  std::reverse(holdout.front().corners.begin(), holdout.front().corners.end());
  auto solve = [&] { return preview_solve(source.string(), dir, config, {1280, 960}, fit, holdout); };
  const auto good = solve();
  if (good.at("status") != "PASS" || good.at("world_p95_mm") > 1 || good.at("holdout_px") > 0.01)
    throw std::runtime_error(good.dump());
  const fs::path candidate = good.at("candidate_path").get<std::string>();
  if (candidate.stem().string() != good.at("candidate_id") ||
      nlohmann::json::parse(std::ifstream(good.at("report_path").get<std::string>())) != good)
    throw std::runtime_error("candidate/report mismatch");
  auto fail = [&] {
    const auto bad = solve();
    if (bad.at("status") != "FAIL" || bad.contains("candidate_path")) throw std::runtime_error(bad.dump());
    return bad;
  };
  holdout[0].corners[1].x += 30;
  if (fail().at("holdout_px") <= 1) throw std::runtime_error("missed pixel corruption");
  holdout[0].corners[1].x -= 30;
  holdout[0].q = holdout[0].q * Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitY());
  if (fail().at("world_p95_mm") <= 30) throw std::runtime_error("missed IMU corruption");
  holdout[0].q = fit.front().q;
  fail();
  holdout[0].q = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY());
  for (auto & s : fit) s.q = Eigen::AngleAxisd(0.03 * (s.id + 1), Eigen::Vector3d::UnitZ()) *
                             Eigen::AngleAxisd(0.001 * (s.id % 2), Eigen::Vector3d::UnitY());
  if (fail().at("advice").get<std::string>().find("姿态覆盖不足") == std::string::npos)
    throw std::runtime_error("near single axis not detected");
  validate_calibration_values(YAML::LoadFile(candidate.string()));
  std::ifstream input(source);
  if (std::string(std::istreambuf_iterator<char>(input), {}) != original || fs::exists(source.string() + ".bak"))
    throw std::runtime_error("source changed");
  fs::remove_all(dir);
  fmt::print("PASS: {}\n", good.dump());
}
