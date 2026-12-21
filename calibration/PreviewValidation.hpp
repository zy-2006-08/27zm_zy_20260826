#pragma once

// Included inside calibrate_input.cpp's anonymous namespace.
void preview_validate(nlohmann::json & report, const std::string & config_path, const fs::path & candidate,
                      const CalibrationConfig & config, cv::Size image_size,
                      const std::vector<Sample> & fit, const std::vector<Sample> & holdout)
{
  auto require = [](bool ok, const char * message) {
    if (!ok) throw std::runtime_error(message);
  };
  auto rotation = [](const Eigen::Matrix3d & R) {
    return R.allFinite() && R.isUnitary(1e-6) && R.determinant() > 0;
  };
  const auto & B = config.R_gimbal2imubody;
  require(fit.size() >= 10 && holdout.size() >= 3, "至少采集 10 组标定和 3 组独立验证姿态");
  require(config.pattern_cols >= 3 && config.pattern_rows >= 3 && config.square_size_mm > 0 &&
          std::isfinite(config.square_size_mm) && rotation(B) && image_size.width > 0 && image_size.height > 0,
          "请检查棋盘格参数、图像尺寸和云台到 IMU 的旋转矩阵");
  const size_t count = size_t(config.pattern_cols) * config.pattern_rows;
  std::vector<int> ids;
  std::vector<Eigen::Quaterniond> poses;
  for (const auto * group : {&fit, &holdout})
  {
    for (const auto & s : *group)
    {
      require(s.corners.size() == count && std::abs(s.q.norm() - 1) < 1e-6, "角点数量或 IMU 四元数异常");
      require(std::find(ids.begin(), ids.end(), s.id) == ids.end(), "样本重复，请重新采集");
      ids.push_back(s.id);
      for (auto p : s.corners)
        require(p.x >= 0 && p.y >= 0 && p.x < image_size.width && p.y < image_size.height, "角点无效或超出画面");
      require(std::none_of(poses.begin(), poses.end(), [&](const auto & q) { return q.angularDistance(s.q) < CV_PI / 180; }),
              "姿态重复，请间隔至少 1° 采集，验证时换新姿态");
      poses.push_back(s.q);
    }
  }

  // Relative rotation vectors must span two axes (provisional 8° sweep, 4° transverse).
  std::vector<Eigen::Vector3d> turns;
  Eigen::Vector3d longest = Eigen::Vector3d::Zero();
  for (const auto & s : fit)
  {
    Eigen::AngleAxisd delta(fit.front().q.conjugate() * s.q);
    turns.push_back(delta.angle() * delta.axis());
    if (turns.back().norm() > longest.norm()) longest = turns.back();
  }
  require(longest.norm() >= 8 * CV_PI / 180 && std::any_of(turns.begin(), turns.end(), [&](const auto & v) {
    return longest.normalized().cross(v).norm() >= 4 * CV_PI / 180;
  }), "姿态覆盖不足，请同时扩大左右和上下转动范围");

  const auto camera = calibrate_camera(fit, config, image_size);
  const auto & K = camera.camera_matrix;
  const auto & D = camera.distort_coeffs;
  require(K.size() == cv::Size(3, 3) && K.type() == CV_64F && cv::checkRange(K) && D.total() == 5 &&
          D.type() == CV_64F && cv::checkRange(D) && K.at<double>(0, 0) > 0 && K.at<double>(1, 1) > 0 &&
          K.at<double>(0, 2) >= 0 && K.at<double>(0, 2) < image_size.width && K.at<double>(1, 2) >= 0 &&
          K.at<double>(1, 2) < image_size.height && std::isfinite(camera.reprojection_error), "内参异常，请增加棋盘格覆盖范围");
  report["reprojection_px"] = camera.reprojection_error;
  const auto hand = calibrate_handeye(fit, config, camera);
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  cv::cv2eigen(hand.R_camera2gimbal, R);
  cv::cv2eigen(hand.t_camera2gimbal, t);
  require(rotation(R) && t.allFinite() && hand.camera_ypr.allFinite() && hand.board_ypr.allFinite() &&
          std::isfinite(hand.board_distance), "手眼标定异常，请检查 IMU 和棋盘格方向");

  // A centered board keeps the same origin even when the corner order reverses.
  auto board = handeye_board_points(config);
  const auto center = board.back() * 0.5f;
  for (auto & p : board) p -= center;
  double squared = 0;
  size_t scored = 0;
  auto world_center = [&](const Sample & s, bool test) -> Eigen::Vector3d {
    std::vector<cv::Point3f> object, check;
    std::vector<cv::Point2f> pixels, expected;
    for (size_t i = 0; i < count; ++i)
    {
      // Estimate pose on one checkerboard parity; score only the other parity.
      const bool score = test && (i / config.pattern_cols + i % config.pattern_cols) % 2;
      (score ? check : object).push_back(board[i]);
      (score ? expected : pixels).push_back(s.corners[i]);
    }
    cv::Mat rvec, tvec;
    require(cv::solvePnP(object, pixels, K, D, rvec, tvec) && cv::checkRange(rvec) && cv::checkRange(tvec) &&
            tvec.at<double>(2) > 0, "棋盘格位姿求解失败，请检查角点");
    if (test)
    {
      std::vector<cv::Point2f> projected;
      cv::projectPoints(check, rvec, tvec, K, D, projected);
      for (size_t i = 0; i < expected.size(); ++i)
      {
        const auto d = projected[i] - expected[i];
        squared += d.dot(d);
        ++scored;
      }
    }
    Eigen::Vector3d camera_mm;
    cv::cv2eigen(tvec, camera_mm);
    const Eigen::Vector3d world = B.transpose() * s.q.toRotationMatrix() * B * (R * camera_mm + 1000 * t);
    require(world.allFinite(), "世界坐标计算异常");
    return world;
  };
  std::vector<Eigen::Vector3d> training;
  for (const auto & s : fit) training.push_back(world_center(s, false));
  Eigen::Vector3d reference;
  for (int axis = 0; axis < 3; ++axis)
  {
    std::vector<double> values;
    for (const auto & v : training) values.push_back(v[axis]);
    std::sort(values.begin(), values.end());
    reference[axis] = (values[(values.size() - 1) / 2] + values[values.size() / 2]) / 2;
  }
  std::vector<double> errors;
  for (const auto & s : holdout)
  {
    const double error = (world_center(s, true) - reference).norm();
    require(std::isfinite(error) && std::isfinite(squared), "验证误差计算异常");
    errors.push_back(error);
  }
  std::sort(errors.begin(), errors.end());
  const double p95 = errors[errors.size() - 1 - errors.size() / 20];
  const double rms = std::sqrt(squared / scored);
  report["holdout_px"] = rms;
  report["world_p95_mm"] = p95;
  require(rms <= 1, "独立验证 RMS 超过暂定 1 px，请检查清晰度和角点");
  require(p95 <= 30, "世界坐标 P95 超过暂定 30 mm，请固定棋盘格并检查 IMU 同步");

  const auto staging = candidate.string() + ".pending";
  fs::copy_file(config_path, staging);
  update_calibration_yaml(staging, camera, hand);
  fs::rename(staging, candidate);
  report["candidate_path"] = candidate.string();
  report["advice"] = "仅相对一致性通过（暂定 RMS ≤ 1 px、P95 ≤ 30 mm），未验证绝对位置。仅生成候选，未替换原配置。";
  report["status"] = "PASS";
}

nlohmann::json preview_solve(const std::string & config_path, const fs::path & dir, const CalibrationConfig & config,
                             cv::Size image_size, const std::vector<Sample> & fit, const std::vector<Sample> & holdout)
{
  nlohmann::json report = {{"status", "FAIL"}, {"reprojection_px", -1}, {"holdout_px", -1}, {"world_p95_mm", -1}};
  try
  {
    const auto id = "candidate-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto folder = dir / id;
    if (!fs::create_directory(folder)) throw std::runtime_error("候选目录重复");
    const auto path = folder / "report.json";
    report["candidate_id"] = id;
    report["report_path"] = path.string();
    try
    {
      preview_validate(report, config_path, folder / (id + ".yaml"), config, image_size, fit, holdout);
    }
    catch (const std::exception & e)
    {
      report["advice"] = std::string("标定或验证失败：") + e.what();
    }
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(folder / "report.tmp");
    out << report.dump(2) << '\n';
    out.close();
    fs::rename(folder / "report.tmp", path);
  }
  catch (const std::exception &)
  {
    report["status"] = "FAIL";
    report.erase("candidate_path");
    report.erase("report_path");
    report["advice"] = "候选目录或报告写入失败，请检查权限和磁盘空间";
  }
  return report;
}
