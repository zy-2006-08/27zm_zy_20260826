// Included inside calibrate_input.cpp's anonymous namespace.
void preview_capture(const std::string & config_path, const fs::path & dir, bool demo, bool camera_only)
{
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  using Json = nlohmann::json;
  constexpr double deg = 180.0 / CV_PI;
  const auto config = load_config(config_path);
  const auto pattern = config.pattern_size();
  const auto yaml = tools::load(config_path);
  Json exposure, gain;
  if (yaml["exposure_us"]) exposure = yaml["exposure_us"].as<double>();
  if (yaml["gain"]) gain = yaml["gain"].as<double>();

  std::unique_ptr<io::Camera> camera;
  std::unique_ptr<io::Gimbal> gimbal;
  cv::Mat board;
  if (demo)
  {
    board = cv::Mat(720, 960, CV_8UC3, cv::Scalar::all(235));
    const int side = std::min(board.cols / (pattern.width + 3), board.rows / (pattern.height + 3));
    const int left = (board.cols - (pattern.width + 1) * side) / 2;
    const int top = (board.rows - (pattern.height + 1) * side) / 2;
    for (int y = 0; y <= pattern.height; ++y)
      for (int x = y % 2; x <= pattern.width; x += 2)
        cv::rectangle(board, cv::Rect(left + x * side, top + y * side, side, side), cv::Scalar::all(20), cv::FILLED);
  }
  else
  {
    io::Camera::initSDK();
    camera = std::make_unique<io::Camera>(config_path);
    if (!camera_only) gimbal = std::make_unique<io::Gimbal>(config_path);
  }

  const auto command_path = dir / "command";
  const std::string sn = demo ? "DEMO" : camera->get_camera_sn();
  std::vector<Sample> fit, holdout;
  cv::Size size;
  uint64_t session = 0;
  int frame = 0;
  double peak = 0, fps = 0;
  Clock::time_point previous{}, still_since{}, last_preview{}, message_until{};
  Eigen::Quaterniond anchor = Eigen::Quaterniond::Identity();
  Json result;
  std::string message;
  cv::Mat view = cv::Mat::zeros(240, 320, CV_8UC3);
  Json status = {{"frame", 0}, {"width", 0}, {"height", 0}, {"fps", 0.0}, {"sn", sn},
                 {"exposure_us", exposure}, {"gain", gain}, {"sharp", 0}, {"peak", 0},
                 {"brightness", 0}, {"saturated_pct", 0}, {"black_pct", 0}, {"corners", 0},
                 {"expected", pattern.area()}, {"yaw", nullptr}, {"pitch", nullptr}, {"roll", nullptr},
                 {"stable", false}, {"ready", false}, {"fit", 0}, {"holdout", 0},
                 {"can_solve", false}, {"message", ""}, {"result", nullptr}};

  auto next = Clock::now();
  for (;;)
  {
    std::this_thread::sleep_until(next);
    const auto start = Clock::now();
    next = start + 100ms;
    std::string command;
    std::ifstream(command_path) >> command;
    const bool quit = command == "quit";
    cv::Mat image = board;
    auto t = start;
    io::CameraTiming timing;
    const bool received = !quit && (demo || camera->try_read(image, t, &timing));
    if (received && !demo && (!timing.session || (frame && timing.session != session) || camera->get_camera_sn() != sn))
      throw std::runtime_error("相机会话已变更，请重新采集");
    if (!received || image.empty() || t <= previous || Clock::now() - t > 250ms)
    {
      still_since = {};
      if (command.empty()) continue;
      message = quit ? "已停止预览" : "无新画面，操作已取消";
      message_until = start + 2s;
      status["message"] = message;
      status["ready"] = status["stable"] = status["can_solve"] = false;
      status["yaw"] = status["pitch"] = status["roll"] = nullptr;
      status["fps"] = 0.0;
      publish_preview(dir, view, status);
      fs::remove(command_path);
      if (quit) return;
      continue;
    }
    session = timing.session;
    if (frame && size != image.size()) throw std::runtime_error("相机分辨率已变更，请重新采集");
    size = image.size();
    const auto pose = gimbal ? gimbal->try_q(t, 10ms) : std::nullopt;
    const bool valid = pose && std::abs(pose->norm() - 1) < 0.01;
    Eigen::Quaterniond q = valid ? pose->normalized() : Eigen::Quaterniond::Identity();
    if (!valid) still_since = {};
    else if (still_since == Clock::time_point{} || t - previous > 250ms || anchor.angularDistance(q) * deg > 0.3)
    {
      still_since = t;
      anchor = q;
    }
    previous = t;
    std::vector<cv::Point2f> corners;
    const bool found = find_corners(image, pattern, corners, true) && int(corners.size()) == pattern.area();
    cv::Mat gray, lap;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    cv::Laplacian(gray, lap, CV_64F);
    cv::Scalar mean, sd;
    cv::meanStdDev(lap, mean, sd);
    const double sharp = sd[0] * sd[0];
    peak = std::max(peak, sharp);
    const bool stable = valid && t - still_since >= 400ms && Clock::now() - t <= 250ms;
    const auto near = [&](const Sample & s) { return q.angularDistance(s.q) * deg < 1; };
    const bool duplicate = std::any_of(fit.begin(), fit.end(), near) || std::any_of(holdout.begin(), holdout.end(), near);
    bool ready = stable && found && !duplicate;
    const char * hint = demo ? "演示模式，仅供预览" : camera_only ? "仅相机预览，未连接云台" :
                        !valid ? "等待同步姿态" : !found ? "请完整拍入棋盘格" : !stable ? "请保持静止" :
                        duplicate ? "姿态重复，请换角度" : "可以采集";
    const bool expired = !command.empty() && fs::file_time_type::clock::now() - fs::last_write_time(command_path) > 500ms;
    if (expired)
      message = "指令已过期，请重试";
    else if (command == "save" || command == "holdout")
    {
      message = hint;
      if (ready)
      {
        const int id = int(fit.size() + holdout.size()) + 1;
        const auto png = dir / fmt::format("{}.png", id);
        const auto txt = dir / fmt::format("{}.txt", id);
        if (fs::exists(png) || fs::exists(txt)) throw std::runtime_error("样本编号冲突，请重新采集");
        if (!cv::imwrite(png.string(), image) || !write_q(txt, q))
        {
          fs::remove(png);
          fs::remove(txt);
          throw std::runtime_error("样本保存失败");
        }
        (command == "save" ? fit : holdout).push_back({id, png, q, corners});
        ready = false;
        result = nullptr;
        message = command == "save" ? "已保存拟合样本" : "已保存验证样本";
      }
    }

    const bool enough = fit.size() >= 10 && holdout.size() >= 3;
    const bool can_solve = enough && std::any_of(fit.begin(), fit.end(), [&](const Sample & s) {
      return fit.front().q.angularDistance(s.q) * deg >= 8;
    });
    if (command == "solve" && !expired)
    {
      if (!can_solve) message = enough ? "请扩大采集角度范围" : "至少需要10张拟合和3张验证样本";
      else
      {
        result = nullptr;
        try
        {
          result = preview_solve(config_path, dir, config, size, fit, holdout);
          message = "求解完成，请查看验证结果";
        }
        catch (const std::exception & e) { message = std::string("求解失败：") + e.what(); }
      }
    }

    if (!command.empty()) message_until = Clock::now() + 2s;
    if (demo) image = board.clone();
    if (found) cv::drawChessboardCorners(image, pattern, corners, true);
    view = fit_for_display(image, 960, 720);
    draw_label(view, fmt::format("Sharp {:.0f} / peak {:.0f}   {}", sharp, peak, sn),
               {12, 28}, 0.62, {255, 255, 255});
    const Eigen::Matrix3d & R = config.R_gimbal2imubody;
    const Eigen::Vector3d ypr = tools::eulers(R.transpose() * q.toRotationMatrix() * R, 2, 1, 0) * deg;
    const auto now = Clock::now();
    if (frame) fps = 1.0 / std::chrono::duration<double>(now - last_preview).count();
    last_preview = now;
    status["frame"] = ++frame;
    status["width"] = size.width;
    status["height"] = size.height;
    status["fps"] = fps;
    status["sharp"] = sharp;
    status["peak"] = peak;
    status["brightness"] = cv::mean(gray)[0];
    status["saturated_pct"] = cv::countNonZero(gray >= 250) * 100.0 / gray.total();
    status["black_pct"] = cv::countNonZero(gray <= 5) * 100.0 / gray.total();
    status["corners"] = corners.size();
    status["yaw"] = valid ? Json(ypr[0]) : Json(nullptr);
    status["pitch"] = valid ? Json(ypr[1]) : Json(nullptr);
    status["roll"] = valid ? Json(ypr[2]) : Json(nullptr);
    status["stable"] = stable;
    status["ready"] = ready;
    status["fit"] = fit.size();
    status["holdout"] = holdout.size();
    status["can_solve"] = can_solve;
    status["message"] = now < message_until ? message : hint;
    status["result"] = result;
    publish_preview(dir, view, status);
    if (!command.empty()) fs::remove(command_path);
  }
}
