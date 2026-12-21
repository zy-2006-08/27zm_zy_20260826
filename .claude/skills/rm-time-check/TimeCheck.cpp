#include <algorithm>
#include <charconv>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>

#include "hardware/camera.hpp"
#include "hardware/gimbal/gimbal.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono;
using Clock = steady_clock;

static long long us(Clock::time_point t)
{
  return t == Clock::time_point{} ? -1 : duration_cast<microseconds>(t.time_since_epoch()).count();
}

static void run(std::string_view mode, seconds duration)
{
  const auto start = Clock::now();
  const auto end = start + duration;
  const std::string config = "../configs/sb_long.yaml";
  std::optional<io::Gimbal> gimbal;
  std::optional<io::Camera> camera;
  if (mode != "camera")
  {
    // Gimbal exits the process on open failure. Skip a missing serial device.
    const auto port = tools::read<std::string>(tools::load(config), "com_port");
    if (std::filesystem::exists(port)) gimbal.emplace(config);
    else std::cerr << "Missing serial port: " << port << '\n';
  }
  if (mode == "camera" || mode == "both")
  {
    try
    {
      camera.emplace(config);
      camera->enable_clock_diagnostics();
      std::cerr << "Camera SN=" << camera->get_camera_sn() << '\n';
    }
    catch (const std::exception & e)
    {
      std::cerr << "Camera: " << e.what() << '\n';
    }
  }

  io::CameraTiming cam;
  cv::Mat image;
  Clock::time_point timestamp;
  auto next_probe = start;
  while (Clock::now() < end)
  {
    const auto sample = Clock::now();
    if (gimbal && mode != "listen" && sample >= next_probe)
    {
      gimbal->probe_clock();
      next_probe = Clock::now() + 250ms;
    }
    if (camera) camera->try_read(image, timestamp, &cam);
    const auto imu = gimbal ? gimbal->state() : io::GimbalState{};
    const auto now = Clock::now();
    const bool frame = cam.received_at != Clock::time_point{};
    const bool v2 = imu.has_pose_time && imu.received_at != Clock::time_point{};
    std::ostringstream line;
    line << "RM t_ms=" << duration_cast<milliseconds>(now - start).count()
         << " cam_session=" << (frame ? std::to_string(cam.session) : "-1")
         << " cam_frame=" << (frame ? std::to_string(cam.frame_id) : "-1")
         << " cam_ticks=" << (frame ? std::to_string(cam.device_ticks) : "-1")
         << " cam_rx_us=" << us(cam.received_at)
         << " cam_map_us=" << (cam.mapped_at ? us(*cam.mapped_at) : -1)
         << " imu_rx_us=" << us(imu.received_at)
         << " imu_map_us=" << (v2 && imu.mapped_pose_at ? us(*imu.mapped_pose_at) : -1)
         << " imu_v2=" << v2 << " imu_seq=" << (v2 ? imu.pose_seq : -1)
         << " imu_ticks=" << (v2 ? imu.pose_time_us : -1LL)
         << " rtt_us=" << (v2 && imu.sync_rtt_us > 0 ? static_cast<long long>(imu.sync_rtt_us) : -1)
         << " now_us=" << us(now) << '\n';
    std::cout << line.str() << std::flush;
    const auto next_log = std::min(end, sample + 100ms);
    // The camera's one-slot queue keeps the oldest frame. Drain it between 10 Hz snapshots.
    while (camera && Clock::now() + 5ms < next_log)
    {
      std::this_thread::sleep_for(5ms);
      camera->try_read(image, timestamp, &cam);
    }
    std::this_thread::sleep_until(next_log);
  }
}

int main(int argc, char ** argv)
{
  const std::string_view mode = argc == 3 ? argv[1] : "";
  const std::string_view arg = argc == 3 ? argv[2] : "";
  int seconds_count = 0;
  const auto end = arg.data() + arg.size();
  const auto result = std::from_chars(arg.data(), end, seconds_count);
  if ((mode != "camera" && mode != "listen" && mode != "sync" && mode != "both") ||
      result.ec != std::errc{} || result.ptr != end || seconds_count < 5 || seconds_count > 120)
  {
    std::cerr << "Usage: rm_time_check camera|listen|sync|both <seconds: 5..120>\n";
    return 2;
  }
  run(mode, seconds(seconds_count));
  std::cout << "RM_DONE" << std::endl;
}
