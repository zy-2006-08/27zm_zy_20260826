#include "MotionLog.hpp"
#include "FlowRotation.hpp"
#include "hardware/camera.hpp"
#include <yaml-cpp/yaml.h>
#include <cstdio>
#include <optional>
#include <string_view>

using namespace std::chrono;
using motion::Clock;
using motion::us;

static void collect(bool scene) {
  const char* config = "../configs/sb_long.yaml";
  const auto yaml = YAML::LoadFile(config);
  auto k = yaml["camera_matrix"].as<std::vector<double>>();
  auto d = yaml["distort_coeffs"].as<std::vector<double>>();
  if (k.size()!=9 || d.size()!=5 || yaml["camera_name"].as<std::string>()!="hikrobot" ||
      yaml["camera_sn"].as<std::string>().empty() || yaml["flip"].as<bool>() || yaml["mirror"].as<bool>())
    throw std::runtime_error("请核对海康序列号、内参和图像方向");
  FlowRotation flow(cv::Mat(k).reshape(1,3), cv::Mat(d));
  std::optional<io::Gimbal> imu;
  if (!scene) {
    motion::samples.reserve(40000);
    imu.emplace(config);
    if (!imu->state().has_pose_time) throw std::runtime_error("缺少 V2 姿态");
  }
  io::Camera camera(config);
  if (!scene) camera.enable_clock_diagnostics();
  io::CameraTiming previous{};
  const auto start = Clock::now();
  auto probe = start, last = start;
  int usable = 0, pairs = 0;
  while (Clock::now() - start < (scene ? 3s : 24s)) {
    const auto now = Clock::now();
    if (motion::broken || (imu && now - imu->state().received_at >= 100ms) || now - last > 2s)
      throw std::runtime_error("断流、串口重连或非 V2 姿态");
    if (imu && now >= probe) { imu->probe_clock(); probe = now + 250ms; }
    cv::Mat image;
    Clock::time_point t;
    io::CameraTiming frame;
    if (!camera.try_read(image,t,&frame)) { std::this_thread::sleep_for(500us); continue; }
    last = Clock::now();
    if (frame.session != 1 || image.size()!=cv::Size(1440,1080) || frame.exposure_us != 3500.0 ||
        (previous.session && frame.device_ticks <= previous.device_ticks))
      throw std::runtime_error("相机重连、曝光/尺寸不符或时钟倒退");
    if (last - start < (scene ? 1s : 4s)) continue;
    if ((imu && (!frame.mapped_at || !imu->state().mapped_pose_at)) || last - t >= 100ms)
      throw std::runtime_error("映射未就绪或图像过旧");
    const auto before = Clock::now();
    auto rotation = flow.update(image);
    const auto cost = us(Clock::now()) - us(before);
    if (previous.session) {
      double angle = rotation && frame.frame_id==previous.frame_id+1 ? cv::norm(*rotation) : -1;
      ++pairs;
      if (angle >= 0) ++usable;
      if (!scene) std::printf("FLOW %lld %lld %lld %lld %.12g\n", us(previous.received_at), us(t),
                             us(*previous.mapped_at), us(*frame.mapped_at), angle);
      std::printf("QUALITY %lld %llu %lld %lld %s %d %d\n", us(t),
                  static_cast<unsigned long long>(frame.frame_id-previous.frame_id),
                  us(before)-us(t), cost, flow.reason(), flow.feature_count(), flow.feature_cells());
    }
    previous = frame;
  }
  if (!previous.session || Clock::now() - last >= 100ms) throw std::runtime_error("采集结尾断流");
  if (scene) {
    std::printf("SCENE usable=%d pairs=%d expected=240\n", usable, pairs);
    if (usable < 204) throw std::runtime_error("静止场景可用帧对不足预期的 85%，不要开始转动");
  }
}

int main(int argc, char** argv) try {
  if (argc > 2 || (argc == 2 && std::string_view(argv[1]) != "--scene")) return 2;
  cv::setNumThreads(2);
  collect(argc == 2);
  if (motion::broken) return 1;
  for (const auto& s : motion::samples)
    std::printf("IMU %lld %lld %u %.10g %.10g %.10g %.10g\n", s.rx, s.mapped, s.seq,
                s.q.w(), s.q.x(), s.q.y(), s.q.z());
  return std::fflush(stdout) || std::ferror(stdout);
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s\n", e.what());
  return 1;
}
