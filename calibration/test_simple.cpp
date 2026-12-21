#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <thread>

#include "hardware/camera.hpp"
#include "tools/exiter.hpp"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  const bool timing_only = argc == 2 && std::string(argv[1]) == "--timing";
  if (argc > 1 && !timing_only)
  {
    std::cerr << "用法：./test_simple [--timing]\n";
    return 1;
  }

  tools::Exiter exiter;
  io::Camera camera("../configs/calibration.yaml");
  if (timing_only) camera.enable_clock_diagnostics();
  cv::Mat img;
  std::chrono::steady_clock::time_point ts, last_log;
  io::CameraTiming timing;
  uint64_t session = 0;

  for (int i = 0; !exiter.exit() && (timing_only || i < 10000);)
  {
    if (!camera.try_read(img, ts, &timing))
    {
      std::this_thread::sleep_for(1ms);
      continue;
    }
    if (timing_only)
    {
      if (session == timing.session && timing.received_at - last_log < 1s) continue;
      session = timing.session;
      last_log = timing.received_at;
      const auto us = [](auto dt) { return std::chrono::duration_cast<std::chrono::microseconds>(dt).count(); };
      const auto show = [](auto value) { return value ? std::to_string(*value) : "未知"; };
      std::cout << "[相机时间] SN=" << camera.get_camera_sn() << " session=" << session
                << " frame=" << timing.frame_id << " ticks=" << timing.device_ticks
                << " Hz=" << show(timing.tick_hz) << " SDK接收us=" << us(timing.received_at.time_since_epoch())
                << " 旧打点晚us=" << us(ts - timing.received_at) << " 打开时曝光us=" << show(timing.exposure_us)
                << " 帧曝光原值=" << show(timing.frame_exposure_raw)
                << " 锁存节点=" << (timing.latch_available ? "可访问" : "未确认")
                << " 样本=" << timing.latch_samples;
      if (timing.mapped_at)
        std::cout << " mapped_us=" << us(timing.mapped_at->time_since_epoch())
                  << " lag_us=" << us(timing.received_at - *timing.mapped_at);
      else
        std::cout << " mapped_us=NA lag_us=NA";
      std::cout << std::endl;
      continue;
    }
    if (!img.empty())
    {
      cv::imshow("Test", img);
      cv::waitKey(1);
      std::cout << "Frame " << i++ << std::endl;
    }
    std::this_thread::sleep_for(10ms);
  }
  return 0;
}
