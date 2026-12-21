#include "hardware/camera.hpp"
#include "vision/detection/YoloSelector.hpp"

#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>

using namespace std::chrono;
extern long long backend_us, transfer_sync_us;

static auto us(steady_clock::time_point t)
{
  return duration_cast<microseconds>(t.time_since_epoch()).count();
}

int main()
{
  const std::string cfg = "../configs/sb_long.yaml";
  auto_aim::YOLO yolo(cfg, false);
  cv::Mat image(1080, 1440, CV_8UC3, cv::Scalar::all(0));
  for (int i = 0; i < 10; ++i) yolo.detect(image);
  if (transfer_sync_us <= 0) return 2;
  std::cout << "TRT_warmup_pass" << std::endl;

  std::ofstream out("detected.tsv");
  if (!out) return 3;
  io::Camera camera(cfg);
  camera.enable_clock_diagnostics();
  io::CameraTiming cam;
  steady_clock::time_point stamp;
  auto last = steady_clock::now();
  auto deadline = steady_clock::time_point::max();
  while (steady_clock::now() < deadline) {
    if (!camera.try_read(image, stamp, &cam)) {
      if (steady_clock::now() - last > 3s) return 4;
      std::this_thread::sleep_for(1ms);
      continue;
    }
    const auto pop = steady_clock::now();
    if (deadline == steady_clock::time_point::max()) deadline = pop + 126s;
    if (image.type() != CV_8UC3 || image.rows != 1080 || image.cols != 1440 || cam.session != 1)
      return 5;
    transfer_sync_us = -1;
    const auto detections = yolo.detect(image);
    last = steady_clock::now();
    if (transfer_sync_us <= 0) return 6;
    out << cam.frame_id << ' ' << us(stamp) << ' ' << us(pop) << ' ' << us(last) << ' '
        << backend_us << ' ' << transfer_sync_us << ' ' << detections.size();
    for (const auto & armor : detections) {
      out << ' ' << auto_aim::COLORS.at(armor.color) << ':' << auto_aim::ARMOR_NAMES.at(armor.name);
    }
    out << '\n';
  }
  out.flush();
  if (!out) return 7;
  std::cout << "TRT_done" << std::endl;
}
