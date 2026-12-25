#include "hardware/camera.hpp"

#include <cassert>

using namespace std::chrono_literals;

struct TestCamera : io::CameraBase
{
  TestCamera() : CameraBase("test") {}
  void clear_camera_frame_buffer() override { queue_.clear(); }

  void push(int id, io::CameraTiming timing)
  {
    timing.frame_id = id;
    queue_.push({cv::Mat(1, 1, CV_8U, cv::Scalar(id)), timing.received_at + 2ms, timing});
  }
};

int main()
{
  TestCamera camera;
  cv::Mat image;
  std::chrono::steady_clock::time_point legacy;
  io::CameraTiming frame;
  assert(!camera.try_read(image, legacy, &frame));

  io::CameraTiming first;
  first.session = 1;
  first.device_ticks = 0xabcdef0123456789ULL;
  first.received_at = std::chrono::steady_clock::now();
  first.exposure_us = 3500;
  first.tick_hz = 1000000000;
  first.latch_available = true;
  camera.push(7, {});
  camera.push(8, first);  // 满队列必须整帧替换，不能混用旧帧的时间信息
  camera.read(image, legacy, &frame);
  assert(image.at<uchar>(0, 0) == 8 && frame.frame_id == 8 && frame.session == 1);
  assert(frame.device_ticks == first.device_ticks && legacy == first.received_at + 2ms);
  assert(frame.exposure_us == 3500 && frame.tick_hz == 1000000000 && frame.latch_available);

  camera.push(9, first);
  camera.clear_camera_frame_buffer();
  io::CameraTiming next;
  next.session = 2;
  camera.push(1, next);
  const bool ok = camera.try_read(image, legacy, &frame);
  assert(ok && frame.session == 2 && frame.frame_id == 1 && image.at<uchar>(0, 0) == 1);
  assert(frame.device_ticks == 0 && !frame.tick_hz && !frame.exposure_us && !frame.latch_available);
  assert(legacy == frame.received_at + 2ms && camera.last_read_t == legacy);
}
