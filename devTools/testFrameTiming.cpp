#include "src/FrameTiming.hpp"
#include <cassert>

int main()
{
  using namespace frame_timing;
  using namespace std::chrono_literals;
  const Time now{1s};
  io::CameraTiming frame;
  frame.received_at = now;
  frame.matches_event_profile = true;
  frame.exposure_us = 3500;
  assert(!mapped_frame(frame, {}, 4125us));  // 预热、失锁不能用收图时间代替
  frame.mapped_at = now - 10ms;
  const auto times = mapped_frame(frame, {}, 4125us).value();
  assert(times.observation == now - 8179580ns);
  assert(times.pose_query == now - 4054580ns);
  assert(mapped_frame(frame, {}, -1ms)->observation == times.observation);
  assert(!mapped_frame(frame, times.observation, 4125us));
  assert(!mapped_frame(frame, now, 4125us));
  frame.exposure_us = 5000;
  assert(!mapped_frame(frame, {}, 4125us));
  frame.exposure_us = 3500;
  frame.matches_event_profile = false;
  assert(!mapped_frame(frame, {}, 4125us));
  frame.matches_event_profile = true;
  frame.mapped_at = now;
  assert(!mapped_frame(frame, {}, 4125us));
  frame.mapped_at = now - 102ms;
  assert(!mapped_frame(frame, {}, 4125us));
  assert(usable(now, now - 99ms, now, {}));
  assert(!usable(now, now - 100ms, now, {}));  // 有姿态，没新图或只有预测
  assert(!usable(now, now, now - 100ms, {}));  // 有图，串口断流
  assert(!usable(now, now, {}, {}));
  assert(!usable(now, now + 1ms, now, {}));
  assert(!usable(now, now - 5ms, now, now - 4ms));  // 规划中途对齐失败
  assert(usable(now, now - 3ms, now, now - 4ms));   // 重新观测
  assert(!usable(now + 1ms, now - 99ms, now, {})); // 发送前过期
}
