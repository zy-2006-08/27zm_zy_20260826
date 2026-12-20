#include "src/FrameTiming.hpp"
#include <cassert>

int main()
{
  using namespace frame_timing;
  using namespace std::chrono_literals;
  const Time now{1s};
  assert(usable(now, now - 99ms, now, {}));
  assert(!usable(now, now - 100ms, now, {}));  // 有姿态，没新图或只有预测
  assert(!usable(now, now, now - 100ms, {}));  // 有图，串口断流
  assert(!usable(now, now, {}, {}));
  assert(!usable(now, now + 1ms, now, {}));
  assert(!usable(now, now - 5ms, now, now - 4ms));  // 规划中途对齐失败
  assert(usable(now, now - 3ms, now, now - 4ms));   // 重新观测
  assert(!usable(now + 1ms, now - 99ms, now, {})); // 发送前过期
}
