#include "../hardware/gimbal/ClockSync.hpp"

#include <cassert>

using namespace std::chrono_literals;
using Time = io::ClockSync::Clock::time_point;

static void check_drift(double rate)
{
  io::ClockSync sync;
  // 第 11 次探测的 T2 和 T3 分别在回绕前后。
  const auto device = [rate](int64_t us) {
    return uint32_t(std::llround((us - 2500000) * rate));
  };
  for (int i = 0; i < 60; ++i)
  {
    const int64_t us = i * 250000;
    const auto mid = Time{} + std::chrono::microseconds(us);
    const auto jitter = std::chrono::microseconds(i * 37 % 101);
    // 去程 600us，回程 1200us；中点法会晚约 300us。
    assert(sync.add(mid - 650us - jitter, device(us - 50), device(us + 50), mid + 1250us));
    const auto pose = sync.map(device(us + 200000), mid + 201ms);
    if (i < 4) assert(!pose);
    if (i >= 5)
    {
      assert(pose);
      assert(std::chrono::abs(*pose - (mid + 200ms + 300us)) < 100us);
    }
  }
  assert(sync.samples() == 32);
  assert(std::abs(sync.drift_ppm() - (rate - 1) * 1e6) < 10);
}

int main()
{
  check_drift(1.01);
  check_drift(0.99);

  io::ClockSync sync;
  const auto probe = [&sync](Time mid, uint32_t device) {
    return sync.add(mid - 1ms, device, device, mid + 1ms);
  };
  const auto t = Time{} + 10s;
  for (int i = 0; i < 6; ++i) assert(probe(t + i * 10ms, 9000000 + i * 10000));
  assert(!sync.map(9060000, t + 61ms)); // 样本多，但时间跨度太短
  assert(probe(t + 1s, 10000000));
  assert(sync.map(9999500, t + 1s + 1ms) == t + 1s - 500us);
  assert(!sync.map(10010000, t + 1s + 1ms));
  assert(!sync.map(9800000, t + 1s + 1ms));

  assert(!sync.add(t + 1200ms, 1, 3000, t + 1201ms));
  assert(!sync.add(t + 1200ms, 1, 1, t + 1230ms));
  assert(!sync.add(t + 1200ms, 1, 1, t + 1206ms));
  assert(sync.samples() == 7 && sync.rtt_us() == 2000);
  assert(sync.map(10500000, t + 1501ms) == t + 1500ms);
  assert(!sync.map(12100000, t + 3101ms));
  assert(probe(t + 4s, 13000000));
  assert(sync.samples() == 1);
  for (int i = 1; i <= 4; ++i) assert(probe(t + 4s + i * 250ms, 13000000 + i * 250000));
  assert(sync.map(14000000, t + 5001ms));
  assert(probe(t + 5250ms, 2000)); // MCU 重启
  assert(sync.samples() == 1 && !sync.map(2000, t + 5251ms));
  sync.reset();
  assert(sync.samples() == 0 && sync.rtt_us() == 0 && sync.drift_ppm() == 0);
}
