#include "hardware/CameraClock.hpp"

#include <cassert>
#include <random>

using namespace std::chrono_literals;

int main()
{
  const auto start = std::chrono::steady_clock::time_point{} + 12h;
  constexpr uint64_t base = (1ULL << 60) + 123;
  for (int seed = 0; seed < 100; ++seed)
  {
    std::mt19937 rng(seed);
    const bool hik = seed % 2;
    const double ticks_per_us = hik ? 125 * 1.000040 : 1000 * 0.999940;
    const std::optional<uint64_t> hz = hik ? std::nullopt : std::optional<uint64_t>(1000000000);
    const auto ticks = [&](int us) { return base + uint64_t(us * ticks_per_us); };
    io::CameraClock clock;
    for (int i = 0; i < 40; ++i)
    {
      // 给 1 秒门限留出抖动余量，避免第 5 个中点恰好落在门限前。
      const int us = i * 251000;
      const auto host = start + 251ms * i;
      // 锁存命令的往返不对称；第 11 次模拟 USB 卡顿。
      clock.add(host - 100us - 1us * (rng() % 200), ticks(us),
                host + 100us + 1us * (rng() % 200) + (i == 10 ? 30ms : 0ms), hz);
      const auto received = host + 80ms + 1us * (rng() % 10000);
      const auto mapped = clock.map(ticks(us + 76000), received);
      if (i < 4) assert(!mapped);
      else assert(mapped && std::chrono::abs(*mapped - (host + 76ms)) < 250us);
    }
    assert(!clock.map(UINT64_MAX, start + 10s));
    assert(!clock.map(ticks(12750000), start + 12750ms)); // 锁存失联
    clock.add(start + 10s, 10, start + 10s + 200us, hz); // 相机计时器复位
    assert(!clock.map(ticks(10000000), start + 10s + 4ms));
  }

  io::CameraClock clock;
  for (int i = 0; i < 5; ++i)
    clock.add(start + 250ms * i, base + 250000 * i, start + 250ms * i + 200us, 1000000000);
  assert(!clock.map(base + 1000000, start + 1004ms)); // 读回频率与实际增速不符
  io::CameraTiming frame;
  frame.received_at = start + 2s;
  clock.update(frame, [] { assert(false); return 0; }); // 无锁存节点不发命令
  assert(!frame.mapped_at && !frame.latch_samples);
}
