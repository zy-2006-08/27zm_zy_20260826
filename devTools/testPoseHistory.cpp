#include "../hardware/gimbal/gimbal.hpp"

#include <cassert>
#include <thread>

int main()
{
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  using Q = Eigen::Quaterniond;
  const auto t = Clock::now();
  const auto a = Q::Identity();
  const Q b(Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ()));
  io::PoseHistory history;
  assert(!history.wait_for_first(0ms));
  assert(!history.try_q(t, 0ms));
  history.push(t, b);
  history.push(t, a);
  assert(history.wait_for_first(0ms));
  assert(history.try_q(t, 0ms).value().isApprox(a));
  assert(!history.try_q(t - 1ns, 0ms));
  const auto start = Clock::now();
  assert(!history.try_q(t + 1ms, 5ms));
  const auto elapsed = Clock::now() - start;
  assert(elapsed >= 5ms && elapsed < 1s);

  std::thread receiver([&] {
    std::this_thread::sleep_for(5ms);
    history.push(t + 2ms, b);
  });
  auto mid = history.try_q(t + 1ms, 500ms);
  receiver.join();
  assert(mid && mid->isApprox(Q(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()))));
  history.push(t + 1ms, a);  // 乱序包不改写历史
  assert(history.try_q(t + 1ms, 0ms).value().isApprox(*mid));
  assert(history.try_q(t + 2ms, 0ms).value().isApprox(b));
  history.push(t + 1s, a);
  assert(!history.try_q(t + 500ms, 0ms));
  assert(history.try_q(t + 501ms, 0ms, Clock::duration::max()).value().isApprox(*mid));
  assert(!history.try_q(t + 2s, 0ms, Clock::duration::max()));
  assert(history.try_q(t + 1s, 0ms).value().isApprox(a));
  history.push(t + 1s + 2ms, b);
  assert(history.try_q(t + 1s + 1ms, 0ms).value().isApprox(*mid));
  history.clear();
  assert(!history.try_q(t + 1s, 0ms));
  for (int i = 0; i <= 1000; ++i) history.push(t + i * 1ms, a);
  assert(!history.try_q(t, 0ms));
  assert(history.try_q(t + 1ms, 0ms));

  io::MappedPoseHistory mapped;
  assert(!mapped.try_q(t + 1ms, 0ms));  // 收包历史已有值，映射历史仍为空
  mapped.update(t, a);
  mapped.update(t + 10ms, b);
  assert(mapped.try_q(t + 5ms, 0ms).value().isApprox(*mid));
  assert(history.try_q(t + 5ms, 0ms).value().isApprox(a));
  mapped.update(t + 20ms + 1ns, a);
  assert(!mapped.try_q(t + 15ms, 0ms));
  const auto epoch = mapped.epoch();
  mapped.update(std::nullopt, b);
  assert(mapped.epoch() != epoch);
  assert(!mapped.try_q(t + 10ms, 0ms));
  mapped.update(t + 22ms, b);
  assert(!mapped.try_q(t + 21ms, 0ms));
  const auto relocked = mapped.epoch();
  mapped.update(t, a);
  assert(mapped.epoch() != relocked);
  assert(!mapped.try_q(t + 22ms, 0ms));
  assert(mapped.try_q(t, 0ms).value().isApprox(a));
  mapped.clear();
  assert(!mapped.try_q(t, 0ms));
  const auto wait = Clock::now();
  assert(!mapped.try_q(t, 5ms));
  assert(Clock::now() - wait >= 5ms && Clock::now() - wait < 1s);
}
