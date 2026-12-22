#include "hardware/gimbal/WriteDiagnostics.hpp"
#include "src/TargetPublication.hpp"

#include <cstdlib>
#include <future>
#include <iostream>
#include <stdexcept>

using namespace std::chrono_literals;

#define CHECK(expr) do { if (!(expr)) { std::cerr << "FAIL line " << __LINE__ << ": " #expr << std::endl; std::_Exit(1); } } while (false)

static void outcomes()
{
  io::WriteDiagnostics d;
  int calls = 0;
  for (std::size_t bytes : {29, 7, 0})
  {
    d.record(29, [&] { ++calls; return bytes; });
    CHECK(d.host_full == 1 && d.short_writes == (bytes != 29) && d.zero == (bytes == 0));
  }
  try
  {
    d.record(29, [&]() -> std::size_t { ++calls; throw std::runtime_error("write failed"); });
    CHECK(false);
  }
  catch (const std::runtime_error & e)
  {
    CHECK(std::string(e.what()) == "write failed");
  }
  CHECK(calls == 4 && d.attempts == 4 && d.host_full == 1 && d.short_writes == 1 && d.zero == 1 && d.exceptions == 1);
  std::cout << "attempts=4 host_full=1 short=1 zero=1 exception=1 propagated=1 retries=0 timeout=unknown peer=unknown\n";
}

// 只让失效线程报告锁竞争，确认它已尝试加锁再请求退出。
struct ProbeMutex
{
  std::mutex mutex;
  static inline thread_local std::promise<void> * contended = nullptr;
  void lock()
  {
    if (contended)
    {
      CHECK(!mutex.try_lock());
      contended->set_value();
    }
    mutex.lock();
  }
  void unlock() { mutex.unlock(); }
};

static void blocked_exit()
{
  TargetPublication<ProbeMutex> publication;
  io::WriteDiagnostics d;
  std::atomic<bool> quit{false};
  std::promise<void> entered, release, contended;
  auto gate = release.get_future();
  auto worker = std::async(std::launch::async, [&] {
    const bool committed = publication.commit([] { return true; }, [&] {
      d.record(29, [&] {
        entered.set_value();
        gate.get();
        return std::size_t{29};
      });
    });
    return committed && quit.load();
  });
  entered.get_future().get();
  const auto at = frame_timing::Time{} + 1s;
  auto invalidator = std::async(std::launch::async, [&] {
    ProbeMutex::contended = &contended;
    publication.invalidate(at);
  });
  contended.get_future().get();
  quit = true;
  CHECK(worker.wait_for(0s) == std::future_status::timeout);
  CHECK(invalidator.wait_for(0s) == std::future_status::timeout);
  CHECK(d.attempts == 1 && !d.host_full && !d.short_writes && !d.zero && !d.exceptions);
  CHECK(publication.invalidated() == frame_timing::Time{});
  release.set_value();
  CHECK(worker.get());
  invalidator.get();
  CHECK(publication.invalidated() == at && d.attempts == 1 && d.host_full == 1);
  std::cout << "blocked: quit=1 worker=pending invalidate=pending; released: host_full=1 quit_seen=1 invalidate=done\n";
}

int main()
{
  auto suite = std::async(std::launch::async, [] { outcomes(); blocked_exit(); });
  if (suite.wait_for(5s) != std::future_status::ready) std::_Exit(124);
  suite.get();
  std::cout << "PASS\n";
}
