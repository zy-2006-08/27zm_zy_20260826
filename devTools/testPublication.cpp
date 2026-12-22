#include "src/TargetPublication.hpp"
#include "tools/thread_safe_queue.hpp"

#include <iostream>
#include <optional>
#include <thread>

namespace
{
  using namespace frame_timing;
  struct Item
  {
    std::uint64_t id;
    Time stamp;
    auto track_id() const { return id; }
    auto last_measurement() const { return stamp; }
  };

  // 用真实互斥量，在发布线程争锁时给提交线程一个确定的握手点。
  struct ObservedMutex
  {
    std::mutex mutex;
    inline static std::atomic<bool> waiting{false};
    inline static thread_local bool held = false;
    void lock()
    {
      if (!mutex.try_lock())
      {
        waiting = true;
        mutex.lock();
      }
      held = true;
    }
    void unlock()
    {
      held = false;
      mutex.unlock();
    }
  };

  enum Change { Switch, Expire, Replace };

  bool run(Change change, bool after)
  {
    const Time now{Ms{1000}}, aligned{Ms{990}};
    TargetPublication<ObservedMutex> publication;
    tools::ThreadSafeQueue<std::optional<Item>, true> queue(1);
    publication.track(1);
    queue.push(Item{1, Time{Ms{980}}});
    auto target = queue.front();
    const auto previous = publication.invalidated();
    auto usable = [&] { return target && publication.usable(*target, now, now); };
    if (!usable()) return false;

    std::atomic<bool> go{false}, published{false};
    std::thread producer([&] {
      while (!go) std::this_thread::yield();
      if (change == Switch)
      {
        publication.track(2);
        queue.push(Item{2, now});
      }
      else
      {
        publication.invalidate(aligned);
        queue.push(std::nullopt);
        if (change == Replace)
        {
          publication.track(1);
          queue.push(Item{1, now});
        }
      }
      published = true;
    });
    if (!after)
    {
      go = true;
      producer.join();
    }

    bool checked = false, ordered = false;
    std::optional<Item> written;
    const bool committed = publication.commit([&] {
      checked = ObservedMutex::held;
      return usable();
    }, [&] {
      if (after)
      {
        ObservedMutex::waiting = false;
        go = true;
        while (!ObservedMutex::waiting && !published) std::this_thread::yield();
      }
      written = target;
      ordered = ObservedMutex::held && !published && usable();
    });
    if (after)
    {
      go = true;
      producer.join();
    }

    const auto next = queue.front();
    const bool next_ok = change == Expire ? !next :
      next && next->stamp == now && next->id == (change == Switch ? 2u : 1u) && publication.usable(*next, now, now);
    const bool ok = checked && committed == after && written.has_value() == after &&
      (!written || (ordered && written->id == 1)) && !usable() && next_ok &&
      publication.invalidated() == (change == Switch ? previous : aligned);
    std::cout << (ok ? "PASS " : "FAIL ") << (change == Switch ? "switch" : change == Expire ? "invalidate" : "empty_then_same_id")
              << (after ? " after" : " before") << " written=" << bool(written) << " write_before_update=" << ordered
              << " old_usable=" << usable() << " next_present=" << bool(next) << '\n';
    return ok;
  }
}

int main()
{
  int failures = 0;
  for (auto change : {Switch, Expire, Replace})
    for (bool after : {false, true})
      if (!run(change, after)) ++failures;
  return failures != 0;
}
