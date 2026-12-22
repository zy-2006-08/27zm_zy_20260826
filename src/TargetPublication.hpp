#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>

#include "FrameTiming.hpp"

// 单个视觉线程发布。队列仍独立加锁，读取和规划不用等提交。
template <class Mutex = std::mutex>
class TargetPublication
{
public:
  void track(std::uint64_t id)
  {
    if (id == id_.load()) return;
    std::lock_guard<Mutex> lock(mutex_);
    id_.store(id);
  }

  void invalidate(frame_timing::Time at)
  {
    std::lock_guard<Mutex> lock(mutex_);
    invalidated_.store(at);
  }

  frame_timing::Time invalidated() const { return invalidated_.load(); }

  template <class Target>
  bool usable(const Target & target, frame_timing::Time now, frame_timing::Time pose) const
  {
    return target.track_id() == id_.load() &&
      frame_timing::usable(now, target.last_measurement(), pose, invalidated());
  }

  template <class Check, class Submit>
  bool commit(Check check, Submit submit)
  {
    std::lock_guard<Mutex> lock(mutex_);
    if (!check()) return false;
    submit();
    return true;
  }

private:
  Mutex mutex_;
  std::atomic<std::uint64_t> id_{0};
  std::atomic<frame_timing::Time> invalidated_{frame_timing::Time{}};
};
