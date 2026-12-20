#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>

namespace io
{
  class PoseHistory
  {
    using Time = std::chrono::steady_clock::time_point;
    struct Sample
    {
      Time t;
      Eigen::Quaterniond q;
    };

    std::mutex mutex_;
    std::condition_variable received_;
    std::deque<Sample> samples_;

  public:
    bool wait_for_first(std::chrono::milliseconds timeout)
    {
      std::unique_lock<std::mutex> lock(mutex_);
      return received_.wait_for(lock, timeout, [&] { return !samples_.empty(); });
    }

    void clear()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      samples_.clear();
    }

    void push(Time t, const Eigen::Quaterniond & q)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!samples_.empty() && t < samples_.back().t) return;
      if (!samples_.empty() && t == samples_.back().t) samples_.pop_back();
      samples_.push_back({t, q});
      if (samples_.size() > 1000) samples_.pop_front();
      received_.notify_all();
    }

    std::optional<Eigen::Quaterniond> try_q(
      Time t, std::chrono::milliseconds timeout,
      std::chrono::steady_clock::duration max_gap = std::chrono::milliseconds(10))
    {
      std::unique_lock<std::mutex> lock(mutex_);
      if (!received_.wait_for(lock, timeout, [&] { return !samples_.empty() && samples_.back().t >= t; }))
        return std::nullopt;
      if (t < samples_.front().t) return std::nullopt;

      auto b = std::lower_bound(samples_.begin(), samples_.end(), t,
                                [](const Sample & s, Time time) { return s.t < time; });
      if (b->t == t) return b->q;
      const auto & a = *(b - 1);
      const auto gap = b->t - a.t;
      // TIM8 每 0.625 ms 尝试发送；实机默认超过 16 个周期按断流处理。
      if (gap > max_gap) return std::nullopt;
      const double k = static_cast<double>((t - a.t).count()) / gap.count();
      return a.q.slerp(k, b->q).normalized();
    }
  };
}  // namespace io
