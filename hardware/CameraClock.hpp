#pragma once

#include <cmath>
#include <deque>

#include "CameraTiming.hpp"

namespace io
{
  // 每次打开相机都在采集线程新建一个。只用锁存点拟合，不拿图像到达时间当曝光时间。
  class CameraClock
  {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    using Us = std::chrono::duration<double, std::micro>;
    struct Sample { uint64_t ticks; Time host; };

  public:
    template <typename Latch>
    void update(CameraTiming & frame, Latch latch)
    {
      if (frame.device_ticks <= last_frame_) samples_.clear();
      last_frame_ = frame.device_ticks;
      if (frame.latch_available && frame.received_at >= next_probe_)
      {
        const auto before = Clock::now();
        const int64_t ticks = latch();
        const auto after = Clock::now();
        next_probe_ = after + std::chrono::milliseconds(250);
        if (ticks > 0) add(before, ticks, after, frame.tick_hz);
      }
      frame.latch_samples = samples_.size();
      frame.mapped_at = map(frame.device_ticks, frame.received_at);
    }

    void add(Time before, uint64_t ticks, Time after, std::optional<uint64_t> hz)
    {
      if (!ticks || after <= before || after - before > std::chrono::milliseconds(5)) return;
      const auto host = before + (after - before) / 2;
      if (!samples_.empty())
      {
        const auto & last = samples_.back();
        if (host <= last.host) return;
        if (host - last.host > timeout || ticks <= last.ticks) samples_.clear();
      }
      samples_.push_back({ticks, host});
      if (samples_.size() > 32) samples_.pop_front();
      rate_ = 0;
      const auto & first = samples_.front();
      if (samples_.size() < 5 || host - first.host < std::chrono::seconds(1)) return;

      // 先减去首点再转 double，保留大整数 tick 的低位。拟合 host_us = rate * ticks + offset。
      double sx = 0, sy = 0, sxx = 0, sxy = 0;
      for (const auto & s : samples_)
      {
        const double x = s.ticks - first.ticks;
        const double y = Us(s.host - first.host).count();
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
      }
      const double n = samples_.size();
      const double rate = (sxy - sx * sy / n) / (sxx - sx * sx / n);
      if (!std::isfinite(rate) || rate <= 0 || (hz && std::abs(rate * *hz - 1e6) > 15000)) return;
      offset_ = (sy - rate * sx) / n;
      for (const auto & s : samples_)
      {
        const double error = rate * (s.ticks - first.ticks) + offset_ - Us(s.host - first.host).count();
        if (std::abs(error) > 2000) return;
      }
      rate_ = rate;
    }

    std::optional<Time> map(uint64_t ticks, Time received) const
    {
      if (!rate_ || samples_.empty() || received - samples_.back().host > timeout) return std::nullopt;
      const auto & first = samples_.front();
      if (ticks < first.ticks) return std::nullopt;
      const double dt = rate_ * (ticks - first.ticks) + offset_;
      const double lag = Us(received - first.host).count() - dt;
      if (lag < -2000 || lag > 200000) return std::nullopt;
      return first.host + std::chrono::duration_cast<Clock::duration>(Us(dt));
    }

  private:
    static constexpr auto timeout = std::chrono::seconds(2);
    std::deque<Sample> samples_;
    Time next_probe_{};
    uint64_t last_frame_ = 0;
    double rate_ = 0, offset_ = 0;
  };
}
