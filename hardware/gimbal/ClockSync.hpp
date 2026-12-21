#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>

namespace io
{
  class ClockSync
  {
  public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;

    void reset() { *this = ClockSync{}; }
    std::size_t samples() const { return window_.size(); }
    double drift_ppm() const { return (rate_ - 1) * 1e6; } // 正值表示单片机走得快
    double rtt_us() const { return window_.empty() ? 0 : window_.back().rtt; }

    // 返回本次是否入窗；能否换算时间看 map()。
    bool add(Time t1, uint32_t t2, uint32_t t3, Time t4)
    {
      const uint32_t processing = t3 - t2; // 允许在应答期间回绕
      const double elapsed = Us(t4 - t1).count();
      const double rtt = elapsed - processing;
      if (elapsed > 50000 || rtt <= 0 || rtt > 20000) return false;

      const Sample s{t1 + (t4 - t1) / 2, t2 + processing / 2, rtt};
      if (!window_.empty())
      {
        const auto &last = window_.back();
        if (t4 <= last_rx_ || s.host <= last.host) return false;
        const double gap = Us(s.host - last.host).count();
        if (t4 - last_rx_ > timeout) reset();
        else
        {
          if (rtt > best_rtt_ + 1500) return false;
          // 允许约 1% 时钟偏差和两次收发的不对称延迟。
          const double jump = delta(s.device, last.device) - gap;
          if (std::abs(jump) > 0.015 * gap + (rtt + last.rtt) / 2) reset();
        }
      }

      last_rx_ = t4;
      window_.push_back(s);
      while (window_.size() > 32 || s.host - window_.front().host > std::chrono::seconds(8))
        window_.pop_front();
      best_rtt_ = rtt;
      for (const auto &p : window_) best_rtt_ = std::min(best_rtt_, p.rtt);
      window_.erase(std::remove_if(window_.begin(), window_.end(),
          [this](const Sample &p) { return p.rtt > best_rtt_ + 1500; }), window_.end());
      fit();
      return true;
    }

    std::optional<Time> map(uint32_t pose_us, Time received) const
    {
      if (!ready_ || received < last_rx_ || received - last_rx_ > timeout) return std::nullopt;
      const auto &last = window_.back();
      const double dt = (delta(pose_us, last.device) - offset_) / rate_;
      const auto pose = last.host + std::chrono::duration_cast<Clock::duration>(Us(dt));
      const double age = Us(received - pose).count();
      if (age < -2000 || age > 100000) return std::nullopt;
      return pose;
    }

  private:
    using Us = std::chrono::duration<double, std::micro>;
    static constexpr auto timeout = std::chrono::seconds(2);
    struct Sample
    {
      Time host;
      uint32_t device;
      double rtt;
    };

    // 窗口远短于半个计数周期，取最近的有符号差值。
    static int64_t delta(uint32_t a, uint32_t b)
    {
      const uint32_t d = a - b;
      return d <= INT32_MAX ? int64_t(d) : int64_t(d) - (1LL << 32);
    }

    void fit()
    {
      ready_ = false;
      rate_ = 1;
      const auto &last = window_.back();
      if (samples() < 5 || last.host - window_.front().host < std::chrono::seconds(1)) return;

      // 以最新中点为原点，最小二乘拟合 device = rate * host + offset。
      double sx = 0, sy = 0, sxx = 0, sxy = 0;
      for (const auto &p : window_)
      {
        const double x = Us(p.host - last.host).count();
        const double y = delta(p.device, last.device);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
      }
      const double n = samples();
      const double rate = (sxy - sx * sy / n) / (sxx - sx * sx / n);
      if (std::abs(rate - 1) > 0.015) return;
      rate_ = rate;
      offset_ = (sy - rate * sx) / n;
      ready_ = true;
    }

    std::deque<Sample> window_;
    Time last_rx_{};
    double best_rtt_ = 0, rate_ = 1, offset_ = 0;
    bool ready_ = false;
  };
}
