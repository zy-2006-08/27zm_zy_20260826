#pragma once

#include <chrono>
#include "hardware/CameraTiming.hpp"

namespace frame_timing
{
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  using Ms = std::chrono::milliseconds;

  // 与跟踪器的 0.1s 断帧重置一致。预测推进的时间不能算一次新观测。
  constexpr Ms max_age{100};
  constexpr Ms pose_wait{10};

  inline bool fresh(Time now, Time sample)
  {
    return sample != Time{} && sample <= now && now - sample < max_age;
  }

  struct Alignment
  {
    Time observation;
    Time pose_query;
  };

  inline std::optional<Alignment> mapped_frame(const io::CameraTiming & frame, Time previous,
                                                Clock::duration pose_offset)
  {
    // 仅适用于实测的海康 3500 us / 120 FPS。IMU 相对延迟只影响查姿态，不推迟观测。
    if (!frame.matches_event_profile || frame.exposure_us != 3500.0 || !frame.mapped_at) return std::nullopt;
    const auto midpoint = *frame.mapped_at + std::chrono::nanoseconds(1820420);
    if (midpoint <= previous || !fresh(frame.received_at, midpoint)) return std::nullopt;
    return Alignment{midpoint, midpoint + pose_offset};
  }

  inline bool usable(Time now, Time observation, Time pose, Time invalidated)
  {
    return observation > invalidated && fresh(now, observation) && fresh(now, pose);
  }
}
