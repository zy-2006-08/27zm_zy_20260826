#pragma once

#include <chrono>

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

  inline bool usable(Time now, Time observation, Time pose, Time invalidated)
  {
    return observation > invalidated && fresh(now, observation) && fresh(now, pose);
  }
}
