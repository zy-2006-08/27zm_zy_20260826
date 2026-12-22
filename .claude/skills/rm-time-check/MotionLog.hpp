#pragma once
#include <atomic>
#include <cstdlib>
#include <vector>
#include "hardware/gimbal/gimbal.hpp"

namespace motion {
using Clock = std::chrono::steady_clock;
inline long long us(Clock::time_point t) {
  return std::chrono::duration_cast<std::chrono::microseconds>(t.time_since_epoch()).count();
}
struct Sample { long long rx, mapped; unsigned seq; Eigen::Quaterniond q; };
// 只有串口线程追加。析构 Gimbal 并 join 后再读，避免打印阻塞串口。
inline std::vector<Sample> samples;
inline std::atomic<bool> broken{false};
inline void pose(const io::GimbalState& s, const Eigen::Quaterniond& q) {
  if (!s.has_pose_time || samples.size() >= 40000) { broken = true; return; }
  samples.push_back({us(s.received_at), s.mapped_pose_at ? us(*s.mapped_pose_at) : -1, s.pose_seq, q});
}
}
