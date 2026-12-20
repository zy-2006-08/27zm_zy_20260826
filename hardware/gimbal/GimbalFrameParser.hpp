#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "tools/crc.hpp"

namespace io
{
  struct __attribute__((packed)) GimbalToVision
  {
    uint8_t head[2] = {0x5a, 0x53};  // 偏移 0，帧头
    uint8_t mode;                    // 偏移 2，0: 空闲, 1: 自瞄, 2: 小符, 3: 大符, 4: 长焦
    uint16_t color;                  // 偏移 3，电控取反 CAN2 0x558 的 bit0
    float q[4];                      // 偏移 5，云台姿态四元数，wxyz 顺序
    float bullet_speed;              // 偏移 21，弹速，单位 m/s
    uint16_t bullet_count;           // 偏移 25，子弹累计发送次数
    uint16_t crc16;                  // 偏移 27，CRC16 低字节在前
  };

  // V1 实测帧长 29 字节，不含旧版的 gimbal_yaw / gimbal_pitch，见 tools/serial_monitor.py。
  static_assert(sizeof(GimbalToVision) == 29, "必须与电控实际发送的帧长一致");

  struct __attribute__((packed)) GimbalToVisionV2
  {
    uint8_t head[2] = {0x5a, 0x54};
    uint8_t mode;
    uint16_t color;
    float q[4];
    float bullet_speed;
    uint16_t bullet_count;
    uint32_t pose_time_us;
    uint16_t pose_seq;
    uint16_t crc16;
  };

  static_assert(sizeof(GimbalToVisionV2) == 35 && offsetof(GimbalToVisionV2, pose_time_us) == 27 &&
                offsetof(GimbalToVisionV2, pose_seq) == 31 && offsetof(GimbalToVisionV2, crc16) == 33);

  class GimbalFrameParser
  {
  public:
    void reset() { used_ = 0; }
    std::size_t remaining() const
    {
      if (used_ < v1) return v1 - used_;
      // 只剩 V2 候选；假 V2 头后面的 V1 可能先结束。
      for (std::size_t i = used_ - v1 + 1; i + v1 < v2; ++i)
        if (is_v1(i)) return i + v1 - used_;
      return v2 - used_;
    }

    bool push(uint8_t byte, GimbalToVisionV2 & frame)
    {
      bytes_[used_++] = byte;
      if (used_ == v2 && tools::check_crc16(bytes_, v2))
      {
        std::memcpy(&frame, bytes_, sizeof(frame));
        reset();
        return true;
      }
      // 每个可能的 V1 结束点都立即验包，不等外层 V2 补齐。
      if (used_ >= v1 && is_v1(used_ - v1) && tools::check_crc16(bytes_ + used_ - v1, v1))
      {
        const auto * start = bytes_ + used_ - v1;
        uint8_t converted[v2]{};
        constexpr auto prefix = offsetof(GimbalToVision, crc16);
        std::memcpy(converted, start, prefix);
        std::memcpy(converted + offsetof(GimbalToVisionV2, crc16), start + prefix, sizeof(frame.crc16));
        std::memcpy(&frame, converted, sizeof(frame));
        reset();
        return true;
      }

      // CRC 错时从下一字节找帧头，保留包内的真帧头或末尾单独的 5A。
      std::size_t start = 0;
      while (start < used_)
      {
        const auto len = used_ - start;
        if (bytes_[start] == 0x5a && (len == 1 || (bytes_[start + 1] == 0x53 && len < v1) ||
                                      (bytes_[start + 1] == 0x54 && len < v2))) break;
        ++start;
      }
      if (start != 0)
      {
        used_ -= start;
        std::memmove(bytes_, bytes_ + start, used_);
      }
      return false;
    }

  private:
    static constexpr std::size_t v1 = sizeof(GimbalToVision);
    static constexpr std::size_t v2 = sizeof(GimbalToVisionV2);
    bool is_v1(std::size_t i) const { return bytes_[i] == 0x5a && bytes_[i + 1] == 0x53; }
    uint8_t bytes_[v2];
    std::size_t used_ = 0;
  };
}  // namespace io
