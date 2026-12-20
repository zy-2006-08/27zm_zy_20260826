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

  class GimbalFrameParser
  {
  public:
    void reset() { used_ = 0; }
    std::size_t remaining() const { return sizeof(bytes_) - used_; }

    bool push(uint8_t byte, GimbalToVision & frame)
    {
      bytes_[used_++] = byte;
      if (used_ == sizeof(bytes_) && tools::check_crc16(bytes_, used_))
      {
        std::memcpy(&frame, bytes_, sizeof(frame));
        reset();
        return true;
      }

      // CRC 错时从下一字节找帧头，保留包内的真帧头或末尾单独的 5A。
      std::size_t start = used_ == sizeof(bytes_) ? 1 : 0;
      while (start < used_ &&
             (bytes_[start] != 0x5a || (start + 1 < used_ && bytes_[start + 1] != 0x53)))
        ++start;
      if (start != 0)
      {
        used_ -= start;
        std::memmove(bytes_, bytes_ + start, used_);
      }
      return false;
    }

  private:
    uint8_t bytes_[sizeof(GimbalToVision)];
    std::size_t used_ = 0;
  };
}  // namespace io
