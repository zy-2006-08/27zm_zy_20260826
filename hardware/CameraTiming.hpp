#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

namespace io
{
  // 跟图像一起出队。mapped_at 是帧头时间，不是曝光中点。
  struct CameraTiming
  {
    uint64_t session = 0;  // 每次重新打开相机都换一组，不能跨组计算时间差
    uint64_t frame_id = 0;
    uint64_t device_ticks = 0;  // SDK 原值，不能假定单位或对应的曝光时刻
    std::chrono::steady_clock::time_point received_at{};  // SDK 返回后、图像转换前
    std::optional<double> exposure_us;         // 打开时读回的曝光参数，不是逐帧测量值
    std::optional<double> frame_exposure_raw;  // 海康帧信息原值，可能未启用
    std::optional<uint64_t> tick_hz;
    bool latch_available = false;  // 节点权限满足，不保证执行成功
    std::optional<std::chrono::steady_clock::time_point> mapped_at;
    unsigned latch_samples = 0;
    bool matches_event_profile = false;  // 已实测帧头与曝光事件关系的型号、固件和采集设置
  };
}
