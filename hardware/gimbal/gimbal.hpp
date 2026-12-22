#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <optional>

#include "serial/serial.h"
#include "GimbalFrameParser.hpp"
#include "ClockSync.hpp"
#include "PoseHistory.hpp"
#include "WriteDiagnostics.hpp"

namespace io
{
//                      算法发给电控的包
  // 算法发给电控的包。总长 29 字节, 必须与电控 GetReceive_SP 严格一致。
  //
  // ★2026-09 修正: 原来这里是 36 字节 —— 尾部是
  //     float target_x; float target_y; uint8_t target_name; uint8_t end;
  //   而电控 RM2023_Lib_V1.2/communication.c 的 GetReceive_SP 判定条件是
  //     if(buf[0] == SP_HEADER && buf[28] == SP_TAIL)   // 0x66 ... 0x11
  //   也就是它只认 29 字节的包, 帧尾必须落在 buf[28]。
  //
  //   36 字节的包里 buf[28] 是 target_x 的某个字节, 几乎不可能等于 0x11,
  //   于是【整包被电控丢弃】—— 云台一次指令都收不到, 表现就是"不跟随"。
  //   这个故障很难从现象看出来: 视觉端日志一切正常(照常发包、识别到了目标),
  //   电控那边也不报错(它只是静默丢弃), 两边都"看起来在工作"。
  //
  //   前 26 字节两边本来就一致(mode + yaw/vel/acc + pitch/vel/acc),
  //   分歧只在尾部: 电控要 crc16(2)+tail(1), 视觉原来发的是
  //   target_x(4)+target_y(4)+target_name(1)+tail(1)。
  //
  //   删掉的 target_x/target_y/target_name 来自 EKF 的整车中心估计
  //   (RobotMain.cpp:83-85), 但电控这版固件的 _SuperPower 结构体里
  //   根本没有对应字段, 收了也没处放, 所以删除不损失任何现有功能。
  //   ⚠️ 若以后要做整车跟随 / 反陀螺预测需要这三个值, 得两边一起改协议。
  struct __attribute__((packed)) sb_VisionToGimbal
  {
    uint8_t head = {0x66};    // 偏移 0，1字节：帧头。电控 SP_HEADER
    uint8_t mode = 0;         // 偏移 1，1字节：0: 不控制, 1: 控制云台但不开火，2:控制云台开火
    float yaw = 0;            // 偏移 2，4字节：目标 yaw 绝对角，单位弧度。电控 SP_OFFSET_YAW=2
    float yaw_vel = 0;        // 偏移 6，4字节：yaw 角速度前馈，单位 rad/s
    float yaw_acc = 0;        // 偏移 10，4字节：yaw 角加速度前馈，单位 rad/s^2
    float pitch = 0;          // 偏移 14，4字节：目标 pitch 绝对角，单位弧度
    float pitch_vel = 0;      // 偏移 18，4字节：pitch 角速度前馈，单位 rad/s
    float pitch_acc = 0;      // 偏移 22，4字节：pitch 角加速度前馈，单位 rad/s^2
    uint16_t crc16 = 0;       // 偏移 26，2字节：CRC16，覆盖前 26 字节。
                              //   配套电控拒收 CRC 错误帧，不刷新指令有效期。
    uint8_t end = {0x11};     // 偏移 28，1字节：帧尾。电控 SP_TAIL, 位置必须是 28
  };

  static_assert(sizeof(sb_VisionToGimbal) == 29, "必须与电控 GetReceive_SP 的 SP_TOTAL_LEN 一致");
//                      没加保险

  // static_assert(sizeof(VisionToGimbal) <= 64);


//            枚举类           
  enum class GimbalMode
  {
    IDLE,              // 空闲
    AUTO_AIM,          // 自瞄
    SMALL_BUFF,        // 小符
    BIG_BUFF,          // 大符
    LONG_FOCAL_LENGTH  //长焦
  };

  struct GimbalState
  {
    float yaw;              // 云台 yaw，单位【度】（gimbal.cpp:310 已乘 57.3）
    float yaw_vel;          // yaw 角速度。注意：下位机没发速度，本字段无人写入，恒为初值
    float pitch;            // 云台 pitch，单位【度】（gimbal.cpp:311 已乘 57.3）
    float pitch_vel;        // pitch 角速度。同上，无人写入
    float q2yaw;            // 由四元数反算的 yaw。本仓库无写入点，只在 RobotMain.cpp:104 被读去画曲线
    float q2pitch;          // 同上，无写入点。（:105 那行画的其实是 gs.pitch，不是 q2pitch）
    uint8_t mode;           // 直接取自收包的 mode 字段（gimbal.cpp:314）
    uint8_t enemy_color;    // !串口 color，即 CAN2 0x558 的 bit0。实机 track() 按 0 红、1 蓝过滤。
    float bullet_speed;     // 弹速，单位 m/s，弹道解算用
    uint16_t bullet_count;  // 子弹累计发射数。上层靠它跳变来判断"是否刚开了一枪"
                            // （RobotMain.cpp:94 的 fired 判断）
    std::chrono::steady_clock::time_point received_at{};  // 零值表示尚未收到有效姿态
    bool has_pose_time{};
    uint32_t pose_time_us{};
    uint16_t pose_seq{};
    // V2 姿态的采样时间；看门狗仍用 received_at。
    std::optional<ClockSync::Time> mapped_pose_at;
    double sync_rtt_us{};
    double sync_drift_ppm{};
  };

  class MappedPoseHistory
  {
    PoseHistory poses_;
    std::optional<ClockSync::Time> latest_;
    std::atomic<uint64_t> epoch_{0};

  public:
    uint64_t epoch() const { return epoch_.load(); }

    // 仅接收线程写入。映射倒退时从新时间段开始，不跨段插值。
    void clear()
    {
      if (!latest_) return;
      poses_.clear();
      latest_.reset();
      ++epoch_;
    }

    void update(std::optional<ClockSync::Time> mapped, const Eigen::Quaterniond & q)
    {
      if (!mapped || (latest_ && *mapped < *latest_)) clear();
      if (!mapped) return;
      poses_.push(*mapped, q);
      latest_ = mapped;
    }

    std::optional<Eigen::Quaterniond> try_q(ClockSync::Time t, std::chrono::milliseconds timeout)
    {
      return poses_.try_q(t, timeout);
    }
  };

  class Gimbal
  {
    public:
    Gimbal(const std::string & config_path);
    ~Gimbal();
    GimbalMode mode() const;
    GimbalState state() const;
    void probe_clock();
    // std::string str(GimbalMode mode) const;
    std::optional<Eigen::Quaterniond> try_q(std::chrono::steady_clock::time_point t, std::chrono::milliseconds timeout);
    std::optional<Eigen::Quaterniond> try_mapped_q(ClockSync::Time t, std::chrono::milliseconds timeout);
    // 标定接口：无法匹配时抛出异常，避免把错误姿态写入标定数据。
    Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);
    void send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel, float pitch_acc);
    void sb_send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel, float pitch_acc, float target_x, float target_y,uint8_t target_name);
    void toggle_debug_mode()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state_.mode = !state_.mode;
    }

    private:
    serial::Serial serial_;
    std::mutex serial_write_mutex_;  // 串口库的 open/close 不持写锁
    std::thread thread_;
    std::atomic<bool> quit_ = false;
    mutable std::mutex mutex_;
    GimbalFrameParser parser_;
    ClockSync clock_sync_;  // 只有接收线程更新拟合结果。
    uint32_t probe_id_ = 0;
    std::optional<ClockSync::Time> probe_sent_at_;
    sb_VisionToGimbal sb_tx_data_;
    WriteDiagnostics writes_;
    std::size_t control_attempts_ = 0;
    std::chrono::steady_clock::time_point last_report_ = std::chrono::steady_clock::now();
    GimbalMode mode_ = GimbalMode::IDLE;
    GimbalState state_{};
    PoseHistory history_;
    MappedPoseHistory mapped_history_;
    int gimbal_yaw2vision, gimbal_pitch2vision, gimbal_roll2vision;
    void read_thread();
    void reconnect();
  };

}  // namespace io

#endif  // IO__GIMBAL_HPP
