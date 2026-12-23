#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <fmt/core.h>
#include "gimbal.hpp"

#include <opencv2/opencv.hpp>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
  //                构造函数初始化
  Gimbal::Gimbal(const std::string & config_path)
  {
    auto yaml = tools::load(config_path);
    auto com_port = tools::read<std::string>(yaml, "com_port");

    this->gimbal_yaw2vision = tools::read<int>(yaml, "gimbal_y1");
    this->gimbal_pitch2vision = tools::read<int>(yaml, "gimbal_p2");
    this->gimbal_roll2vision = tools::read<int>(yaml, "gimbal_r3");
    if (!tools::valid_gimbal_axes(gimbal_yaw2vision, gimbal_pitch2vision, gimbal_roll2vision))
      throw std::invalid_argument("invalid gimbal axis mapping: expected axes 1, 2, 3 exactly once, with either sign");

    try
    {
      serial_.setPort(com_port);
      serial_.setBaudrate(460800);
      auto timeout = serial::Timeout::simpleTimeout(2);
      serial_.setTimeout(timeout);
      serial_.open();
    }
    catch (const std::exception & e)
    {
      tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
      exit(1);
    }
//           再开一个人手去跑这个函数 读串口数据
    thread_ = std::thread(&Gimbal::read_thread, this);
    if (!history_.wait_for_first(std::chrono::seconds(2)))
      tools::logger()->warn("[Gimbal] No valid pose within 2s; still waiting in receive thread.");
  }

  Gimbal::~Gimbal()
  {
    quit_ = true;
    if (thread_.joinable()) thread_.join();
    serial_.close();
  }

  GimbalMode Gimbal::mode() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return mode_;
  }

  GimbalState Gimbal::state() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }
  std::optional<Eigen::Quaterniond> Gimbal::try_q(std::chrono::steady_clock::time_point t, std::chrono::milliseconds timeout)
  {
    return history_.try_q(t, timeout);
  }

  std::optional<Eigen::Quaterniond> Gimbal::try_mapped_q(ClockSync::Time t, std::chrono::milliseconds timeout)
  {
    const auto epoch = mapped_history_.epoch();
    auto pose = mapped_history_.try_q(t, timeout);
    if (!pose) return std::nullopt;
    // 等待期间不能持有接收锁；断流时也要检查最新姿态是否仍能映射。
    std::lock_guard<std::mutex> lock(mutex_);
    if (epoch != mapped_history_.epoch() || !state_.mapped_pose_at ||
        !clock_sync_.map(state_.pose_time_us, ClockSync::Clock::now()))
      return std::nullopt;
    return pose;
  }

  Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
  {
    // 标定沿用原时间戳，允许两条真实记录之间的长间隔插值。
    auto pose = history_.try_q(t, std::chrono::seconds(2), std::chrono::steady_clock::duration::max());
    if (!pose)
    {
      tools::logger()->error("[Gimbal] No matching pose for calibration frame; check serial input and timestamps.");
      throw std::runtime_error("[Gimbal] No matching pose for calibration frame");
    }
    return *pose;
  }
//                     发送函数             

  void Gimbal::sb_send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel, float pitch_acc, float target_x, float target_y,
    uint8_t target_name)
  {
    sb_tx_data_.mode = control ? (fire ? 2 : 1) : 0;
    sb_tx_data_.yaw = yaw;
    sb_tx_data_.yaw_vel = yaw_vel;
    sb_tx_data_.yaw_acc = yaw_acc;
    sb_tx_data_.pitch = pitch;
    sb_tx_data_.pitch_vel = pitch_vel;
    sb_tx_data_.pitch_acc = pitch_acc;

    // target_x / target_y / target_name 已从协议中移除(见 gimbal.hpp 的说明):
    // 电控 29 字节协议里没有这三个字段的位置。形参保留是为了不改动调用点
    // (RobotMain.cpp:106), 这里显式忽略, 避免 -Wunused-parameter。
    (void)target_x;
    (void)target_y;
    (void)target_name;

    // CRC16 覆盖 head 到 pitch_acc 共 26 字节, 不含 crc16 自身与 end。
    // 与 tools::get_crc16 的约定一致: "len不包括crc16"。
    //
    // 配套电控的 GetReceive_SP 会拒收 CRC 错误帧。
    sb_tx_data_.crc16 = tools::get_crc16(reinterpret_cast<const uint8_t *>(&sb_tx_data_), 26);

    // ---- 发送侧链路诊断 ----
    //
    // 为什么需要它: 云台"不跟随"时, 光看视觉端日志分不清是哪一环断了 ——
    // 识别没出目标? planner 没给 control? 还是包发出去了电控不认?
    // 这三种情况在原来的日志里长得一模一样(都是"程序在正常跑")。
    //
    // 配套电控 Core/Src/my_main.cpp 的 HAL_UARTEx_RxEventCallback 在校验整帧后，
    // 还要检查 IMU、遥控档位、自瞄请求和 buff_status。这里的发送日志不能证明电控采纳了指令。
    //
    // mode 的来源链: 识别到装甲板 -> tracker 确认 -> planner 返回 control=true -> mode=1
    // 任何一环没成, mode 就是 0, 电控收下包也不会动云台 —— 这正是"抖一下就没了"的成因:
    // 偶尔某帧识别成功发了个 1, 云台刚要动, 下一帧又变回 0。
    {
      // TX_MODE_WATCH
      static uint8_t last_mode = 255;

      // mode 跳变时立刻打一条, 这是最有价值的信号
      if (sb_tx_data_.mode != last_mode)
      {
        const auto * p = reinterpret_cast<const uint8_t *>(&sb_tx_data_);
        tools::logger()->info(
          "[Gimbal] mode {} -> {} ({})  yaw={:.2f}deg pitch={:.2f}deg  首字节={:02X} 末字节={:02X}", last_mode == 255 ? 0 : last_mode,
          sb_tx_data_.mode,
          sb_tx_data_.mode == 0 ? "请求停控" : (sb_tx_data_.mode == 1 ? "仅请求控制云台" : "请求控制云台并开火"),
          sb_tx_data_.yaw * 57.2958f, sb_tx_data_.pitch * 57.2958f, p[0], p[sizeof(sb_tx_data_) - 1]);
        last_mode = sb_tx_data_.mode;
      }
    }

    try
    {
      std::lock_guard<std::mutex> lock(serial_write_mutex_);
      if (sb_tx_data_.mode != 0) ++control_attempts_;
      writes_.record(sizeof(sb_tx_data_), [&] {
        return serial_.write(reinterpret_cast<const uint8_t *>(&sb_tx_data_), sizeof(sb_tx_data_));
      });
    }
    catch (const std::exception & e)
    {
      tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
    }

    const auto now = std::chrono::steady_clock::now();
    if (writes_.attempts && now - last_report_ > std::chrono::seconds(2))
    {
      last_report_ = now;
      const auto pct = 100.0 * control_attempts_ / writes_.attempts;
      const auto report = fmt::format(
        "[Gimbal] 本周期尝试写 {} 帧, mode!=0 占 {:.0f}% ({} 帧), 主机完整写入 {}, 非零短写 {}, "
        "零字节 {}, 异常 {} (是否超时未知), 电控是否接收未知",
        writes_.attempts, pct, control_attempts_, writes_.host_full, writes_.short_writes, writes_.zero, writes_.exceptions);
      if (!control_attempts_ || writes_.host_full != writes_.attempts)
        tools::logger()->warn("{}", report);
      else
        tools::logger()->info("{}", report);
      writes_ = {};
      control_attempts_ = 0;
    }
  }
  void Gimbal::probe_clock()
  {
    try
    {
      std::lock_guard<std::mutex> write_lock(serial_write_mutex_);
      ClockRequest request{};
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = ClockSync::Clock::now();
        if (!state_.has_pose_time || now - state_.received_at >= std::chrono::milliseconds(100)) return;
        request.id = ++probe_id_;
        request.crc16 = tools::get_crc16(reinterpret_cast<const uint8_t *>(&request), offsetof(ClockRequest, crc16));
        probe_sent_at_ = ClockSync::Clock::now();  // T1：提交给串口驱动前。
      }
      if (serial_.write(reinterpret_cast<const uint8_t *>(&request), sizeof(request)) == sizeof(request)) return;
      tools::logger()->warn("[时钟对比] 对时请求未写完整");
    }
    catch (const std::exception & e)
    {
      tools::logger()->warn("[时钟对比] 发送失败: {}", e.what());
    }
    std::lock_guard<std::mutex> lock(mutex_);
    probe_sent_at_.reset();
  }

//                    独立线程，一直接收电控发来的数据
  void Gimbal::read_thread()
  {
    tools::logger()->info("[Gimbal] read_thread started.");
    int error_count = 0;

    while (!quit_)
    {
      if (error_count > 50000)
      {
        error_count = 0;
        tools::logger()->warn("[Gimbal] Too many errors, attempting to reconnect...");
        reconnect();
        continue;
      }

      // 串口库会等到读满或超时。只读当前帧还缺的字节，最多在最后一字节出一帧。
      uint8_t bytes[sizeof(GimbalToVisionV2)];
      size_t count;
      try
      {
        count = serial_.read(bytes, parser_.remaining());
      }
      catch (const std::exception & e)
      {
        tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
        reconnect();
        error_count++;
        continue;
      }
      const auto t = std::chrono::steady_clock::now();
      GimbalToVisionV2 frame;
      ClockReply reply;
      auto kind = FrameKind::None;
      for (size_t i = 0; i < count; ++i)
        kind = parser_.push(bytes[i], frame, reply);
      if (kind == FrameKind::Sync)
      {
        // T4：收完整帧。对时应答不能刷新姿态、控制状态或超时计时。
        std::lock_guard<std::mutex> lock(mutex_);
        if (probe_sent_at_ && reply.id == probe_id_)
        {
          clock_sync_.add(*probe_sent_at_, reply.t2_us, reply.t3_us, t);
          if (state_.mapped_pose_at && !clock_sync_.map(state_.pose_time_us, t))
          {
            state_.mapped_pose_at.reset();
            mapped_history_.clear();
          }
          probe_sent_at_.reset();
        }
        continue;
      }
      if (kind == FrameKind::None)
      {
        error_count++;
        continue;
      }

      const bool v2 = frame.head[1] == 0x54;
      if (!v2)
      {
        // 即使 V1 四元数无效，也不能继续读取上一段 V2 姿态。
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.has_pose_time)
        {
          clock_sync_.reset();
          probe_sent_at_.reset();
          state_.has_pose_time = false;
          state_.mapped_pose_at.reset();
          mapped_history_.clear();
        }
      }
      Eigen::Quaterniond q_(frame.q[0], frame.q[1], frame.q[2], frame.q[3]);
      const double norm2 = q_.squaredNorm();
      if (!std::isfinite(norm2) || norm2 == 0) continue;
      auto ypr = tools::eulers(q_, 2, 1, 0);
      if (!ypr.allFinite()) continue;
      error_count = 0;

      float yaw = ypr[abs(gimbal_yaw2vision) - 1];
      // ★PITCH_SIGN_TEST: 在【组装四元数之前】对 pitch 取负。
      //   与改 yaml 的 gimbal_p2 不等价: eulers() 里 eulers[1] 由 acos 得出、与另两轴耦合,
      //   单独翻 ypr 下标的符号不等于翻旋转方向; 这里改的是喂给 AngleAxisd(pitch, UnitY())
      //   的量, 直接决定 R_gimbal2world_ 的 pitch 旋转方向。
      //   基线(未改时)实测: 静止装甲板 + 手动抬云台 14 度, obs_z 漂移 range = 0.506 m,
      //   斜率 0.036 m/deg, 恰为几何上"完全不补偿"值 0.0173 m/deg 的 2.08 倍 ——
      //   2 倍是符号反接的特征(误差 = 真值 - (-真值) = 2*真值)。

      float pitch = -ypr[abs(gimbal_pitch2vision) - 1];
      float roll = ypr[abs(gimbal_roll2vision) - 1];

      yaw = gimbal_yaw2vision > 0 ? yaw : -yaw;
      pitch = gimbal_pitch2vision > 0 ? pitch : -pitch;
      roll = gimbal_roll2vision > 0 ? roll : -roll;

      Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *    // 绕Z轴旋转yaw
                             Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *  // 绕Y轴旋转pitch
                             Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());    // 绕X轴旋转roll

      std::lock_guard<std::mutex> lock(mutex_);
      auto ypr_now = tools::eulers(q, 2, 1, 0);
      state_.yaw = ypr_now[0] * 57.3;      //解算出的度数
      state_.pitch = ypr_now[1] * 57.3;

      // 收到模，颜色，弹速
      state_.mode = frame.mode;
      state_.enemy_color = !frame.color;
      state_.bullet_speed = frame.bullet_speed;
      state_.bullet_count = frame.bullet_count;
      state_.has_pose_time = v2;
      state_.pose_time_us = frame.pose_time_us;
      state_.pose_seq = frame.pose_seq;
      state_.received_at = t;
      state_.mapped_pose_at = v2 ? clock_sync_.map(frame.pose_time_us, t) : std::nullopt;
      mapped_history_.update(state_.mapped_pose_at, q);
      state_.sync_rtt_us = clock_sync_.rtt_us();
      state_.sync_drift_ppm = clock_sync_.drift_ppm();
      history_.push(t, q);
      switch (frame.mode)
      {
        case 0:
          mode_ = GimbalMode::IDLE;
          break;
        case 1:
          mode_ = GimbalMode::AUTO_AIM;
          break;
        case 2:
          mode_ = GimbalMode::SMALL_BUFF;
          break;
        case 3:
          mode_ = GimbalMode::BIG_BUFF;
          break;
        case 4:
          mode_ = GimbalMode::LONG_FOCAL_LENGTH;
          break;
        default:
          mode_ = GimbalMode::IDLE;
          tools::logger()->warn("[Gimbal] Invalid mode: {}", frame.mode);
          break;
      }
    }

    tools::logger()->info("[Gimbal] read_thread stopped.");
  }
// 重连
  void Gimbal::reconnect()
  {
    parser_.reset();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state_.received_at = {};
      state_.has_pose_time = false;
      state_.pose_time_us = 0;
      state_.pose_seq = 0;
      state_.mapped_pose_at.reset();
      mapped_history_.clear();
      state_.sync_rtt_us = state_.sync_drift_ppm = 0;
      clock_sync_.reset();
      probe_sent_at_.reset();
    }
    history_.clear();
    int max_retry_count = 10;
    for (int i = 0; i < max_retry_count && !quit_; ++i)
    {
      tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
      try
      {
        std::lock_guard<std::mutex> lock(serial_write_mutex_);
        serial_.close();
      }
      catch (const std::exception & e)
      {
        tools::logger()->warn("[Gimbal] Failed to close serial: {}", e.what());
      }
      std::this_thread::sleep_for(std::chrono::seconds(1));
      if (quit_) break;

      try
      {
        std::lock_guard<std::mutex> lock(serial_write_mutex_);
        serial_.open();  // 尝试重新打开
        tools::logger()->info("[Gimbal] Reconnected serial successfully.");
        break;
      }
      catch (const std::exception & e)
      {
        tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    }
  }

}  // namespace io
