#include "hikrobot.hpp"

#include <cmath>
#include <cstring>
#include <libusb-1.0/libusb.h>
#include <string_view>

#include "../CameraClock.hpp"
#include "tools/logger.hpp"

using namespace std::chrono_literals;

namespace io
{
  HikRobot::HikRobot(std::string sn, double exposure_us, double gain, const std::string & vid_pid, bool flip, bool mirror,
                     std::optional<double> camera_fps)
  : CameraBase(sn), exposure_us_(exposure_us), gain_(gain), flip_(flip), mirror_(mirror), camera_fps_(camera_fps), daemon_quit_(false), vid_(-1), pid_(-1)
  {
    set_vid_pid(vid_pid);
    if (libusb_init(NULL)) tools::logger()->warn("Unable to init libusb!");

    daemon_thread_ = std::thread{[this] {
      tools::logger()->info("HikRobot's daemon thread started.");

      capture_start();

      while (!daemon_quit_)
      {
        std::this_thread::sleep_for(100ms);

        if (capturing_) continue;

        const bool was_grabbing = capture_thread_.joinable();
        capture_stop();
        if (was_grabbing) reset_usb();
        capture_start();
      }

      capture_stop();

      tools::logger()->info("HikRobot's daemon thread stopped.");
    }};
  }

  HikRobot::~HikRobot()
  {
    daemon_quit_ = true;
    if (daemon_thread_.joinable()) daemon_thread_.join();
    tools::logger()->info("HikRobot destructed.");
  }

  // 只查锁存命令和时间戳寄存器的权限，不执行锁存。
  static bool has_latch(void * handle, const char * command, const char * timestamp)
  {
    MV_XML_AccessMode latch_mode{}, time_mode{};
    MV_XML_InterfaceType type{};
    return MV_XML_GetNodeAccessMode(handle, command, &latch_mode) == MV_OK &&
           (latch_mode == AM_WO || latch_mode == AM_RW) &&
           MV_XML_GetNodeInterfaceType(handle, command, &type) == MV_OK && type == IFT_ICommand &&
           MV_XML_GetNodeAccessMode(handle, timestamp, &time_mode) == MV_OK &&
           (time_mode == AM_RO || time_mode == AM_RW);
  }

  void HikRobot::capture_start()
  {
    capturing_ = false;
    capture_quit_ = false;

    unsigned int ret;

    MV_CC_DEVICE_INFO_LIST device_list{};

    ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);  //枚举设备数量
    if (ret != MV_OK)
    {
      tools::logger()->warn("hik EnumDevices failed");
      return;
    }
    if (device_list.nDeviceNum == 0)
    {
      tools::logger()->warn("设备数量为0");
      return;
    }
    MV_CC_DEVICE_INFO * selected = nullptr;
    for (unsigned int i = 0; i < device_list.nDeviceNum; ++i)
    {
      auto * device = device_list.pDeviceInfo[i];
      if (!device) continue;
      const auto & serial = device->SpecialInfo.stUsb3VInfo.chSerialNumber;
      const auto * sn = reinterpret_cast<const char *>(serial);
      if (!camera_sn_.empty() && camera_sn_ == std::string_view(sn, strnlen(sn, sizeof(serial))))
      {
        selected = device;
        break;
      }
    }
    if (!selected)
    {
      tools::logger()->warn("未找到海康相机 SN={}", camera_sn_);
      return;
    }

    ret = MV_CC_CreateHandle(&handle_, selected);
    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_CreateHandle failed: {:#x}", ret);
      return;
    }
    // MV_CC_SetGrabStrategy(handle_,MV_GrabStrategy_LatestImagesOnly);
    ret = MV_CC_OpenDevice(handle_);
    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_OpenDevice failed: {:#x}", ret);
      return;
    }

    set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
    set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
    set_enum_value("GainAuto", MV_GAIN_MODE_OFF);
    set_float_value("ExposureTime", exposure_us_);

    MVCC_FLOATVALUE gainRange;
    MV_CC_GetFloatValue(handle_, "AutoGainUpperLimit", &gainRange);  //获取增益值范围
    set_float_value("Gain", gain_ * gainRange.fMax);
    apply_frame_rate();

    ret = MV_CC_StartGrabbing(handle_);
    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_StartGrabbing failed: {:#x}", ret);
      return;
    }

    CameraTiming startup{};
    const auto & usb = selected->SpecialInfo.stUsb3VInfo;
    const auto text = [](const auto & field) {
      const auto * p = reinterpret_cast<const char *>(field);
      return std::string_view(p, strnlen(p, sizeof(field)));
    };
    MVCC_ENUMVALUE exposure_mode{}, trigger_mode{};
    MVCC_FLOATVALUE actual_fps{};
    startup.matches_event_profile = text(usb.chModelName) == "MV-CS016-10UC" &&
      text(usb.chDeviceVersion) == "V4.5.3 251219 1723896" &&
      MV_CC_GetEnumValue(handle_, "ExposureAuto", &exposure_mode) == MV_OK && exposure_mode.nCurValue == 0 &&
      MV_CC_GetEnumValue(handle_, "TriggerMode", &trigger_mode) == MV_OK && trigger_mode.nCurValue == 0 &&
      MV_CC_GetFloatValue(handle_, "ResultingFrameRate", &actual_fps) == MV_OK &&
      std::abs(actual_fps.fCurValue - 120) < 1;
    startup.session = ++session_;
    queue_.clear();
    MVCC_FLOATVALUE exposure{};
    if (MV_CC_GetFloatValue(handle_, "ExposureTime", &exposure) == MV_OK &&
        std::isfinite(exposure.fCurValue) && exposure.fCurValue > 0)
    {
      startup.exposure_us = exposure.fCurValue;
      if (exposure.fCurValue != static_cast<float>(exposure_us_))
        tools::logger()->warn("海康曝光不一致：设置 {} us，读回 {} us", exposure_us_, exposure.fCurValue);
    }
    const bool device_latch = has_latch(handle_, "DeviceTimestampLatch", "DeviceTimestamp");
    startup.latch_available = device_latch ||
                              has_latch(handle_, "TimestampLatch", "TimestampLatchValue");

    capturing_ = true;
    capture_thread_ = std::thread{[this, startup, device_latch] {
      CameraClock clock;
      tools::logger()->info("HikRobot's capture thread started.");


      MV_CC_PIXEL_CONVERT_PARAM cvt_param;

      while (!capture_quit_)
      {
        // 删除了原有的 is_paused_ 锁死机制 (pause_cv_.wait)

        if (is_paused_)
        {
          std::unique_lock<std::mutex> lock(pause_mutex_);
          // 线程在这里完全停滞，CPU占用绝对 0%，直到 resume() 中调用 notify_all 唤醒它
          this->queue_.clear();
          pause_cv_.wait(lock, [this]() { return !is_paused_.load(); });
        }

        // tools::logger()->info("q.size=={}", this->queue_.size());

        unsigned int ret;
        unsigned int nMsec = 100;

        // 1. 获取图像缓存
        MV_FRAME_OUT raw{};
        ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);

        if (ret != MV_OK)
        {
          tools::logger()->warn("MV_CC_GetImageBuffer failed: {:#x} 海康相机无法读取到图像", ret);
          break;  // 真实的获取失败，跳出循环，让 daemon_thread_ 触发重连
        }

        // 3. 正常处理逻辑（非休眠状态下执行）
        const auto timestamp = std::chrono::steady_clock::now();
        const auto & frame_info = raw.stFrameInfo;
        auto timing = startup;
        timing.received_at = timestamp;
        timing.frame_id = frame_info.nFrameNum;
        timing.device_ticks = (uint64_t(frame_info.nDevTimeStampHigh) << 32) | frame_info.nDevTimeStampLow;
        if (std::isfinite(frame_info.fExposureTime) && frame_info.fExposureTime > 0)
          timing.frame_exposure_raw = frame_info.fExposureTime;
        cv::Mat img(cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight), CV_8U, raw.pBufAddr);

        cvt_param.nWidth = raw.stFrameInfo.nWidth;
        cvt_param.nHeight = raw.stFrameInfo.nHeight;
        cvt_param.pSrcData = raw.pBufAddr;
        cvt_param.nSrcDataLen = raw.stFrameInfo.nFrameLen;
        cvt_param.enSrcPixelType = raw.stFrameInfo.enPixelType;
        cvt_param.pDstBuffer = img.data;
        cvt_param.nDstBufferSize = img.total() * img.elemSize();
        cvt_param.enDstPixelType = PixelType_Gvsp_BGR8_Packed;

        auto pixel_type = frame_info.enPixelType;
        cv::Mat dst_image;
        const static std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
          {PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2RGB},
          {PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2RGB},
          {PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2RGB},
          {PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2RGB}};

        cv::cvtColor(img, dst_image, type_map.at(pixel_type));
        img = dst_image;

        // 翻转和镜像
        if (flip_)
        {
          cv::flip(img, img, 0);  // 垂直翻转
        }
        if (mirror_)
        {
          cv::flip(img, img, 1);  // 水平镜像
        }

        if (clock_diagnostics_)
        {
          clock.update(timing, [&]() -> int64_t {
            if (MV_CC_SetCommandValue(handle_, device_latch ? "DeviceTimestampLatch" : "TimestampLatch") != MV_OK)
              return 0;
            MVCC_INTVALUE_EX value{};
            const char * node = device_latch ? "DeviceTimestamp" : "TimestampLatchValue";
            return MV_CC_GetIntValueEx(handle_, node, &value) == MV_OK ? value.nCurValue : 0;
          });
        }
        queue_.push({img, timestamp, timing});

        // 4. 正常处理完毕后，释放缓存块
        ret = MV_CC_FreeImageBuffer(handle_, &raw);
        if (ret != MV_OK)
        {
          tools::logger()->warn("MV_CC_FreeImageBuffer failed: {:#x}", ret);
          break;
        }
      }

      capturing_ = false;
      tools::logger()->info("HikRobot's capture thread stopped.");
    }};
  }

  void HikRobot::capture_stop()
  {
    capture_quit_ = true;
    if (capture_thread_.joinable()) capture_thread_.join();
    if (!handle_) return;

    unsigned int ret;

    ret = MV_CC_StopGrabbing(handle_);
    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_StopGrabbing failed: {:#x}", ret);
    }

    ret = MV_CC_CloseDevice(handle_);
    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_CloseDevice failed: {:#x}", ret);
    }

    ret = MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_DestroyHandle failed: {:#x}", ret);
      return;
    }
  }

  void HikRobot::set_float_value(const std::string & name, double value)
  {
    unsigned int ret;

    ret = MV_CC_SetFloatValue(handle_, name.c_str(), value);

    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_SetFloatValue(\"{}\", {}) failed: {:#x}", name, value, ret);
      return;
    }
  }

  void HikRobot::set_enum_value(const std::string & name, unsigned int value)
  {
    unsigned int ret;

    ret = MV_CC_SetEnumValue(handle_, name.c_str(), value);

    if (ret != MV_OK)
    {
      tools::logger()->warn("MV_CC_SetEnumValue(\"{}\", {}) failed: {:#x}", name, value, ret);
      return;
    }
  }

  // 每次打开/重连都在 StartGrabbing 前重新设置；只改当前会话(易失)参数，不写用户集。
  // 任何失败只告警不中断采集，避免 daemon 因此反复 reset_usb/重连。
  void HikRobot::apply_frame_rate()
  {
    if (!camera_fps_) return;
    const double target = *camera_fps_;

    const int enable_ret = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
    const int rate_ret = MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", static_cast<float>(target));

    bool enable_read = false;
    const int enable_get_ret = MV_CC_GetBoolValue(handle_, "AcquisitionFrameRateEnable", &enable_read);
    MVCC_FLOATVALUE rate{}, resulting{};
    const int rate_get_ret = MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &rate);
    const int resulting_get_ret = MV_CC_GetFloatValue(handle_, "ResultingFrameRate", &resulting);
    const bool rate_read = rate_get_ret == MV_OK && std::isfinite(rate.fCurValue);
    const bool resulting_read = resulting_get_ret == MV_OK && std::isfinite(resulting.fCurValue);
    constexpr double kTol = 0.05;
    const bool ok = enable_ret == MV_OK && rate_ret == MV_OK &&
                    enable_get_ret == MV_OK && enable_read &&
                    rate_read && std::abs(rate.fCurValue - target) <= kTol &&
                    resulting_read && resulting.fCurValue >= target - kTol;

    if (ok)
    {
      tools::logger()->info("海康帧率已设置：要求 {} fps，AcquisitionFrameRate 读回 {} fps，ResultingFrameRate {} fps",
                            target, rate.fCurValue, resulting.fCurValue);
      return;
    }
    tools::logger()->warn(
      "海康帧率未达到要求：要求 {} fps，设置开关返回 {:#x}，设置帧率返回 {:#x}，"
      "开关读回 {} (返回 {:#x})，AcquisitionFrameRate 读回 {} (返回 {:#x})，"
      "ResultingFrameRate 读回 {} (返回 {:#x})；请检查设备支持、曝光/读出时间与 USB 带宽",
      target, enable_ret, rate_ret, enable_read, enable_get_ret,
      rate_read ? std::to_string(rate.fCurValue) : "失败", rate_get_ret,
      resulting_read ? std::to_string(resulting.fCurValue) : "失败", resulting_get_ret);
  }

  void HikRobot::set_vid_pid(const std::string & vid_pid)
  {
    auto index = vid_pid.find(':');
    if (index == std::string::npos)
    {
      tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
      return;
    }

    auto vid_str = vid_pid.substr(0, index);
    auto pid_str = vid_pid.substr(index + 1);

    try
    {
      vid_ = std::stoi(vid_str, 0, 16);
      pid_ = std::stoi(pid_str, 0, 16);
    }
    catch (const std::exception &)
    {
      tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
    }
  }

  void HikRobot::reset_usb() const
  {
    if (vid_ == -1 || pid_ == -1) return;

    auto handle = libusb_open_device_with_vid_pid(NULL, vid_, pid_);
    if (!handle)
    {
      tools::logger()->warn("Unable to open usb!");
      return;
    }

    // 同型号相机的 VID/PID 相同，重置前必须核对这个 USB 句柄的序列号。
    libusb_device_descriptor desc{};
    unsigned char serial[256]{};
    if (libusb_get_device_descriptor(libusb_get_device(handle), &desc) != 0 || !desc.iSerialNumber)
    {
      libusb_close(handle);
      return;
    }
    const int length = libusb_get_string_descriptor_ascii(handle, desc.iSerialNumber, serial, sizeof(serial));
    if (length <= 0 || camera_sn_.find('?') != std::string::npos ||
        camera_sn_ != std::string_view(reinterpret_cast<const char *>(serial), length))
    {
      libusb_close(handle);
      return;
    }
    if (libusb_reset_device(handle))
      tools::logger()->warn("Unable to reset usb!");
    else
      tools::logger()->info("Reset usb successfully :)");

    libusb_close(handle);
  }

  void HikRobot::pause()
  {
    this->is_paused_ = true;
    this->queue_.clear();
    // 不再向硬件发送 MV_CC_StopGrabbing
  }

  void HikRobot::resume()
  {
    this->is_paused_ = false;
    // 不再发送硬件指令或通知条件变量
    // MV_CC_ClearImageBuffer(handle_);
    // MV_CC_FreeImageBuffer(handle_, );
    if (!is_paused_) pause_cv_.notify_all();  // 唤醒正在沉睡的线程
  }

}  // namespace io
