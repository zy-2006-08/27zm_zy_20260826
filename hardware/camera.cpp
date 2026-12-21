#include "camera.hpp"

#include <cmath>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <vector>

#include "MvCameraControl.h"  // 品牌探测要直接枚举海康设备

#include "daheng/daheng.hpp"
#include "hikrobot/hikrobot.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
  namespace
  {
    std::string g_detected_sn;
  }  // namespace

  // 注意 initSDK 的容错语义:
  //
  // 原实现直接调 DahengCamera::initSDK(), 而后者在 GXInitLib() 失败时只打一条
  // error 日志就返回。问题在于, 只要链接了 gxiapi, 没装大恒 SDK 的机器上
  // 连"只用海康相机"这条路都会先卡在这条错误日志上, 让人误以为是海康的问题。
  //
  // 这里保持"调用它、但不因它失败而中断"的语义, 并把日志降级为 debug 级别的
  // 说明性提示: 大恒 SDK 的存在与否, 只应影响大恒相机能不能用。
  void Camera::initSDK() { DahengCamera::initSDK(); }

  std::string Camera::detected_sn() { return g_detected_sn; }

  std::string Camera::detect_brand(const std::string & brand, const std::string & sn)
  {
    g_detected_sn.clear();

    // ---- 先探海康 ----
    // 只枚举 USB, 与 hardware/hikrobot/hikrobot.cpp 的 capture_start 保持一致口径。
    // 枚举失败时 0x80000006 = 传输层插件缺失(未装 /opt/MVS), 不是"没有相机",
    // 这两种情况要分开报, 否则会把环境问题误判成硬件问题。
    if (brand == "auto" || brand == "hikrobot")
    {
      MV_CC_DEVICE_INFO_LIST list{};
      const int ret = MV_CC_EnumDevices(MV_USB_DEVICE, &list);
      if (ret != MV_OK)
        tools::logger()->debug("[Camera] 海康枚举返回 {:#x}{}", ret,
                               ret == 0x80000006 ? " (传输层插件缺失, 未安装 /opt/MVS)" : "");
      for (unsigned i = 0; ret == MV_OK && i < list.nDeviceNum; ++i)
      {
        if (!list.pDeviceInfo[i]) continue;
        const auto & usb = list.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo;
        const auto * serial = reinterpret_cast<const char *>(usb.chSerialNumber);
        std::string current(serial, strnlen(serial, sizeof(usb.chSerialNumber)));
        if (current.empty() || (!sn.empty() && sn != current)) continue;
        g_detected_sn = current;
        tools::logger()->info("[Camera] 探测到海康相机 型号={} SN={}",
                              reinterpret_cast<const char *>(usb.chModelName), current);
        return "hikrobot";
      }
    }

    if (brand != "auto" && brand != "daheng") return "";
    DahengCamera::initSDK();
    uint32_t dh_num = 0;
    if (GXUpdateDeviceList(&dh_num, 1000) == GX_STATUS_SUCCESS && dh_num > 0)
    {
      std::vector<GX_DEVICE_BASE_INFO> infos(dh_num);
      size_t size = dh_num * sizeof(GX_DEVICE_BASE_INFO);
      if (GXGetAllDeviceBaseInfo(infos.data(), &size) == GX_STATUS_SUCCESS)
      {
        for (const auto & info : infos)
        {
          std::string current(info.szSN, strnlen(info.szSN, sizeof(info.szSN)));
          if (current.empty() || (!sn.empty() && sn != current)) continue;
          g_detected_sn = current;
          tools::logger()->info("[Camera] 探测到大恒相机 型号={} SN={}", info.szModelName, current);
          return "daheng";
        }
      }
    }
    return "";
  }
  Camera::Camera(const std::string & config_path)
  {
    auto yaml = tools::load(config_path);
    auto camera_name = tools::read<std::string>(yaml, "camera_name");

    std::string sn = yaml["camera_sn"] ? yaml["camera_sn"].as<std::string>() : "";
    if (camera_name == "auto" || sn.empty())
    {
      const auto brand = detect_brand(camera_name, sn);
      if (brand.empty()) throw std::runtime_error("未找到匹配的相机: " + camera_name + " SN=" + sn);
      camera_name = brand;
      sn = detected_sn();
    }
    auto exposure_us = tools::read<double>(yaml, "exposure_us");

    bool flip = tools::read<bool>(yaml, "flip");
    bool mirror = tools::read<bool>(yaml, "mirror");

    img_gamma = tools::read<double>(yaml, "img_gamma");

    int lut_size = 1 << 8;
    this->img_gamma_lut = cv::Mat(lut_size, 1, CV_8U);
    for (int i = 0; i < lut_size; i++)
    {
      img_gamma_lut.data[i] = cv::saturate_cast<uchar>(pow(i / 255.0, img_gamma) * 255.0);
    }

    if (camera_name == "hikrobot")
    {
      auto gain = tools::read<double>(yaml, "gain");
      auto vid_pid = "2bdf:0001";

      // 可选 camera_fps: 仅海康读取；未写保留设备当前帧率，写了必须是 float 范围内大于 0 的有限数字。
      std::optional<double> camera_fps;
      const auto fps_node = yaml["camera_fps"];
      if (fps_node)
      {
        const float fps = fps_node.as<float>(0.f);
        if (!std::isfinite(fps) || fps <= 0.f)
          throw std::runtime_error(
            "camera_fps 非法" + (fps_node.IsScalar() ? " \"" + fps_node.Scalar() + "\"" : std::string()) +
            " (" + config_path + "): 需要大于 0 的有限数字（float 范围内）");
        camera_fps = fps;
      }

      camera_ = std::make_unique<HikRobot>(sn, exposure_us, gain, vid_pid, flip, mirror, camera_fps);
    }

    else if (camera_name == "daheng")
    {
      auto gain = tools::read<double>(yaml, "gain");
      auto gamma = tools::read<double>(yaml, "gamma");
      camera_ = std::make_unique<DahengCamera>(sn, exposure_us, gain, gamma, flip, mirror);
    }

    else
    {
      throw std::runtime_error("Unknow camera_name: " + camera_name + "!");
    }
  }

  void Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, CameraTiming * timing)
  {
    camera_->read(img, timestamp, timing);

    if (std::abs(img_gamma - 1.0) > 1e-6)
    {
      cv::LUT(img, img_gamma_lut, img);
    }
  }
  bool Camera::try_read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, CameraTiming * timing)
  {
    if (!camera_->try_read(img, timestamp, timing)) return false;
    if (std::abs(img_gamma - 1.0) > 1e-6) cv::LUT(img, img_gamma_lut, img);
    return true;
  }
}  // namespace io
