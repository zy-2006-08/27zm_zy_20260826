#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "hardware/CameraTiming.hpp"
#include "vision/detection/ArmorData.hpp"

namespace quality
{
  inline auto_aim::ArmorName name = auto_aim::not_armor;
  inline auto_aim::Color color = auto_aim::extinguish;

  inline bool expected(const auto_aim::Armor & armor)
  {
    return armor.name == name && armor.color == color;
  }

  struct Sample
  {
    bool selected = false;
    bool valid = false;
    double x, y, z, rms;
  };
  inline thread_local Sample sample{};

  inline void measure(const auto_aim::Armor & armor, const std::vector<cv::Point3f> & object_points,
                      const cv::Vec3d & rvec, const cv::Vec3d & tvec,
                      const cv::Mat & camera, const cv::Mat & distortion)
  {
    const auto & xyz = armor.xyz_in_gimbal;
    if (object_points.size() != 4 || armor.points.size() != 4 || tvec[2] <= 0) return;
    for (int i = 0; i < 3; ++i)
      if (!std::isfinite(xyz[i]) || !std::isfinite(rvec[i]) || !std::isfinite(tvec[i])) return;

    std::vector<cv::Point2f> pixels;
    cv::projectPoints(object_points, rvec, tvec, camera, distortion, pixels);
    double sum = 0;
    for (int i = 0; i < 4; ++i)
    {
      const auto delta = pixels[i] - armor.points[i];
      sum += delta.dot(delta);
    }
    if (std::isfinite(sum)) sample = {true, true, xyz[0], xyz[1], xyz[2], std::sqrt(sum / 4)};
  }

  class Recorder
  {
    using Clock = std::chrono::steady_clock;
    std::ofstream csv;

    static auto us(Clock::duration d) { return std::chrono::duration_cast<std::chrono::microseconds>(d).count(); }

    void prefix(Clock::time_point t, const io::CameraTiming & timing)
    {
      csv << us(t.time_since_epoch()) << ',' << timing.session << ',' << timing.frame_id;
    }

  public:
    Recorder()
    {
      const auto n = std::getenv("RM_NAME"), c = std::getenv("RM_COLOR");
      for (int i = 0; n && i < auto_aim::not_armor; ++i)
        if (auto_aim::ARMOR_NAMES[i] == n) name = static_cast<auto_aim::ArmorName>(i);
      for (auto candidate : {auto_aim::red, auto_aim::blue})
        if (c && auto_aim::COLORS[candidate] == c) color = candidate;
      if (name == auto_aim::not_armor || color == auto_aim::extinguish)
        throw std::invalid_argument("invalid RM_NAME or RM_COLOR");
      csv.exceptions(std::ios::failbit | std::ios::badbit);
      csv.open("quality.csv");
      csv << std::setprecision(12) << "t_us,session,frame,aligned,latency_us,det_us,raw,match,locked,x,y,z,rms_px\n";
    }

    void rejected(Clock::time_point t, const io::CameraTiming & timing)
    {
      prefix(t, timing);
      csv << ",0,0,0,0,0,0,,,,\n";
    }

    void accepted(Clock::time_point t, const io::CameraTiming & timing, Clock::duration latency,
                  Clock::duration detection, size_t raw, size_t matches, bool locked)
    {
      prefix(t, timing);
      csv << ",1," << us(latency) << ',' << us(detection) << ',' << raw << ',' << matches << ',' << locked << ',';
      if (sample.valid) csv << sample.x << ',' << sample.y << ',' << sample.z << ',' << sample.rms;
      else csv << ",,,";
      csv << '\n';
    }
  };
}
