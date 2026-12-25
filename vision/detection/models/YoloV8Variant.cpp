#include "YoloV8Variant.hpp"

#include <algorithm>
#include <cmath>

namespace auto_aim
{
  // 按 y 分组在倾斜时会把同侧两点分为一组。此变体先围绕重心排序。
  void YOLO7::sort_keypoints(std::vector<cv::Point2f> & keypoints)
  {
    cv::Point2f center(0.f, 0.f);
    for (const auto & p : keypoints) center += p;
    center /= 4.0f;

    std::sort(keypoints.begin(), keypoints.end(), [&center](const cv::Point2f & a, const cv::Point2f & b) {
      return std::atan2(a.y - center.y, a.x - center.x) < std::atan2(b.y - center.y, b.x - center.x);
    });

    const auto first = std::min_element(keypoints.begin(), keypoints.end(), [](const auto & a, const auto & b) {
      return a.x + a.y < b.x + b.y;
    });
    std::rotate(keypoints.begin(), first, keypoints.end());
  }
}  // namespace auto_aim
