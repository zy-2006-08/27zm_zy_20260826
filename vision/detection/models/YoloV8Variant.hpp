#ifndef AUTO_AIM__YOLO7_HPP
#define AUTO_AIM__YOLO7_HPP

#include "YoloV8.hpp"

namespace auto_aim
{
  // yolo7/yolov7 是旧版 v8 极角排序对照，不是另一套网络。保留原来的截断缩放和 0.7 门槛。
  class YOLO7 : public YOLOV8
  {
    public:
    YOLO7(const YAML::Node & yaml, bool debug) : YOLOV8(yaml, debug, Mode::polar) {}

    private:
    void sort_keypoints(std::vector<cv::Point2f> & keypoints) override;
  };
}  // namespace auto_aim

#endif
