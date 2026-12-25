#include <cassert>

#include "vision/detection/models/YoloV5.hpp"
#include "vision/detection/models/YoloV8.hpp"
#include "vision/detection/models/YoloV8Variant.hpp"

// 只看交给推理后端的图像，不加载检测引擎或打开相机。
class InputCheck : public auto_aim::YOLOV8
{
public:
  explicit InputCheck(const YAML::Node & yaml) : YOLOV8(yaml, false, Mode::external) {}
  cv::Rect content;

  cv::Mat infer(const cv::Mat & input) override
  {
    assert(input.size() == cv::Size(416, 416));
    cv::Mat channel;
    cv::extractChannel(input, channel, 0);
    content = cv::boundingRect(channel);
    return cv::Mat::zeros(14, 1, CV_32F);
  }
};

int main()
{
  auto config = YAML::LoadFile("../configs/Detection2027.yaml");
  config.remove("yolov8_model_path");
  config.remove("device");
  InputCheck model(config);
  try {
    auto_aim::YOLOV5 legacy(config, false);
    assert(false);
  } catch (const std::runtime_error & e) {
    assert(std::string(e.what()).find("不支持 rmuc_2027") != std::string::npos);
  }
  auto_aim::Detector traditional(YAML::LoadFile("../configs/DetectionTest.yaml"), false);
  assert(traditional.detect(cv::Mat::zeros(64, 64, CV_8UC3), 0).empty());
  try {
    auto_aim::YOLO7 legacy(config, false);
    assert(false);
  } catch (const std::runtime_error & e) {
    assert(std::string(e.what()).find("不支持 rmuc_2027") != std::string::npos);
  }
  model.detect(cv::Mat(1080, 1440, CV_8UC3, cv::Scalar::all(255)), 0);
  assert(model.content == cv::Rect(0, 0, 416, 312));
  model.detect(cv::Mat(1440, 1080, CV_8UC3, cv::Scalar::all(255)), 1);
  assert(model.content == cv::Rect(0, 0, 312, 416));
}
