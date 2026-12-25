#ifndef AUTO_AIM__YOLOV8_HPP
#define AUTO_AIM__YOLOV8_HPP

#include <list>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>
#include <vector>

#include "vision/detection/ArmorData.hpp"
#include "vision/detection/NumberClassifier.hpp"
#include "vision/detection/YoloSelector.hpp"

namespace auto_aim
{

  class YOLOV8 : public YOLOBase
  {
    public:
    YOLOV8(const std::string & config_path, bool debug);
    YOLOV8(const YAML::Node & yaml, bool debug);

    std::list<Armor> detect(const cv::Mat & bgr_img, int frame_count) override;

    std::list<Armor> postprocess(double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) override;

    protected:
    // 推理后端钩子：输入 416x416 BGR u8 letterbox 图，输出 [14 x 3549] 的 CV_32F 矩阵
    // (行 = xywh + 2 类分数 + 8 个关键点坐标)。
    // 默认实现走 OpenVINO；Jetson 上 YOLOV8TRT 覆盖它改走 TensorRT。
    enum class Mode { standard, external, polar };
    YOLOV8(const YAML::Node & yaml, bool debug, Mode mode);
    virtual cv::Mat infer(const cv::Mat & input_416_bgr);

    private:
    Classifier classifier_;

    const bool polar_;
    bool debug_, use_roi_;

    const int class_num_ = 2;
    const float nms_threshold_ = 0.3;
    double min_confidence_;

    ov::CompiledModel compiled_model_;

    cv::Rect roi_;
    cv::Point2f offset_;

    bool check_name(const Armor & armor) const;

    cv::Mat get_pattern(const cv::Mat & bgr_img, const Armor & armor) const;
    cv::Point2f get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const;

    void draw_detections(const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const;
    virtual void sort_keypoints(std::vector<cv::Point2f> & keypoints);
  };

}  // namespace auto_aim

#endif  // TOOLS__YOLOV8_HPP
