#ifndef AUTO_AIM__YOLO11_HPP
#define AUTO_AIM__YOLO11_HPP

#include <list>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>
#include <vector>

#include "vision/detection/ArmorData.hpp"
#include <yaml-cpp/yaml.h>
#include "vision/detection/YoloSelector.hpp"

namespace auto_aim
{
  class YOLO11 : public YOLOBase
  {
    public:
    YOLO11(const std::string & config_path, bool debug);
    YOLO11(const YAML::Node & yaml, bool debug);

    std::list<Armor> detect(const cv::Mat & bgr_img, int frame_count) override;

    std::list<Armor> postprocess(double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) override;

    private:
    bool debug_, use_roi_;

    const int class_num_ = 38;
    const float nms_threshold_ = 0.3;
    const float score_threshold_ = 0.7;
    double min_confidence_;

    ov::CompiledModel compiled_model_;

    cv::Rect roi_;
    cv::Point2f offset_;

    bool check_name(const Armor & armor) const;
    bool check_type(const Armor & armor) const;

    cv::Point2f get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const;

    void draw_detections(const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const;
    void sort_keypoints(std::vector<cv::Point2f> & keypoints);
  };

}  // namespace auto_aim

#endif  //AUTO_AIM__YOLO11_HPP