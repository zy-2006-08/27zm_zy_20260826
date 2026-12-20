#ifndef AUTO_AIM__CLASSIFIER_HPP
#define AUTO_AIM__CLASSIFIER_HPP

#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>

#include "vision/detection/ArmorData.hpp"

namespace auto_aim
{
  class Classifier
  {
    public:
    explicit Classifier(const std::string & config_path);

    void classify(Armor & armor);

    void ovclassify(Armor & armor);

    bool rmuc_2027() const { return rmuc_2027_; }

    private:
    bool rmuc_2027_ = false;
    cv::dnn::Net net_;
    ov::Core core_;
    ov::CompiledModel compiled_model_;
  };

}  // namespace auto_aim

#endif  // AUTO_AIM__CLASSIFIER_HPP
