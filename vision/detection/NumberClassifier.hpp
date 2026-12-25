#ifndef AUTO_AIM__CLASSIFIER_HPP
#define AUTO_AIM__CLASSIFIER_HPP

#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "vision/detection/ArmorData.hpp"

namespace auto_aim
{
  class Classifier
  {
    public:
    explicit Classifier(const YAML::Node & yaml);

    void classify(Armor & armor);

    bool rmuc_2027() const { return rmuc_2027_; }

    private:
    bool rmuc_2027_ = false;
    cv::dnn::Net net_;
  };

}  // namespace auto_aim

#endif  // AUTO_AIM__CLASSIFIER_HPP
