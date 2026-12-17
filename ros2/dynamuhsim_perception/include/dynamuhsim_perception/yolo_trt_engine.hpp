#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "dynamuhsim_perception/human_localizer.hpp"

namespace dynamuhsim_perception
{

class YoloTrtEngine
{
public:
  struct Config
  {
    std::string engine_path;
    int target_class_id{0};
    float conf_threshold{0.45F};
    float nms_iou_threshold{0.45F};
  };

  explicit YoloTrtEngine(const Config & config);
  ~YoloTrtEngine();

  YoloTrtEngine(const YoloTrtEngine &) = delete;
  YoloTrtEngine & operator=(const YoloTrtEngine &) = delete;

  int input_width() const { return input_width_; }
  int input_height() const { return input_height_; }

  std::vector<RawBboxDetection> infer(const cv::Mat & rgb_image);

private:
  struct Impl;
  Config config_;
  int input_width_{640};
  int input_height_{640};
  std::unique_ptr<Impl> impl_;
};

}  // namespace dynamuhsim_perception
