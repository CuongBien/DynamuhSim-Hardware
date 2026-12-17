#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace dynamuhsim_perception
{

struct LetterboxInfo
{
  float scale{1.0F};
  int pad_x{0};
  int pad_y{0};
  int input_width{640};
  int input_height{640};
};

struct RawBboxDetection
{
  float xmin{0.0F};
  float ymin{0.0F};
  float xmax{0.0F};
  float ymax{0.0F};
  float confidence{0.0F};
  std::uint32_t class_id{0};
};

struct CameraIntrinsics
{
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};

  bool valid() const
  {
    return fx > 0.0 && fy > 0.0;
  }
};

struct DepthLocalizationConfig
{
  double roi_width_ratio{0.45};
  double roi_y_start_ratio{0.18};
  double roi_y_end_ratio{0.68};
  int sample_stride_px{2};
  double depth_scale_16u_to_m{0.001};
  double min_depth_m{0.25};
  double max_depth_m{8.0};
  double foreground_quantile{0.20};
  double foreground_band_m{0.45};
  double mad_sigma_scale{2.5};
  double min_band_half_width_m{0.15};
  std::size_t min_valid_samples{12};
};

struct DepthEstimate
{
  double depth_m{0.0};
  std::size_t valid_samples{0};
};

struct Point3D
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct LocalizedHuman
{
  RawBboxDetection bbox;
  Point3D position_camera;
  double depth_m{0.0};
  std::size_t valid_depth_samples{0};
  bool has_depth{false};
};

/// Compute aspect-preserving letterbox resize and padding parameters.
LetterboxInfo compute_letterbox(
  int src_width,
  int src_height,
  int target_width,
  int target_height);

/// Convert an RGB8 image to normalized [0, 1] NCHW letterboxed float tensor data.
void letterbox_and_normalize_rgb(
  const cv::Mat & rgb_image,
  int target_width,
  int target_height,
  std::vector<float> & nchw_buffer,
  LetterboxInfo & info);

/// Decode YOLO detection tensor ([1, 4+C, N], [1, N, 4+C], or [1, K, 6]) and run NMS.
std::vector<RawBboxDetection> decode_yolo_detections(
  const float * output_data,
  const std::vector<std::int64_t> & shape,
  int target_class_id,
  float conf_threshold,
  float nms_iou_threshold,
  const LetterboxInfo & letterbox,
  int image_width,
  int image_height);

/// Estimate robust foreground human depth from aligned 16UC1/32FC1 depth inside torso ROI.
std::optional<DepthEstimate> estimate_robust_foreground_depth(
  const cv::Mat & aligned_depth,
  const RawBboxDetection & bbox,
  const DepthLocalizationConfig & config);

/// Deproject pixel (u, v) at depth_m (meters) to 3D point in camera optical coordinates.
Point3D deproject_pixel_to_camera(
  double u,
  double v,
  double depth_m,
  const CameraIntrinsics & intrinsics);

/// Localize all detected 2D humans into 3D camera optical coordinates.
std::vector<LocalizedHuman> localize_humans_rgbd(
  const cv::Mat & aligned_depth,
  const std::vector<RawBboxDetection> & detections,
  const CameraIntrinsics & intrinsics,
  const DepthLocalizationConfig & config);

}  // namespace dynamuhsim_perception
