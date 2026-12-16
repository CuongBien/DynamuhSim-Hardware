#pragma once

#include <cstddef>
#include <vector>

#include "dynamuhsim_perception/types.hpp"

namespace dynamuhsim_perception
{

struct ObjectDetectorConfig
{
  double base_cluster_dist_m{0.10};
  double adaptive_range_coeff{2.0};
  double cluster_merge_dist_m{0.16};
  double person_merge_dist_m{0.40};
  double person_merge_max_part_diam_m{0.26};

  std::size_t min_cluster_points{5};
  std::size_t max_cluster_points{250};
  double min_object_diameter_m{0.08};
  double max_object_diameter_m{0.80};

  bool filter_flat_walls{true};
  double wall_min_length_m{0.44};
  double wall_max_thickness_m{0.06};
  double wall_max_rms_m{0.015};

  bool detect_occlusion{true};
  double occlusion_jump_m{0.28};
  std::size_t occlusion_beam_gap{14};

  double min_object_radius_m{0.12};
  double max_object_radius_m{0.55};
  double radius_padding_m{0.04};
  double meas_pos_std_base_m{0.08};
  double meas_pos_std_range_coeff{0.015};
};

/**
 * @brief Adaptive Euclidean clustering with PCA wall/door rejection, two-leg merge,
 *        and occlusion-edge flagging on deskewed 2D LiDAR points in the odom frame.
 */
class ObjectDetector
{
public:
  explicit ObjectDetector(const ObjectDetectorConfig & config = ObjectDetectorConfig{});

  void set_config(const ObjectDetectorConfig & config);
  const ObjectDetectorConfig & config() const { return config_; }

  std::vector<ClusterDetection> detect(
    const std::vector<Point2D> & points_odom,
    double angle_increment, std::size_t beam_count = 0U) const;

private:
  double adaptive_threshold(double r1, double r2, double angle_increment) const;

  ObjectDetectorConfig config_;
};

}  // namespace dynamuhsim_perception
