#pragma once

#include <optional>
#include <vector>

#include "dynamuhsim_perception/types.hpp"

namespace dynamuhsim_perception
{

struct ScanProcessorConfig
{
  double min_range_m{0.15};
  double max_range_m{8.0};
  bool filter_self_hits{true};
  double robot_half_length_m{0.145};
  double robot_half_width_m{0.125};
  bool enable_deskew{true};
  bool reverse_beam_time{false};
};

struct LaserScanInput
{
  double angle_min{0.0};
  double angle_increment{0.0};
  double time_increment{0.0};
  double scan_time{0.0};
  double sensor_range_min{0.0};
  double sensor_range_max{100.0};
  std::vector<float> ranges;
};

/**
 * @brief Filters LaserScan beams, compensates intra-scan ego-motion, and transforms to odom.
 */
class ScanProcessor
{
public:
  explicit ScanProcessor(const ScanProcessorConfig & config = ScanProcessorConfig{});

  void set_config(const ScanProcessorConfig & config);
  const ScanProcessorConfig & config() const { return config_; }

  /**
   * @brief Process scan using start/end odom->base poses (interpolated) and base->laser transform.
   */
  std::vector<Point2D> process(
    const LaserScanInput & scan,
    const Pose2D & odom_base_start,
    const Pose2D & odom_base_end,
    const Pose2D & base_to_laser,
    const std::optional<Pose2D> & odom_base_mid = std::nullopt) const;

  /**
   * @brief Process scan using start odom->base pose, body twist, and base->laser transform.
   */
  std::vector<Point2D> process_with_twist(
    const LaserScanInput & scan,
    const Pose2D & odom_base_start,
    const Twist2D & base_twist,
    const Pose2D & base_to_laser) const;

  std::optional<double> scan_duration(const LaserScanInput & scan) const;

  static Pose2D compose_pose(const Pose2D & a, const Pose2D & b);
  static Pose2D interpolate_pose(const Pose2D & start, const Pose2D & end, double alpha);
  static Pose2D integrate_body_twist(const Pose2D & start, const Twist2D & twist, double dt);
  static double normalize_angle(double angle);

private:
  bool is_self_hit(double bx, double by) const;

  ScanProcessorConfig config_;
};

}  // namespace dynamuhsim_perception
