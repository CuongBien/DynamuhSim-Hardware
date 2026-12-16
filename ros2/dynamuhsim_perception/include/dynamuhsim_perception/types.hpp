#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace dynamuhsim_perception
{

enum class TrackingState : std::uint8_t
{
  TENTATIVE = 0,
  CONFIRMED = 1,
  COASTED = 2,
};

enum class MotionState : std::uint8_t
{
  UNKNOWN = 0,
  STATIC = 1,
  DYNAMIC = 2,
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Twist2D
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct Point2D
{
  double x{0.0};
  double y{0.0};
  double range{0.0};
  std::size_t beam_index{0};
  double origin_x{std::numeric_limits<double>::quiet_NaN()};
  double origin_y{std::numeric_limits<double>::quiet_NaN()};
};

struct ClusterDetection
{
  double x{0.0};
  double y{0.0};
  double radius{0.15};
  double diameter{0.0};
  std::size_t point_count{0};
  double cov_xx{0.01};
  double cov_xy{0.0};
  double cov_yy{0.01};
  bool is_occluded{false};
  bool in_free_space{false};
  bool on_static_background{false};
  std::vector<std::pair<double, double>> points;
};

struct TrackedObjectState
{
  std::uint32_t id{0};
  TrackingState tracking_state{TrackingState::TENTATIVE};
  MotionState motion_state{MotionState::UNKNOWN};
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.15};
  double confidence{0.0};
  std::array<double, 16> covariance{};
  std::uint32_t age{0};
  std::uint32_t hits{0};
  std::uint32_t missed{0};
};

}  // namespace dynamuhsim_perception
