#include "dynamuhsim_perception/scan_processor.hpp"

#include <algorithm>
#include <cmath>

namespace dynamuhsim_perception
{

ScanProcessor::ScanProcessor(const ScanProcessorConfig & config)
: config_(config)
{
}

void ScanProcessor::set_config(const ScanProcessorConfig & config)
{
  config_ = config;
}

double ScanProcessor::normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

Pose2D ScanProcessor::compose_pose(const Pose2D & a, const Pose2D & b)
{
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return Pose2D{
    a.x + c * b.x - s * b.y,
    a.y + s * b.x + c * b.y,
    normalize_angle(a.yaw + b.yaw)
  };
}

Pose2D ScanProcessor::interpolate_pose(const Pose2D & start, const Pose2D & end, double alpha)
{
  const double clamped = std::clamp(alpha, 0.0, 1.0);
  const double dyaw = normalize_angle(end.yaw - start.yaw);
  return Pose2D{
    start.x + clamped * (end.x - start.x),
    start.y + clamped * (end.y - start.y),
    normalize_angle(start.yaw + clamped * dyaw)
  };
}

Pose2D ScanProcessor::integrate_body_twist(const Pose2D & start, const Twist2D & twist, double dt)
{
  if (std::abs(dt) <= 1e-9) {
    return start;
  }

  double dx_body = 0.0;
  double dy_body = 0.0;
  const double dyaw = twist.wz * dt;

  // Exact SE(2) exponential map under constant body-frame twist.
  if (std::abs(twist.wz) < 1e-6) {
    dx_body = twist.vx * dt;
    dy_body = twist.vy * dt;
  } else {
    const double s = std::sin(dyaw);
    const double c_minus_1 = std::cos(dyaw) - 1.0;
    dx_body = (twist.vx * s + twist.vy * c_minus_1) / twist.wz;
    dy_body = (-twist.vx * c_minus_1 + twist.vy * s) / twist.wz;
  }

  return compose_pose(start, Pose2D{dx_body, dy_body, dyaw});
}

bool ScanProcessor::is_self_hit(double bx, double by) const
{
  if (!config_.filter_self_hits) {
    return false;
  }
  return std::abs(bx) <= config_.robot_half_length_m &&
         std::abs(by) <= config_.robot_half_width_m;
}

std::optional<double> ScanProcessor::scan_duration(const LaserScanInput & scan) const
{
  if (!config_.enable_deskew || scan.ranges.size() < 2U) {
    return 0.0;
  }
  // scan_time is the period between sweeps, not a per-beam timestamp.
  const double duration = scan.time_increment * static_cast<double>(scan.ranges.size() - 1U);
  if (!std::isfinite(duration) || duration <= 0.0 || duration > 0.30) {
    return std::nullopt;
  }
  return duration;
}

std::vector<Point2D> ScanProcessor::process(
  const LaserScanInput & scan,
  const Pose2D & odom_base_start,
  const Pose2D & odom_base_end,
  const Pose2D & base_to_laser,
  const std::optional<Pose2D> & odom_base_mid) const
{
  std::vector<Point2D> out;
  const std::size_t n = scan.ranges.size();
  if (n == 0U) {
    return out;
  }
  out.reserve(n);

  const double r_min = std::max(config_.min_range_m, scan.sensor_range_min);
  const double r_max = std::min(config_.max_range_m, scan.sensor_range_max);
  const double c_bl = std::cos(base_to_laser.yaw);
  const double s_bl = std::sin(base_to_laser.yaw);
  const double denom = n > 1U ? static_cast<double>(n - 1U) : 1.0;

  for (std::size_t i = 0; i < n; ++i) {
    const double r = static_cast<double>(scan.ranges[i]);
    if (!std::isfinite(r) || r < r_min || r > r_max) {
      continue;
    }

    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double lx = r * std::cos(angle);
    const double ly = r * std::sin(angle);

    const double bx = base_to_laser.x + c_bl * lx - s_bl * ly;
    const double by = base_to_laser.y + s_bl * lx + c_bl * ly;
    if (is_self_hit(bx, by)) {
      continue;
    }

    double alpha = config_.enable_deskew ? static_cast<double>(i) / denom : 0.0;
    if (config_.enable_deskew && config_.reverse_beam_time && n > 1U) {
      alpha = 1.0 - alpha;
    }
    Pose2D odom_base_i = interpolate_pose(odom_base_start, odom_base_end, alpha);
    if (odom_base_mid) {
      odom_base_i = alpha < 0.5 ?
        interpolate_pose(odom_base_start, *odom_base_mid, 2.0 * alpha) :
        interpolate_pose(*odom_base_mid, odom_base_end, 2.0 * alpha - 1.0);
    }
    const double c_ob = std::cos(odom_base_i.yaw);
    const double s_ob = std::sin(odom_base_i.yaw);

    out.push_back(Point2D{
      odom_base_i.x + c_ob * bx - s_ob * by,
      odom_base_i.y + s_ob * bx + c_ob * by,
      r,
      i,
      odom_base_i.x + c_ob * base_to_laser.x - s_ob * base_to_laser.y,
      odom_base_i.y + s_ob * base_to_laser.x + c_ob * base_to_laser.y
    });
  }

  return out;
}

std::vector<Point2D> ScanProcessor::process_with_twist(
  const LaserScanInput & scan,
  const Pose2D & odom_base_start,
  const Twist2D & base_twist,
  const Pose2D & base_to_laser) const
{
  const auto duration = scan_duration(scan);
  if (!duration) {
    return {};
  }
  const Pose2D mid = integrate_body_twist(odom_base_start, base_twist, *duration / 2.0);
  const Pose2D end = integrate_body_twist(odom_base_start, base_twist, *duration);
  return process(scan, odom_base_start, end, base_to_laser, mid);
}

}  // namespace dynamuhsim_perception
