#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "dynamuhsim_perception/scan_processor.hpp"

namespace
{

using dynamuhsim_perception::LaserScanInput;
using dynamuhsim_perception::Pose2D;
using dynamuhsim_perception::ScanProcessor;
using dynamuhsim_perception::ScanProcessorConfig;
using dynamuhsim_perception::Twist2D;

TEST(ScanProcessorTest, FiltersInvalidAndSelfHitsWithLaserExtrinsics)
{
  ScanProcessorConfig cfg;
  cfg.min_range_m = 0.15;
  cfg.max_range_m = 6.0;
  cfg.filter_self_hits = true;
  cfg.robot_half_length_m = 0.145;
  cfg.robot_half_width_m = 0.125;
  cfg.enable_deskew = false;

  ScanProcessor proc(cfg);

  // Laser mounted at x=+0.06, yaw=pi (DynamuhSim URDF convention):
  // beam angle=0 points backward (-X in base), beam angle=pi points forward (+X in base).
  const Pose2D base_to_laser{0.06, 0.0, M_PI};
  const Pose2D odom_base{1.0, 2.0, 0.0};

  LaserScanInput scan;
  scan.angle_min = 0.0;
  scan.angle_increment = M_PI / 2.0;  // 4 beams: 0 (-X), pi/2 (-Y), pi (+X), 3pi/2 (+Y)
  scan.sensor_range_min = 0.05;
  scan.sensor_range_max = 12.0;
  scan.ranges = {
    0.18f,  // self-hit in base: bx = 0.06 - 0.18 = -0.12 -> inside [-0.145, 0.145]!
    std::numeric_limits<float>::quiet_NaN(),
    1.94f,  // forward in base: bx = 0.06 + 1.94 = 2.00 -> odom x = 3.00, y = 2.00
    7.50f   // > max_range_m (6.0)
  };

  const auto pts = proc.process(scan, odom_base, odom_base, base_to_laser);
  ASSERT_EQ(pts.size(), 1U);
  EXPECT_NEAR(pts[0].x, 3.0, 1e-4);
  EXPECT_NEAR(pts[0].y, 2.0, 1e-4);
  EXPECT_EQ(pts[0].beam_index, 2U);
}

TEST(ScanProcessorTest, DeskewsFastRotationIntoStationaryOdomWall)
{
  ScanProcessorConfig cfg;
  cfg.min_range_m = 0.12;
  cfg.max_range_m = 8.0;
  cfg.filter_self_hits = false;
  cfg.enable_deskew = true;
  ScanProcessor proc(cfg);

  // Robot at origin spinning fast at 2.0 rad/s during a 0.10 s scan (0.20 rad total sweep).
  const Twist2D twist{0.0, 0.0, 2.0};
  const Pose2D base_to_laser{0.0, 0.0, 0.0};
  const Pose2D odom_start{0.0, 0.0, 0.0};

  LaserScanInput scan;
  const std::size_t n = 101U;
  scan.angle_min = -0.6;
  scan.angle_increment = 1.2 / static_cast<double>(n - 1U);
  scan.scan_time = 0.10;
  scan.time_increment = scan.scan_time / static_cast<double>(n - 1U);
  scan.sensor_range_min = 0.05;
  scan.sensor_range_max = 12.0;
  scan.ranges.resize(n);

  // Ground-truth stationary wall at x_odom = 2.0 m; compute exact range observed at beam t_i.
  for (std::size_t i = 0; i < n; ++i) {
    const double dt_i = static_cast<double>(i) * scan.time_increment;
    const double robot_yaw_i = twist.wz * dt_i;
    const double beam_world_angle = robot_yaw_i + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    scan.ranges[i] = static_cast<float>(2.0 / std::cos(beam_world_angle));
  }

  const auto pts = proc.process_with_twist(scan, odom_start, twist, base_to_laser);
  ASSERT_EQ(pts.size(), n);
  for (const auto & p : pts) {
    EXPECT_NEAR(p.x, 2.0, 1e-3);
  }
}

TEST(ScanProcessorTest, DeskewsReversedBeamTimesWithMidpointPose)
{
  ScanProcessorConfig cfg;
  cfg.reverse_beam_time = true;
  cfg.filter_self_hits = false;
  ScanProcessor proc(cfg);
  LaserScanInput scan;
  scan.angle_min = -0.30;
  scan.angle_increment = 0.006;
  scan.time_increment = 0.001;
  scan.scan_time = 0.10;
  scan.ranges.resize(101U);
  const Pose2D start{0.0, 0.0, 0.0};
  const Pose2D mid{0.02, 0.0, 0.07};
  const Pose2D end{0.04, 0.0, 0.23};
  const Pose2D mounting{0.06, 0.0, 0.0};
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double a = 1.0 - static_cast<double>(i) / 100.0;
    const auto base = a < 0.5 ? ScanProcessor::interpolate_pose(start, mid, 2.0 * a) :
      ScanProcessor::interpolate_pose(mid, end, 2.0 * a - 1.0);
    const auto sensor = ScanProcessor::compose_pose(base, mounting);
    const double heading = sensor.yaw + scan.angle_min + i * scan.angle_increment;
    scan.ranges[i] = static_cast<float>((2.0 - sensor.x) / std::cos(heading));
  }
  const auto points = proc.process(scan, start, end, mounting, mid);
  ASSERT_EQ(points.size(), scan.ranges.size());
  for (const auto & point : points) {
    EXPECT_NEAR(point.x, 2.0, 0.001);
  }
  EXPECT_NEAR(points.front().origin_x, ScanProcessor::compose_pose(end, mounting).x, 1e-6);
  EXPECT_NEAR(points.back().origin_x, mounting.x, 1e-6);
  ASSERT_TRUE(proc.scan_duration(scan).has_value());
  EXPECT_NEAR(*proc.scan_duration(scan), 0.1, 1e-6);
  scan.time_increment = 0.0;
  EXPECT_FALSE(proc.scan_duration(scan).has_value());
}

}  // namespace
