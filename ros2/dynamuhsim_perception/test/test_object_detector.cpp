#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "dynamuhsim_perception/object_detector.hpp"

namespace
{

using dynamuhsim_perception::ObjectDetector;
using dynamuhsim_perception::ObjectDetectorConfig;
using dynamuhsim_perception::Point2D;

TEST(ObjectDetectorTest, SeparatesObjectsMergesLegsRejectsWallsAndFlagsOcclusion)
{
  ObjectDetectorConfig cfg;
  cfg.base_cluster_dist_m = 0.09;
  cfg.adaptive_range_coeff = 2.0;
  cfg.cluster_merge_dist_m = 0.12;
  cfg.person_merge_dist_m = 0.30;
  cfg.min_cluster_points = 5U;
  cfg.max_object_diameter_m = 0.85;
  cfg.filter_flat_walls = true;
  cfg.detect_occlusion = true;
  cfg.occlusion_jump_m = 0.18;
  ObjectDetector detector(cfg);

  const double angle_inc = 0.00873;  // ~0.5 deg (RPLIDAR C1 resolution)

  std::vector<Point2D> pts;
  // 1. Curved compact object (chair/box) split across scan wrap-around (start + tail)
  pts.push_back(Point2D{1.50, 0.00, 1.50, 0U});
  pts.push_back(Point2D{1.54, 0.04, 1.54, 1U});
  pts.push_back(Point2D{1.56, 0.09, 1.56, 2U});

  // 2. Two legs of one walking person ~0.22 m apart at r ~ 2.0 m (should merge into 1 person)
  for (int k = 0; k < 5; ++k) {
    pts.push_back(Point2D{2.00 + 0.01 * (k % 2), 0.70 + 0.02 * k, 2.12, static_cast<std::size_t>(40 + k)});
  }
  for (int k = 0; k < 5; ++k) {
    pts.push_back(Point2D{2.03 + 0.01 * (k % 2), 0.96 + 0.02 * k, 2.24, static_cast<std::size_t>(48 + k)});
  }

  // 3. Flat wall segment (0.65 m long, < 2 cm thick) -> rejected by PCA wall filter
  for (int k = 0; k < 15; ++k) {
    pts.push_back(Point2D{0.50 + 0.045 * k, -1.80, 1.95, static_cast<std::size_t>(100 + k)});
  }

  // 4. Giant corner/wall (> 0.85 m diameter) -> rejected by max_object_diameter_m
  for (int k = 0; k < 20; ++k) {
    pts.push_back(Point2D{-2.0, -0.60 + 0.06 * k, 2.2, static_cast<std::size_t>(150 + k)});
  }

  // 5. Closer foreground pillar at (1.2, -0.4) partially occluding a compact box behind it at (2.2, -0.3)
  for (int k = 0; k < 6; ++k) {
    const double y = -0.50 + 0.03 * k;
    pts.push_back(Point2D{1.20 + 0.02 * std::sin(k), y, 1.28, static_cast<std::size_t>(200 + k)});
  }
  for (int k = 0; k < 6; ++k) {
    const double y = -0.32 + 0.03 * k;
    pts.push_back(Point2D{2.20 + 0.03 * std::sin(k), y, 2.23, static_cast<std::size_t>(207 + k)});
  }

  // Tail part of wrap-around Object 1
  pts.push_back(Point2D{1.56, -0.09, 1.56, 717U});
  pts.push_back(Point2D{1.54, -0.04, 1.54, 718U});
  pts.push_back(Point2D{1.50, -0.02, 1.50, 719U});

  const auto dets = detector.detect(pts, angle_inc);
  ASSERT_EQ(dets.size(), 4U);

  // Foreground pillar (1.2, -0.42), wrap-around chair (1.53, 0.0), merged person (2.02, 0.87), occluded box (2.21, -0.24)
  EXPECT_NEAR(dets[0].x, 1.21, 0.05);
  EXPECT_FALSE(dets[0].is_occluded);

  EXPECT_NEAR(dets[1].x, 1.53, 0.05);
  EXPECT_NEAR(dets[1].y, 0.0, 0.05);
  EXPECT_EQ(dets[1].point_count, 6U);
  EXPECT_FALSE(dets[1].is_occluded);

  EXPECT_NEAR(dets[2].x, 2.02, 0.05);
  EXPECT_NEAR(dets[2].y, 0.87, 0.06);
  EXPECT_EQ(dets[2].point_count, 10U);
  EXPECT_FALSE(dets[2].is_occluded);

  EXPECT_NEAR(dets[3].x, 2.21, 0.05);
  EXPECT_TRUE(dets[3].is_occluded);
}

TEST(ObjectDetectorTest, CompactPartMergeDoesNotChainAcrossThreeClusters)
{
  ObjectDetectorConfig cfg;
  cfg.filter_flat_walls = false;
  ObjectDetector detector(cfg);
  std::vector<Point2D> points;
  for (unsigned part = 0; part < 3; ++part) {
    for (unsigned beam = 0; beam < 5; ++beam) {
      const double y = part * 0.28 + beam * 0.025;
      points.push_back({2.0, y, std::hypot(2.0, y), part * 20 + beam});
    }
  }
  const auto detections = detector.detect(points, 0.005, 200);
  ASSERT_EQ(detections.size(), 2U);
  EXPECT_EQ(detections[0].point_count + detections[1].point_count, 15U);
  EXPECT_LE(detections[0].point_count, 10U);
  EXPECT_LE(detections[1].point_count, 10U);
}

}  // namespace
