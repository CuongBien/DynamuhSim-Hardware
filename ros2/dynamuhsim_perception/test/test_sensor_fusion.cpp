#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "dynamuhsim_perception/sensor_fusion.hpp"

namespace
{

using dynamuhsim_perception::CameraFov2D;
using dynamuhsim_perception::CameraHumanObservation;
using dynamuhsim_perception::FusedObjectState;
using dynamuhsim_perception::LidarTrackObservation;
using dynamuhsim_perception::MotionState;
using dynamuhsim_perception::SemanticClass;
using dynamuhsim_perception::SensorFusion;
using dynamuhsim_perception::SensorFusionConfig;
using dynamuhsim_perception::TrackingState;
using dynamuhsim_perception::kSourceLidar;
using dynamuhsim_perception::kSourceRgbd;

LidarTrackObservation make_lidar(
  std::uint32_t id,
  double x,
  double y,
  double vx = 0.0,
  double vy = 0.0,
  TrackingState ts = TrackingState::CONFIRMED,
  MotionState ms = MotionState::UNKNOWN,
  double pos_var = 0.0036)
{
  LidarTrackObservation obs;
  obs.lidar_id = id;
  obs.tracking_state = ts;
  obs.motion_state = ms;
  obs.x = x;
  obs.y = y;
  obs.vx = vx;
  obs.vy = vy;
  obs.radius = 0.22;
  obs.confidence = 0.85;
  obs.covariance.fill(0.0);
  obs.covariance[0] = pos_var;
  obs.covariance[5] = pos_var;
  obs.covariance[10] = 0.04;
  obs.covariance[15] = 0.04;
  obs.age = 5;
  obs.hits = 5;
  obs.missed = 0;
  return obs;
}

CameraHumanObservation make_camera(
  double x,
  double y,
  double depth_m,
  double conf = 0.88,
  std::uint32_t samples = 60,
  bool has_odom = true)
{
  CameraHumanObservation det;
  det.class_id = 0;
  det.class_name = "person";
  det.confidence = conf;
  det.x = x;
  det.y = y;
  det.depth_m = depth_m;
  det.valid_depth_samples = samples;
  det.has_odom_pose = has_odom;
  return det;
}

TEST(SensorFusionTest, FusesLidarAndRgbdIntoSingleConfirmedHumanTrack)
{
  SensorFusion fusion;
  std::vector<FusedObjectState> state;

  for (int k = 0; k < 6; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    const double px = 2.5 - 0.60 * t;
    const double py = -0.35 + 0.10 * t;
    fusion.ingest_lidar(
      {make_lidar(10U, px, py, -0.60, 0.10, TrackingState::CONFIRMED, MotionState::DYNAMIC)},
      t);
    state = fusion.ingest_camera(
      {make_camera(px + 0.02, py - 0.01, std::hypot(px, py), 0.91)},
      t + 0.02);
  }

  ASSERT_EQ(state.size(), 1U);
  const auto & obj = state.front();
  EXPECT_EQ(obj.class_id, SemanticClass::PERSON);
  EXPECT_EQ(obj.class_name, "person");
  EXPECT_EQ(obj.tracking_state, TrackingState::CONFIRMED);
  EXPECT_EQ(obj.motion_state, MotionState::DYNAMIC);
  EXPECT_EQ(obj.source_mask, static_cast<std::uint8_t>(kSourceLidar | kSourceRgbd));
  EXPECT_GT(obj.semantic_confidence, 0.85);
  EXPECT_LT(obj.vx, -0.35);
}

TEST(SensorFusionTest, MergesSplitLegClustersViaManyToOneWithoutDuplicateId)
{
  SensorFusion fusion;
  std::vector<FusedObjectState> state;

  // Two split leg tracks ~0.34 m apart belong to one person at y = 0.0.
  for (int k = 0; k < 5; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    const double x = 2.2 - 0.40 * t;
    state = fusion.ingest_lidar(
      {
        make_lidar(1U, x, -0.17, -0.40, 0.0, TrackingState::CONFIRMED, MotionState::DYNAMIC),
        make_lidar(2U, x, +0.17, -0.40, 0.0, TrackingState::CONFIRMED, MotionState::DYNAMIC),
      },
      t);
    state = fusion.ingest_camera({make_camera(x, 0.0, x, 0.90)}, t + 0.015);
  }

  ASSERT_EQ(state.size(), 1U);
  const std::uint32_t unified_id = state.front().id;
  EXPECT_EQ(state.front().class_id, SemanticClass::PERSON);
  EXPECT_EQ(state.front().source_mask, static_cast<std::uint8_t>(kSourceLidar | kSourceRgbd));

  // Subsequent LiDAR scan with both leg IDs must stay merged into the same unified ID.
  state = fusion.ingest_lidar(
    {
      make_lidar(1U, 1.72, -0.16, -0.40, 0.0, TrackingState::CONFIRMED, MotionState::DYNAMIC),
      make_lidar(2U, 1.72, +0.16, -0.40, 0.0, TrackingState::CONFIRMED, MotionState::DYNAMIC),
    },
    0.50);
  ASSERT_EQ(state.size(), 1U);
  EXPECT_EQ(state.front().id, unified_id);
}

TEST(SensorFusionTest, DoesNotMergeTwoNearbyPeople)
{
  SensorFusion fusion;
  std::vector<FusedObjectState> state;

  // Two people standing side by side 0.85 m apart.
  for (int k = 0; k < 4; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    fusion.ingest_lidar(
      {
        make_lidar(11U, 2.0, -0.42, 0.0, 0.0, TrackingState::CONFIRMED, MotionState::STATIC),
        make_lidar(12U, 2.0, +0.43, 0.0, 0.0, TrackingState::CONFIRMED, MotionState::STATIC),
      },
      t);
    state = fusion.ingest_camera(
      {
        make_camera(2.0, -0.42, 2.04, 0.88),
        make_camera(2.0, +0.43, 2.05, 0.88),
      },
      t + 0.02);
  }

  ASSERT_EQ(state.size(), 2U);
  EXPECT_NE(state[0].id, state[1].id);
  EXPECT_EQ(state[0].class_id, SemanticClass::PERSON);
  EXPECT_EQ(state[1].class_id, SemanticClass::PERSON);

  // Even if camera only sees one of them, max_person_span_m prevents merging at 0.85 m.
  SensorFusion fusion_single_cam;
  fusion_single_cam.ingest_lidar(
    {
      make_lidar(21U, 2.0, -0.42, 0.0, 0.0, TrackingState::CONFIRMED, MotionState::STATIC),
      make_lidar(22U, 2.0, +0.43, 0.0, 0.0, TrackingState::CONFIRMED, MotionState::STATIC),
    },
    0.0);
  auto single_cam_state = fusion_single_cam.ingest_camera(
    {make_camera(2.0, -0.42, 2.04, 0.90)}, 0.02);
  ASSERT_EQ(single_cam_state.size(), 2U);
}

TEST(SensorFusionTest, PreservesUnknownGeometricTrackWhenCameraDoesNotDetectPerson)
{
  SensorFusion fusion;
  CameraFov2D fov{0.0, 0.0, 0.0, 1.15, 0.25, 8.0};

  std::vector<FusedObjectState> state;
  for (int k = 0; k < 5; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    fusion.ingest_lidar(
      {make_lidar(5U, 1.8, 0.1, 0.0, 0.0, TrackingState::CONFIRMED, MotionState::STATIC)},
      t);
    state = fusion.ingest_camera({}, t + 0.02, fov);
  }

  ASSERT_EQ(state.size(), 1U);
  EXPECT_EQ(state.front().class_id, SemanticClass::UNKNOWN);
  EXPECT_EQ(state.front().tracking_state, TrackingState::CONFIRMED);
  EXPECT_EQ(state.front().source_mask, kSourceLidar);
}

TEST(SensorFusionTest, SpawnsCameraOnlyTrackOnlyWhenDepthIsValid)
{
  SensorFusion fusion;

  // Invalid depth / missing odom pose must not create a camera-only track.
  auto s0 = fusion.ingest_camera({make_camera(2.0, 0.2, 0.0, 0.95, 0, false)}, 0.0);
  EXPECT_TRUE(s0.empty());

  // Valid depth without LiDAR must create and confirm a camera-only PERSON track.
  std::vector<FusedObjectState> state;
  for (int k = 1; k <= 4; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    state = fusion.ingest_camera({make_camera(2.5 - 0.5 * t, 0.1, 2.3, 0.89, 55, true)}, t);
  }

  ASSERT_EQ(state.size(), 1U);
  EXPECT_EQ(state.front().class_id, SemanticClass::PERSON);
  EXPECT_EQ(state.front().tracking_state, TrackingState::CONFIRMED);
  EXPECT_EQ(state.front().source_mask, kSourceRgbd);
  EXPECT_FALSE(state.front().has_lidar_stamp);
  EXPECT_TRUE(state.front().has_camera_stamp);
}

TEST(SensorFusionTest, MaintainsIdAndPersonClassWhenLeavingCameraFov)
{
  SensorFusion fusion;
  CameraFov2D fov{0.0, 0.0, 0.0, 1.10, 0.25, 8.0};

  // Person walks laterally along +y at 0.8 m/s: starts inside FOV (y = 0.2..0.68),
  // then exits camera FOV (bearing > 0.55 rad when y > 1.23 at x = 2.0).
  std::vector<FusedObjectState> state;
  for (int k = 0; k <= 6; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    const double py = 0.2 + 0.8 * t;
    fusion.ingest_lidar(
      {make_lidar(7U, 2.0, py, 0.0, 0.8, TrackingState::CONFIRMED, MotionState::DYNAMIC)},
      t);
    state = fusion.ingest_camera({make_camera(2.0, py, std::hypot(2.0, py), 0.92)}, t + 0.02, fov);
  }
  ASSERT_EQ(state.size(), 1U);
  const std::uint32_t person_id = state.front().id;
  EXPECT_EQ(state.front().class_id, SemanticClass::PERSON);

  // Person continues walking out of camera FOV (t = 0.7..2.5, y = 0.76..2.20);
  // camera detects nothing once y > 1.25 while LiDAR keeps tracking smoothly.
  for (int k = 7; k <= 25; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    const double py = 0.2 + 0.8 * t;
    fusion.ingest_lidar(
      {make_lidar(7U, 2.0, py, 0.0, 0.8, TrackingState::CONFIRMED, MotionState::DYNAMIC)},
      t);
    if (py <= 1.20) {
      state = fusion.ingest_camera({make_camera(2.0, py, std::hypot(2.0, py), 0.92)}, t + 0.02, fov);
    } else {
      state = fusion.ingest_camera({}, t + 0.02, fov);
    }
  }

  ASSERT_EQ(state.size(), 1U);
  EXPECT_EQ(state.front().id, person_id);
  EXPECT_EQ(state.front().class_id, SemanticClass::PERSON);
  EXPECT_EQ(state.front().source_mask, kSourceLidar);
  EXPECT_EQ(state.front().tracking_state, TrackingState::CONFIRMED);

  // If a static LiDAR object remains outside camera FOV long enough for semantic_confidence
  // to decay below semantic_demote_threshold, it must demote back to UNKNOWN (no 0% zombie PERSON).
  for (int k = 26; k <= 400; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    state = fusion.ingest_lidar(
      {make_lidar(7U, 2.0, 2.20, 0.0, 0.0, TrackingState::CONFIRMED, MotionState::STATIC)},
      t);
  }
  ASSERT_EQ(state.size(), 1U);
  EXPECT_EQ(state.front().class_id, SemanticClass::UNKNOWN);
}

TEST(SensorFusionTest, CoastsAndExpiresWhenBothSensorsLoseObject)
{
  SensorFusion fusion;
  fusion.ingest_lidar(
    {make_lidar(9U, 2.0, 0.0, 0.5, 0.0, TrackingState::CONFIRMED, MotionState::DYNAMIC)}, 0.0);
  auto init = fusion.ingest_camera({make_camera(2.0, 0.0, 2.0, 0.90)}, 0.02);
  ASSERT_EQ(init.size(), 1U);
  EXPECT_EQ(init.front().tracking_state, TrackingState::CONFIRMED);

  // Brief unobserved gap -> COASTED, not immediately deleted.
  auto coasted = fusion.step_to(0.60);
  ASSERT_EQ(coasted.size(), 1U);
  EXPECT_EQ(coasted.front().tracking_state, TrackingState::COASTED);
  EXPECT_EQ(coasted.front().source_mask, 0U);

  // Past max_missed_confirmed_s (1.20 s) -> expired, no phantom objects.
  auto expired = fusion.step_to(1.40);
  EXPECT_TRUE(expired.empty());
}

TEST(SensorFusionTest, AlignsOutOfOrderDelayedCameraObservationWithoutDuplicating)
{
  SensorFusion fusion;
  // Person moving along +x at 1.0 m/s.
  fusion.ingest_lidar(
    {make_lidar(3U, 2.00, 0.0, 1.0, 0.0, TrackingState::CONFIRMED, MotionState::DYNAMIC)}, 0.00);
  fusion.ingest_lidar(
    {make_lidar(3U, 2.10, 0.0, 1.0, 0.0, TrackingState::CONFIRMED, MotionState::DYNAMIC)}, 0.10);

  // Delayed camera detection stamped at t=0.06 (where x=2.06) arrives after t=0.10 LiDAR.
  auto state = fusion.ingest_camera({make_camera(2.06, 0.0, 2.06, 0.93)}, 0.06);
  ASSERT_EQ(state.size(), 1U);
  EXPECT_EQ(state.front().class_id, SemanticClass::PERSON);
  EXPECT_NEAR(state.front().x, 2.10, 0.08);
}

TEST(SensorFusionTest, UncertaintyAwareFusionWeightsAccurateLidarOverFarCamera)
{
  SensorFusion fusion;
  CameraFov2D fov{0.0, 0.0, 0.0, 1.15, 0.25, 8.0};

  // At 5.0 m depth, LiDAR has low variance (0.05^2 = 0.0025), while far RGB-D has much higher
  // radial depth variance (~0.33^2 = 0.109). Fused x must stay much closer to LiDAR than 50/50 avg.
  fusion.ingest_lidar(
    {make_lidar(4U, 5.00, 0.0, 0.0, 0.0, TrackingState::CONFIRMED, MotionState::STATIC, 0.0025)},
    0.0);
  auto state = fusion.ingest_camera({make_camera(5.30, 0.0, 5.30, 0.85, 30)}, 0.02, fov);

  ASSERT_EQ(state.size(), 1U);
  EXPECT_EQ(state.front().class_id, SemanticClass::PERSON);
  EXPECT_LT(state.front().x, 5.10);  // Naive average would be 5.15 m.
}

}  // namespace
