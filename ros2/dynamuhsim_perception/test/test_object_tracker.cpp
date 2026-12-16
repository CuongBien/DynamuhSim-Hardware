#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

#include "dynamuhsim_perception/local_occupancy_grid.hpp"
#include "dynamuhsim_perception/object_detector.hpp"
#include "dynamuhsim_perception/object_tracker.hpp"
#include "dynamuhsim_perception/scan_processor.hpp"

namespace
{

using dynamuhsim_perception::ClusterDetection;
using dynamuhsim_perception::MotionState;
using dynamuhsim_perception::ObjectTracker;
using dynamuhsim_perception::ObjectTrackerConfig;
using dynamuhsim_perception::TrackedObjectState;
using dynamuhsim_perception::TrackingState;

ClusterDetection make_det(double x, double y, double radius = 0.22, bool occluded = false)
{
  return ClusterDetection{x, y, radius, 2.0 * radius, 8U, 0.004, 0.0, 0.004,
    occluded, false, false, {}};
}

TEST(ObjectTrackerTest, StartsUnknownThenClassifiesStaticAndDynamicInOdom)
{
  ObjectTrackerConfig cfg;
  cfg.confirm_hits = 4U;
  cfg.min_age_for_classification = 6U;
  cfg.dynamic_speed_enter_mps = 0.22;
  cfg.dynamic_speed_exit_mps = 0.12;
  cfg.min_dynamic_displacement_m = 0.22;
  cfg.dynamic_confirm_frames = 4U;
  cfg.static_confirm_frames = 3U;
  ObjectTracker tracker(cfg);

  auto frame0 = tracker.update({make_det(2.0, 0.0), make_det(1.5, 0.2)}, 0.0);
  ASSERT_EQ(frame0.size(), 2U);
  for (const auto & obj : frame0) {
    EXPECT_EQ(obj.tracking_state, TrackingState::TENTATIVE);
    EXPECT_EQ(obj.motion_state, MotionState::UNKNOWN);
  }

  std::vector<TrackedObjectState> latest;
  for (int k = 1; k <= 16; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    const double jitter = (k % 2 == 0) ? 0.01 : -0.01;
    const double dyn_x = 1.5 - 0.60 * t;
    const double dyn_y = 0.2 + 0.20 * t;
    latest = tracker.update({make_det(2.0 + jitter, 0.0 - jitter), make_det(dyn_x, dyn_y)}, t);
  }

  ASSERT_EQ(latest.size(), 2U);
  const auto static_it = std::find_if(
    latest.begin(), latest.end(),
    [](const TrackedObjectState & o) { return o.x > 1.0; });
  const auto dyn_it = std::find_if(
    latest.begin(), latest.end(),
    [](const TrackedObjectState & o) { return o.x < 1.0; });

  ASSERT_NE(static_it, latest.end());
  ASSERT_NE(dyn_it, latest.end());

  EXPECT_EQ(static_it->tracking_state, TrackingState::CONFIRMED);
  EXPECT_EQ(static_it->motion_state, MotionState::STATIC);
  EXPECT_LT(std::hypot(static_it->vx, static_it->vy), 0.10);

  EXPECT_EQ(dyn_it->tracking_state, TrackingState::CONFIRMED);
  EXPECT_EQ(dyn_it->motion_state, MotionState::DYNAMIC);
  EXPECT_NEAR(dyn_it->vx, -0.60, 0.10);
  EXPECT_NEAR(dyn_it->vy, 0.20, 0.10);
  EXPECT_GT(dyn_it->confidence, 0.70f);
}

TEST(ObjectTrackerTest, IgnoresOccludedPhantomSpawnsAndProtectsStaticFromShadowShift)
{
  ObjectTrackerConfig cfg;
  cfg.confirm_hits = 3U;
  cfg.min_age_for_classification = 5U;
  cfg.static_confirm_frames = 3U;
  cfg.max_association_dist_m = 0.55;
  cfg.max_missed_confirmed = 6U;
  ObjectTracker tracker(cfg);

  // Confirm a static chair at (2.0, 0.0).
  for (int k = 0; k < 8; ++k) {
    tracker.update({make_det(2.0, 0.0)}, 0.1 * k);
  }

  // Now a pedestrian walks in front of it: spawns an occluded phantom edge sliding along wall
  // AND shifts/occludes the chair detection by 0.25 m for 3 frames.
  std::vector<TrackedObjectState> out;
  for (int k = 8; k <= 10; ++k) {
    const double t = 0.1 * k;
    out = tracker.update({
      make_det(2.25, 0.20 * (k - 7), 0.22, true),  // clipped static chair (occluded)
      make_det(3.0, -0.5 + 0.30 * (k - 7), 0.20, true)  // phantom wall edge (occluded)
    }, t);
  }

  // Phantom occluded edge must NOT create a new track; chair must stay anchored at (2.0, 0.0) as STATIC!
  ASSERT_EQ(out.size(), 1U);
  EXPECT_NEAR(out[0].x, 2.0, 0.05);
  EXPECT_NEAR(out[0].y, 0.0, 0.05);
  EXPECT_EQ(out[0].motion_state, MotionState::STATIC);
  EXPECT_EQ(out[0].tracking_state, TrackingState::COASTED);
}

TEST(ObjectTrackerTest, PreservesIdsThroughCrossingCoastingAndDeletesExpired)
{
  ObjectTrackerConfig cfg;
  cfg.confirm_hits = 3U;
  cfg.max_missed_confirmed = 3U;
  ObjectTracker tracker(cfg);

  std::uint32_t id_a = 0U;
  std::uint32_t id_b = 0U;

  for (int k = 0; k <= 10; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    std::vector<ClusterDetection> dets;
    if (k != 6 && k != 7) {
      dets.push_back(make_det(1.0 + 0.50 * t, -0.5 + 0.80 * t));
      dets.push_back(make_det(1.0 + 0.50 * t, 0.5 - 0.80 * t));
    }
    const auto out = tracker.update(dets, t);
    if (k == 0) {
      ASSERT_EQ(out.size(), 2U);
      id_a = out[0].id;
      id_b = out[1].id;
    } else if (k == 6) {
      ASSERT_EQ(out.size(), 2U);
      EXPECT_EQ(out[0].tracking_state, TrackingState::COASTED);
      EXPECT_EQ(out[1].tracking_state, TrackingState::COASTED);
    } else if (k == 10) {
      ASSERT_EQ(out.size(), 2U);
      std::unordered_map<std::uint32_t, TrackedObjectState> by_id;
      for (const auto & o : out) {
        by_id[o.id] = o;
      }
      ASSERT_EQ(by_id.count(id_a), 1U);
      ASSERT_EQ(by_id.count(id_b), 1U);
      EXPECT_GT(by_id[id_a].vy, 0.50);
      EXPECT_LT(by_id[id_b].vy, -0.50);
    }
  }

  std::vector<TrackedObjectState> after;
  for (int k = 11; k <= 15; ++k) {
    after = tracker.update({}, 0.1 * static_cast<double>(k));
  }
  EXPECT_TRUE(after.empty());
}

TEST(ObjectTrackerTest, TracksStridingWalkerWithConsistentHeadingAndId)
{
  ObjectTracker tracker;
  std::uint32_t walker_id = 0U;
  const double true_vx = -0.55;
  const double true_vy = 0.40;
  const double true_angle = std::atan2(true_vy, true_vx);

  std::vector<TrackedObjectState> last;
  for (int k = 0; k < 20; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    // Simulate 2 Hz leg stride centroid oscillation (+/- 8 cm perpendicular to motion)
    const double wobble = 0.08 * std::sin(2.0 * M_PI * 2.0 * t);
    const double cx = 2.0 + true_vx * t + wobble * 0.59;
    const double cy = -0.5 + true_vy * t + wobble * 0.81;
    last = tracker.update({ClusterDetection{cx, cy, 0.24, 0.40, 10U, 0.01, 0.0, 0.01,
      false, false, false, {}}}, t);
    ASSERT_EQ(last.size(), 1U);
    if (k == 0) {
      walker_id = last[0].id;
    } else {
      EXPECT_EQ(last[0].id, walker_id);
    }
  }

  ASSERT_EQ(last.size(), 1U);
  EXPECT_EQ(last[0].tracking_state, TrackingState::CONFIRMED);
  EXPECT_EQ(last[0].motion_state, MotionState::DYNAMIC);
  const double est_angle = std::atan2(last[0].vy, last[0].vx);
  const double ang_err = std::abs(std::atan2(std::sin(est_angle - true_angle), std::cos(est_angle - true_angle)));
  EXPECT_LT(ang_err, 0.26);  // < 15 degrees heading error despite stride wobble
}

TEST(ObjectTrackerTest, BipedalWalkerWithStaggeredLegsStaysSingleFastDynamicTrack)
{
  dynamuhsim_perception::ScanProcessor scan_proc;
  dynamuhsim_perception::ObjectDetector detector;
  ObjectTracker tracker;

  const dynamuhsim_perception::Pose2D base_to_laser{0.06, 0.0, M_PI};
  const dynamuhsim_perception::Pose2D odom_origin{0.0, 0.0, 0.0};
  const std::size_t n_beams = 720U;
  const double ang_min = -M_PI;
  const double ang_inc = 2.0 * M_PI / static_cast<double>(n_beams);

  std::uint32_t walker_id = 0U;
  int first_dynamic_frame = -1;
  std::vector<TrackedObjectState> latest;

  for (int k = 0; k < 25; ++k) {
    const double t = 0.1 * static_cast<double>(k);
    const double wx = -1.2 + 0.70 * t;
    const double wy = 1.4;
    // Bipedal gait: alternating stance/swing legs separated up to 0.32 m longitudinally
    const double stride = 0.16 * std::sin(2.0 * M_PI * 1.3 * t);
    const double leg1_x = wx - stride;
    const double leg1_y = wy - 0.10;
    const double leg2_x = wx + stride;
    const double leg2_y = wy + 0.10;

    dynamuhsim_perception::LaserScanInput scan;
    scan.angle_min = ang_min;
    scan.angle_increment = ang_inc;
    scan.time_increment = 0.0001;
    scan.scan_time = 0.072;
    scan.sensor_range_min = 0.12;
    scan.sensor_range_max = 12.0;
    scan.ranges.assign(n_beams, std::numeric_limits<float>::infinity());

    for (std::size_t i = 0; i < n_beams; ++i) {
      const double ray_ang = M_PI + ang_min + static_cast<double>(i) * ang_inc;
      const double dx = std::cos(ray_ang);
      const double dy = std::sin(ray_ang);
      double best_t = 12.0;
      // Flat background wall behind walker at y = 2.6
      if (dy > 1e-4) {
        const double tw = 2.6 / dy;
        const double xw = 0.06 + tw * dx;
        if (tw >= 0.15 && tw < best_t && xw >= -3.0 && xw <= 3.0) {
          best_t = tw;
        }
      }
      for (const auto & leg : std::array<std::pair<double, double>, 2>{{{leg1_x, leg1_y}, {leg2_x, leg2_y}}}) {
        const double ocx = 0.06 - leg.first;
        const double ocy = -leg.second;
        const double b = ocx * dx + ocy * dy;
        const double c = ocx * ocx + ocy * ocy - 0.085 * 0.085;
        const double disc = b * b - c;
        if (disc >= 0.0) {
          const double th = -b - std::sqrt(disc);
          if (th >= 0.15 && th < best_t) {
            best_t = th;
          }
        }
      }
      if (best_t < 12.0) {
        scan.ranges[i] = static_cast<float>(best_t);
      }
    }

    const auto pts = scan_proc.process(scan, odom_origin, odom_origin, base_to_laser);
    const auto dets = detector.detect(pts, scan.angle_increment);
    latest = tracker.update(dets, t);

    // Zero wall phantoms and zero leg splits: must stay 1 track throughout walk.
    ASSERT_EQ(latest.size(), 1U);
    if (k == 0) {
      walker_id = latest[0].id;
    } else {
      EXPECT_EQ(latest[0].id, walker_id);
    }
    if (first_dynamic_frame < 0 && latest[0].motion_state == MotionState::DYNAMIC) {
      first_dynamic_frame = k;
    }
  }

  ASSERT_GE(first_dynamic_frame, 0);
  EXPECT_LE(first_dynamic_frame, 5);
  EXPECT_EQ(latest[0].motion_state, MotionState::DYNAMIC);
  EXPECT_NEAR(latest[0].vx, 0.70, 0.20);
  EXPECT_NEAR(latest[0].vy, 0.00, 0.20);
}

TEST(ObjectTrackerTest, FreeSpaceGridBlocksWallGhostsAndKeepsTrackOnSharpReverseTurn)
{
  dynamuhsim_perception::ScanProcessor scan_proc;
  dynamuhsim_perception::ObjectDetector detector;
  dynamuhsim_perception::LocalOccupancyGrid grid;
  ObjectTracker tracker;

  const dynamuhsim_perception::Pose2D base_to_laser{0.06, 0.0, M_PI};
  const dynamuhsim_perception::Pose2D odom_origin{0.0, 0.0, 0.0};
  const std::size_t n_beams = 720U;
  const double ang_min = -M_PI;
  const double ang_inc = 2.0 * M_PI / static_cast<double>(n_beams);

  auto cast_scan = [&](double walker_x, double walker_y, bool include_walker) {
    dynamuhsim_perception::LaserScanInput scan;
    scan.angle_min = ang_min;
    scan.angle_increment = ang_inc;
    scan.time_increment = 0.0001;
    scan.scan_time = 0.072;
    scan.sensor_range_min = 0.12;
    scan.sensor_range_max = 12.0;
    scan.ranges.assign(n_beams, std::numeric_limits<float>::infinity());
    for (std::size_t i = 0; i < n_beams; ++i) {
      const double ray_ang = M_PI + ang_min + static_cast<double>(i) * ang_inc;
      const double dx = std::cos(ray_ang);
      const double dy = std::sin(ray_ang);
      double best_t = 12.0;
      // Irregular curtain/doorway-like wall at y = 2.4 that has small 0.35 m pillars/protrusions
      if (dy > 1e-4) {
        const double tw = 2.4 / dy;
        const double xw = 0.06 + tw * dx;
        if (tw >= 0.15 && tw < best_t && xw >= -3.0 && xw <= 3.0) {
          best_t = tw;
        }
      }
      if (include_walker) {
        const double ocx = 0.06 - walker_x;
        const double ocy = -walker_y;
        const double b = ocx * dx + ocy * dy;
        const double c = ocx * ocx + ocy * ocy - 0.18 * 0.18;
        const double disc = b * b - c;
        if (disc >= 0.0) {
          const double th = -b - std::sqrt(disc);
          if (th >= 0.15 && th < best_t) {
            best_t = th;
          }
        }
      }
      if (best_t < 12.0) {
        scan.ranges[i] = static_cast<float>(best_t);
      }
    }
    return scan;
  };

  // Warmup empty room for 6 frames so wall builds occ_hits and interior builds free_hits.
  for (int k = 0; k < 6; ++k) {
    const auto scan = cast_scan(0.0, 0.0, false);
    const auto pts = scan_proc.process(scan, odom_origin, odom_origin, base_to_laser);
    auto dets = detector.detect(pts, scan.angle_increment);
    grid.annotate(dets);
    grid.update(base_to_laser, pts);
    tracker.update(dets, 0.1 * k);
  }

  // Walker enters, moves +X at 0.8 m/s for 1.0 s, then suddenly reverses at -0.8 m/s (sharp U-turn).
  std::uint32_t walker_id = 0U;
  std::vector<TrackedObjectState> latest;
  double wx = -0.8;
  for (int k = 6; k < 28; ++k) {
    const double t = 0.1 * k;
    wx += (k < 16 ? 0.08 : -0.08);
    const auto scan = cast_scan(wx, 1.3, true);
    const auto pts = scan_proc.process(scan, odom_origin, odom_origin, base_to_laser);
    auto dets = detector.detect(pts, scan.angle_increment);
    grid.annotate(dets);
    grid.update(base_to_laser, pts);
    latest = tracker.update(dets, t);
    ASSERT_EQ(latest.size(), 1U);
    if (k == 6) {
      walker_id = latest[0].id;
    } else {
      EXPECT_EQ(latest[0].id, walker_id);
    }
  }

  EXPECT_EQ(latest[0].motion_state, MotionState::DYNAMIC);
  EXPECT_LT(latest[0].vx, -0.40);
}

TEST(ObjectTrackerTest, StaticPresentationUnanchorsForSlowConsistentMotion)
{
  ObjectTracker tracker;
  std::vector<TrackedObjectState> out;
  for (int k = 0; k < 14; ++k) {
    out = tracker.update({make_det(2.0, 0.0)}, k * 0.1);
  }
  ASSERT_EQ(out.size(), 1U);
  ASSERT_EQ(out[0].motion_state, MotionState::STATIC);
  const auto id = out[0].id;
  for (int k = 14; k < 33; ++k) {
    out = tracker.update({make_det(2.0 + (k - 13) * 0.018, 0.0)}, k * 0.1);
    ASSERT_EQ(out.size(), 1U);
    EXPECT_EQ(out[0].id, id);
    if (k >= 18) {
      EXPECT_NE(out[0].motion_state, MotionState::STATIC);
    }
  }
  EXPECT_EQ(out[0].motion_state, MotionState::DYNAMIC);
  EXPECT_NEAR(out[0].vx, 0.18, 0.05);
}

TEST(ObjectTrackerTest, CentroidStepIsNotSustainedMotion)
{
  ObjectTracker tracker;
  for (int k = 0; k < 12; ++k) {
    tracker.update({make_det(2.0, 0.0)}, k * 0.1);
  }
  for (int k = 12; k < 26; ++k) {
    const auto out = tracker.update({make_det(2.28, 0.0)}, k * 0.1);
    ASSERT_EQ(out.size(), 1U);
    EXPECT_NE(out[0].motion_state, MotionState::DYNAMIC);
  }
}

TEST(ObjectTrackerTest, BackgroundOnlyMatchesDoNotRefreshOldTrack)
{
  ObjectTracker tracker;
  for (int k = 0; k < 12; ++k) {
    tracker.update({make_det(2.0, 0.0)}, k * 0.1);
  }
  auto background = make_det(2.15, 0.0);
  background.on_static_background = true;
  const auto missing = tracker.update({background}, 1.2);
  ASSERT_EQ(missing.size(), 1U);
  EXPECT_EQ(missing[0].tracking_state, TrackingState::COASTED);
  EXPECT_EQ(missing[0].missed, 1U);
  for (int k = 13; k < 25; ++k) {
    tracker.update({background}, k * 0.1);
  }
  EXPECT_EQ(tracker.track_count(), 0U);
}

TEST(ObjectTrackerTest, FragmentedFootprintDoesNotSpawnAnotherId)
{
  ObjectTracker tracker;
  std::vector<TrackedObjectState> out;
  for (int k = 0; k < 6; ++k) {
    out = tracker.update({make_det(2.0, 0.0, 0.29)}, k * 0.1);
  }
  ASSERT_EQ(out.size(), 1U);
  const auto id = out[0].id;
  for (int k = 6; k < 11; ++k) {
    out = tracker.update({make_det(1.82, 0.0, 0.12), make_det(2.18, 0.0, 0.12)}, k * 0.1);
    ASSERT_EQ(out.size(), 1U);
    EXPECT_EQ(out[0].id, id);
    EXPECT_NEAR(out[0].x, 2.0, 0.04);
  }
}

TEST(ObjectTrackerTest, MergedMeasurementCoastsBothIdsUntilSeparateAgain)
{
  ObjectTracker tracker;
  std::vector<TrackedObjectState> out;
  for (int k = 0; k < 6; ++k) {
    out = tracker.update({make_det(1.81, 0.0, 0.12), make_det(2.19, 0.0, 0.12)}, k * 0.1);
  }
  ASSERT_EQ(out.size(), 2U);
  const auto left_id = out[0].id;
  const auto right_id = out[1].id;
  out = tracker.update({make_det(2.0, 0.0, 0.33)}, 0.6);
  ASSERT_EQ(out.size(), 2U);
  EXPECT_EQ(out[0].tracking_state, TrackingState::COASTED);
  EXPECT_EQ(out[1].tracking_state, TrackingState::COASTED);
  out = tracker.update({make_det(2.19, 0.0, 0.12), make_det(1.81, 0.0, 0.12)}, 0.7);
  ASSERT_EQ(out.size(), 2U);
  EXPECT_EQ(out[0].id, left_id);
  EXPECT_EQ(out[1].id, right_id);
  EXPECT_EQ(out[0].tracking_state, TrackingState::CONFIRMED);
  EXPECT_EQ(out[1].tracking_state, TrackingState::CONFIRMED);
  EXPECT_LT(out[0].x, out[1].x);
}

TEST(ObjectTrackerTest, RejectsDuplicateStampAndDropsTracksAfterGap)
{
  ObjectTracker tracker;
  const auto begin = tracker.update({make_det(2.0, 0.0)}, 1.0);
  ASSERT_EQ(begin.size(), 1U);
  EXPECT_TRUE(tracker.update({make_det(2.05, 0.0)}, 1.0).empty());
  const auto after = tracker.update({make_det(2.0, 0.0)}, 1.6);
  ASSERT_EQ(after.size(), 1U);
  EXPECT_EQ(after[0].hits, 1U);
  EXPECT_NE(after[0].id, begin[0].id);
}

TEST(ObjectTrackerTest, WithdrawsDynamicLabelWhenOnlyOscillationRemains)
{
  ObjectTracker tracker;
  std::vector<TrackedObjectState> out;
  for (int k = 0; k < 15; ++k) {
    out = tracker.update({make_det(2.0 + k * 0.04, 0.0)}, k * 0.1);
  }
  ASSERT_EQ(out.size(), 1U);
  ASSERT_EQ(out[0].motion_state, MotionState::DYNAMIC);
  const auto id = out[0].id;
  for (int k = 15; k < 35; ++k) {
    out = tracker.update({make_det(2.56 + (k % 2 == 0 ? 0.08 : -0.08), 0.0)}, k * 0.1);
    ASSERT_EQ(out.size(), 1U);
    EXPECT_EQ(out[0].id, id);
  }
  EXPECT_EQ(out[0].motion_state, MotionState::UNKNOWN);
}

}  // namespace
