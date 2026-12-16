#pragma once

#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

#include "dynamuhsim_perception/types.hpp"

namespace dynamuhsim_perception
{

struct ObjectTrackerConfig
{
  double process_noise_accel_mps2{2.0};
  double init_pos_std_m{0.15};
  double init_vel_std_mps{1.2};

  double chi2_gate{18.42};  // ~4.3 sigma gate so sharp fast human turns are not dropped
  double max_association_dist_m{0.70};
  double max_radius_diff_m{0.45};

  std::uint32_t confirm_hits{3};
  std::uint32_t max_missed_tentative{1};
  std::uint32_t max_missed_static{3};
  std::uint32_t max_missed_confirmed{10};

  std::uint32_t min_age_for_classification{3};
  std::size_t displacement_window_frames{10};
  double dynamic_speed_enter_mps{0.14};
  double dynamic_speed_exit_mps{0.07};
  double velocity_chi2_threshold{2.5};
  double min_dynamic_displacement_m{0.10};
  double static_position_tolerance_m{0.06};
  double max_unverified_motion_s{0.55};
  std::uint32_t dynamic_confirm_frames{2};
  std::uint32_t static_confirm_frames{6};
  std::uint32_t static_recover_frames{6};

  double radius_ema_alpha{0.35};
  double default_dt_s{0.10};
  double max_dt_s{0.50};
};

/**
 * @brief Multi-object tracker using Constant Velocity Kalman Filter, Mahalanobis gating,
 *        Hungarian assignment, and temporal-consistency motion classification in odom.
 */
class ObjectTracker
{
public:
  explicit ObjectTracker(const ObjectTrackerConfig & config = ObjectTrackerConfig{});

  void set_config(const ObjectTrackerConfig & config);
  const ObjectTrackerConfig & config() const { return config_; }

  std::vector<TrackedObjectState> update(
    const std::vector<ClusterDetection> & detections,
    double timestamp_s);

  void reset();
  std::size_t track_count() const { return tracks_.size(); }

private:
  struct Track
  {
    std::uint32_t id{0};
    TrackingState tracking_state{TrackingState::TENTATIVE};
    MotionState motion_state{MotionState::UNKNOWN};

    // State [x, y, vx, vy] and row-major 4x4 covariance.
    double x{0.0};
    double y{0.0};
    double vx{0.0};
    double vy{0.0};
    std::array<double, 16> P{};

    double radius{0.15};
    double confidence{0.0};
    std::uint32_t age{0};
    std::uint32_t hits{0};
    std::uint32_t hit_streak{0};
    std::uint32_t missed{0};
    std::uint32_t dyn_streak{0};
    std::uint32_t static_streak{0};
    double last_motion_evidence_s{0.0};
    double static_x{0.0};
    double static_y{0.0};
    struct Observation
    {
      double x;
      double y;
      double stamp;
    };
    std::deque<Observation> observations;
  };

  void predict_track(Track & track, double dt) const;
  bool mahalanobis_sq(
    const Track & track,
    const ClusterDetection & det,
    double & out_d2) const;
  void update_track(Track & track, const ClusterDetection & det, double timestamp_s);
  void classify_track(Track & track) const;
  Track create_track(const ClusterDetection & det, double timestamp_s);

  ObjectTrackerConfig config_;
  std::vector<Track> tracks_;
  std::uint32_t next_id_{1U};
  bool has_timestamp_{false};
  double last_timestamp_s_{0.0};
};

}  // namespace dynamuhsim_perception
