#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

#include "dynamuhsim_perception/types.hpp"

namespace dynamuhsim_perception
{

enum class SemanticClass : std::uint8_t
{
  UNKNOWN = 0,
  PERSON = 1,
};

inline constexpr std::uint8_t kSourceLidar = 1U << 0;
inline constexpr std::uint8_t kSourceRgbd = 1U << 1;

struct LidarTrackObservation
{
  std::uint32_t lidar_id{0};
  TrackingState tracking_state{TrackingState::TENTATIVE};
  MotionState motion_state{MotionState::UNKNOWN};
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.18};
  double confidence{0.5};
  std::array<double, 16> covariance{};
  std::uint32_t age{1};
  std::uint32_t hits{1};
  std::uint32_t missed{0};
};

struct CameraHumanObservation
{
  std::uint32_t class_id{0};
  std::string class_name{"person"};
  double confidence{0.0};
  double x{0.0};
  double y{0.0};
  double depth_m{0.0};
  std::uint32_t valid_depth_samples{0};
  bool has_odom_pose{false};
};

struct CameraFov2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double horizontal_fov_rad{1.15};
  double min_range_m{0.25};
  double max_range_m{8.0};

  bool contains(double px, double py, double angular_margin_rad = 0.05) const;
};

struct FusedObjectState
{
  std::uint32_t id{0};
  SemanticClass class_id{SemanticClass::UNKNOWN};
  std::string class_name{"unknown"};
  TrackingState tracking_state{TrackingState::TENTATIVE};
  MotionState motion_state{MotionState::UNKNOWN};
  std::uint8_t source_mask{0U};

  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.20};
  double confidence{0.0};
  double semantic_confidence{0.0};
  std::array<double, 16> covariance{};

  bool has_lidar_stamp{false};
  bool has_camera_stamp{false};
  double last_lidar_stamp_s{0.0};
  double last_camera_stamp_s{0.0};

  std::uint32_t age{0};
  std::uint32_t lidar_hits{0};
  std::uint32_t camera_hits{0};
  std::uint32_t missed{0};
};

struct SensorFusionConfig
{
  // E09.4A Temporal alignment & filter noise.
  double process_noise_accel_mps2{2.0};
  double init_pos_std_m{0.18};
  double init_vel_std_mps{1.2};
  double default_dt_s{0.10};
  double max_dt_s{1.50};
  double max_out_of_order_s{0.20};

  // Measurement uncertainty models.
  double lidar_pos_std_floor_m{0.05};
  double camera_lateral_std_base_m{0.03};
  double camera_lateral_std_per_m{0.015};
  double camera_depth_std_base_m{0.03};
  double camera_depth_std_quad_coeff{0.012};
  double camera_min_depth_m{0.25};
  double camera_max_depth_m{8.0};

  // E09.4B Cross-sensor & track association gates.
  double lidar_chi2_gate{18.42};
  double lidar_max_assoc_dist_m{0.80};
  double camera_chi2_gate{18.42};
  double camera_max_assoc_dist_m{0.85};
  double person_match_bonus{1.5};

  // E09.4C Many-to-one association for split LiDAR leg clusters.
  bool enable_many_to_one{true};
  double person_merge_radius_m{0.58};
  double max_person_span_m{0.75};
  double min_person_radius_m{0.22};
  double max_person_radius_m{0.42};
  double default_person_radius_m{0.28};

  // E09.4D Semantic enrichment & decay.
  double semantic_ema_alpha{0.35};
  double semantic_confirm_threshold{0.45};
  double semantic_demote_threshold{0.25};
  double camera_fov_decay_grace_s{1.20};
  double camera_fov_decay_rate_per_s{0.28};
  double camera_out_fov_decay_rate_per_s{0.02};

  // E09.4E Unified track lifecycle & motion classification.
  std::uint32_t confirm_hits{3};
  std::uint32_t camera_confirm_hits{2};
  double source_active_timeout_s{0.45};
  double coasted_after_s{0.25};
  double max_missed_tentative_s{0.40};
  double max_missed_static_s{0.65};
  double max_missed_confirmed_s{1.20};

  std::size_t displacement_window_frames{10};
  double dynamic_speed_enter_mps{0.14};
  double dynamic_speed_exit_mps{0.07};
  double min_dynamic_displacement_m{0.12};
  double static_position_tolerance_m{0.07};
};

/**
 * @brief E09.4 Unified Multi-Sensor Semantic + Geometric Object Fusion.
 *
 * Fuses E09.1-E09.2 LiDAR tracks and E09.3 RGB-D human detections into one
 * consistent set of tracked objects in the odom frame.
 */
class SensorFusion
{
public:
  explicit SensorFusion(const SensorFusionConfig & config = SensorFusionConfig{});

  void set_config(const SensorFusionConfig & config);
  const SensorFusionConfig & config() const { return config_; }

  void reset();

  /// Advance track predictions to timestamp_s and prune expired tracks.
  std::vector<FusedObjectState> step_to(double timestamp_s);

  /// Ingest E09.1-E09.2 LiDAR tracks (in odom) at timestamp_s.
  std::vector<FusedObjectState> ingest_lidar(
    const std::vector<LidarTrackObservation> & observations,
    double timestamp_s);

  /// Ingest E09.3 RGB-D human detections (with position_odom) at timestamp_s.
  std::vector<FusedObjectState> ingest_camera(
    const std::vector<CameraHumanObservation> & detections,
    double timestamp_s,
    const std::optional<CameraFov2D> & camera_fov = std::nullopt);

  std::vector<FusedObjectState> fused_objects() const;
  std::size_t track_count() const { return tracks_.size(); }
  bool has_time() const { return has_time_; }
  double current_time_s() const { return current_time_s_; }

private:
  struct ObservationSample
  {
    double x{0.0};
    double y{0.0};
    double stamp{0.0};
  };

  struct FusedTrack
  {
    std::uint32_t id{0};
    SemanticClass class_id{SemanticClass::UNKNOWN};
    TrackingState tracking_state{TrackingState::TENTATIVE};
    MotionState motion_state{MotionState::UNKNOWN};

    double x{0.0};
    double y{0.0};
    double vx{0.0};
    double vy{0.0};
    std::array<double, 16> P{};

    double radius{0.20};
    double confidence{0.3};
    double semantic_confidence{0.0};

    bool has_lidar_stamp{false};
    bool has_camera_stamp{false};
    double last_lidar_stamp_s{0.0};
    double last_camera_stamp_s{0.0};
    double last_update_stamp_s{0.0};

    std::uint32_t age{1};
    std::uint32_t lidar_hits{0};
    std::uint32_t camera_hits{0};
    std::uint32_t missed{0};

    MotionState lidar_motion_hint{MotionState::UNKNOWN};
    std::uint32_t lidar_hint_hits{0};
    std::unordered_set<std::uint32_t> lidar_ids;
    std::deque<ObservationSample> observations;
  };

  void advance_to(double timestamp_s);
  void predict_track(FusedTrack & track, double dt) const;
  void predict_pose_cov(
    const FusedTrack & track,
    double dt,
    double & out_x,
    double & out_y,
    std::array<double, 16> & out_P) const;

  void kalman_update_2d(
    FusedTrack & track,
    double zx,
    double zy,
    double r00,
    double r01,
    double r11,
    double innovation_dt_s = 0.0) const;

  bool compute_mahalanobis_sq(
    double tx,
    double ty,
    const std::array<double, 16> & P,
    double zx,
    double zy,
    double r00,
    double r01,
    double r11,
    double max_dist_m,
    double chi2_gate,
    double & out_d2) const;

  void compute_camera_covariance(
    const CameraHumanObservation & det,
    const std::optional<CameraFov2D> & camera_fov,
    double & out_r00,
    double & out_r01,
    double & out_r11) const;

  void compute_lidar_covariance(
    const LidarTrackObservation & obs,
    double & out_r00,
    double & out_r01,
    double & out_r11) const;

  void update_motion_and_confidence(FusedTrack & track);
  void maintain_lifecycle(double timestamp_s, const std::optional<CameraFov2D> & camera_fov);
  void merge_absorbed_track(FusedTrack & primary, const FusedTrack & absorbed, double timestamp_s);

  SensorFusionConfig config_;
  std::vector<FusedTrack> tracks_;
  std::uint32_t next_id_{1U};
  bool has_time_{false};
  double current_time_s_{0.0};
};

}  // namespace dynamuhsim_perception
