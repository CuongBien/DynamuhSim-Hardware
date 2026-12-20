#include "dynamuhsim_perception/sensor_fusion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "dynamuhsim_perception/hungarian.hpp"

namespace dynamuhsim_perception
{
namespace
{

inline double & mat4(std::array<double, 16> & m, std::size_t r, std::size_t c)
{
  return m[r * 4U + c];
}

inline double mat4_c(const std::array<double, 16> & m, std::size_t r, std::size_t c)
{
  return m[r * 4U + c];
}

double wrap_angle_rad(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

bool invert_2x2(
  double a00,
  double a01,
  double a11,
  double & inv00,
  double & inv01,
  double & inv11)
{
  const double det = a00 * a11 - a01 * a01;
  if (!std::isfinite(det) || det <= 1e-12) {
    return false;
  }
  inv00 = a11 / det;
  inv01 = -a01 / det;
  inv11 = a00 / det;
  return true;
}

}  // namespace

bool CameraFov2D::contains(double px, double py, double angular_margin_rad) const
{
  const double dx = px - x;
  const double dy = py - y;
  const double range = std::hypot(dx, dy);
  if (!std::isfinite(range) || range < min_range_m || range > max_range_m) {
    return false;
  }
  const double bearing = std::atan2(dy, dx);
  const double half_fov = std::max(0.05, 0.5 * horizontal_fov_rad - angular_margin_rad);
  return std::abs(wrap_angle_rad(bearing - yaw)) <= half_fov;
}

SensorFusion::SensorFusion(const SensorFusionConfig & config)
: config_(config)
{
}

void SensorFusion::set_config(const SensorFusionConfig & config)
{
  config_ = config;
}

void SensorFusion::reset()
{
  tracks_.clear();
  next_id_ = 1U;
  has_time_ = false;
  current_time_s_ = 0.0;
}

void SensorFusion::predict_pose_cov(
  const FusedTrack & track,
  double dt,
  double & out_x,
  double & out_y,
  std::array<double, 16> & out_P) const
{
  out_x = track.x + track.vx * dt;
  out_y = track.y + track.vy * dt;

  std::array<double, 16> fp{};
  for (std::size_t c = 0; c < 4U; ++c) {
    fp[0U * 4U + c] = mat4_c(track.P, 0U, c) + dt * mat4_c(track.P, 2U, c);
    fp[1U * 4U + c] = mat4_c(track.P, 1U, c) + dt * mat4_c(track.P, 3U, c);
    fp[2U * 4U + c] = mat4_c(track.P, 2U, c);
    fp[3U * 4U + c] = mat4_c(track.P, 3U, c);
  }

  out_P.fill(0.0);
  for (std::size_t r = 0; r < 4U; ++r) {
    out_P[r * 4U + 0U] = fp[r * 4U + 0U] + dt * fp[r * 4U + 2U];
    out_P[r * 4U + 1U] = fp[r * 4U + 1U] + dt * fp[r * 4U + 3U];
    out_P[r * 4U + 2U] = fp[r * 4U + 2U];
    out_P[r * 4U + 3U] = fp[r * 4U + 3U];
  }

  const double abs_dt = std::abs(dt);
  const double sigma_a2 = config_.process_noise_accel_mps2 * config_.process_noise_accel_mps2;
  const double dt2 = abs_dt * abs_dt;
  const double dt3 = dt2 * abs_dt;
  const double dt4 = dt2 * dt2;
  const double q_pp = 0.25 * dt4 * sigma_a2;
  const double q_pv = 0.5 * dt3 * sigma_a2;
  const double q_vv = dt2 * sigma_a2;

  mat4(out_P, 0U, 0U) += q_pp;
  mat4(out_P, 1U, 1U) += q_pp;
  if (dt >= 0.0) {
    mat4(out_P, 0U, 2U) += q_pv;
    mat4(out_P, 2U, 0U) += q_pv;
    mat4(out_P, 1U, 3U) += q_pv;
    mat4(out_P, 3U, 1U) += q_pv;
  }
  mat4(out_P, 2U, 2U) += q_vv;
  mat4(out_P, 3U, 3U) += q_vv;
}

void SensorFusion::predict_track(FusedTrack & track, double dt) const
{
  std::array<double, 16> next_P{};
  double nx = track.x;
  double ny = track.y;
  predict_pose_cov(track, dt, nx, ny, next_P);
  track.x = nx;
  track.y = ny;
  track.P = next_P;
}

void SensorFusion::advance_to(double timestamp_s)
{
  if (!has_time_) {
    has_time_ = true;
    current_time_s_ = timestamp_s;
    return;
  }
  const double dt = timestamp_s - current_time_s_;
  if (dt <= 0.0) {
    return;
  }
  if (dt > config_.max_dt_s) {
    tracks_.clear();
    current_time_s_ = timestamp_s;
    return;
  }
  for (auto & track : tracks_) {
    predict_track(track, dt);
    track.age += 1U;
  }
  current_time_s_ = timestamp_s;
}

void SensorFusion::kalman_update_2d(
  FusedTrack & track,
  double zx,
  double zy,
  double r00,
  double r01,
  double r11,
  double innovation_dt_s) const
{
  double pred_x = track.x;
  double pred_y = track.y;
  if (innovation_dt_s < 0.0) {
    pred_x += track.vx * innovation_dt_s;
    pred_y += track.vy * innovation_dt_s;
    const double lag_var =
      0.5 * innovation_dt_s * innovation_dt_s *
      config_.process_noise_accel_mps2 * config_.process_noise_accel_mps2;
    r00 += lag_var;
    r11 += lag_var;
  }

  const double y0 = zx - pred_x;
  const double y1 = zy - pred_y;

  const double s00 = mat4_c(track.P, 0U, 0U) + r00;
  const double s01 = mat4_c(track.P, 0U, 1U) + r01;
  const double s11 = mat4_c(track.P, 1U, 1U) + r11;
  double inv00 = 0.0;
  double inv01 = 0.0;
  double inv11 = 0.0;
  if (!invert_2x2(s00, s01, s11, inv00, inv01, inv11)) {
    return;
  }

  double K[4][2]{};
  for (std::size_t r = 0; r < 4U; ++r) {
    const double p_r0 = mat4_c(track.P, r, 0U);
    const double p_r1 = mat4_c(track.P, r, 1U);
    K[r][0] = p_r0 * inv00 + p_r1 * inv01;
    K[r][1] = p_r0 * inv01 + p_r1 * inv11;
  }

  track.x += K[0][0] * y0 + K[0][1] * y1;
  track.y += K[1][0] * y0 + K[1][1] * y1;
  track.vx += K[2][0] * y0 + K[2][1] * y1;
  track.vy += K[3][0] * y0 + K[3][1] * y1;

  // Joseph stabilized covariance update: (I - KH) P (I - KH)^T + K R K^T.
  double A[4][4]{};
  for (std::size_t r = 0; r < 4U; ++r) {
    for (std::size_t c = 0; c < 4U; ++c) {
      A[r][c] = (r == c ? 1.0 : 0.0);
    }
    A[r][0] -= K[r][0];
    A[r][1] -= K[r][1];
  }

  double AP[4][4]{};
  for (std::size_t r = 0; r < 4U; ++r) {
    for (std::size_t c = 0; c < 4U; ++c) {
      double acc = 0.0;
      for (std::size_t k = 0; k < 4U; ++k) {
        acc += A[r][k] * mat4_c(track.P, k, c);
      }
      AP[r][c] = acc;
    }
  }

  std::array<double, 16> new_p{};
  for (std::size_t r = 0; r < 4U; ++r) {
    for (std::size_t c = 0; c < 4U; ++c) {
      double acc = 0.0;
      for (std::size_t k = 0; k < 4U; ++k) {
        acc += AP[r][k] * A[c][k];
      }
      acc += K[r][0] * (r00 * K[c][0] + r01 * K[c][1]) +
             K[r][1] * (r01 * K[c][0] + r11 * K[c][1]);
      new_p[r * 4U + c] = acc;
    }
  }

  for (std::size_t r = 0; r < 4U; ++r) {
    new_p[r * 4U + r] = std::max(1e-6, new_p[r * 4U + r]);
    for (std::size_t c = r + 1U; c < 4U; ++c) {
      const double sym = 0.5 * (new_p[r * 4U + c] + new_p[c * 4U + r]);
      new_p[r * 4U + c] = sym;
      new_p[c * 4U + r] = sym;
    }
  }
  track.P = new_p;
}

bool SensorFusion::compute_mahalanobis_sq(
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
  double & out_d2) const
{
  const double dx = zx - tx;
  const double dy = zy - ty;
  if (!std::isfinite(dx) || !std::isfinite(dy) || std::hypot(dx, dy) > max_dist_m) {
    return false;
  }

  const double s00 = mat4_c(P, 0U, 0U) + r00;
  const double s01 = mat4_c(P, 0U, 1U) + r01;
  const double s11 = mat4_c(P, 1U, 1U) + r11;
  double inv00 = 0.0;
  double inv01 = 0.0;
  double inv11 = 0.0;
  if (!invert_2x2(s00, s01, s11, inv00, inv01, inv11)) {
    return false;
  }

  const double d2 = dx * (inv00 * dx + inv01 * dy) + dy * (inv01 * dx + inv11 * dy);
  if (!std::isfinite(d2) || d2 > chi2_gate) {
    return false;
  }
  out_d2 = d2;
  return true;
}

void SensorFusion::compute_lidar_covariance(
  const LidarTrackObservation & obs,
  double & out_r00,
  double & out_r01,
  double & out_r11) const
{
  const double floor_var = config_.lidar_pos_std_floor_m * config_.lidar_pos_std_floor_m;
  double c00 = obs.covariance[0];
  double c01 = obs.covariance[1];
  double c11 = obs.covariance[5];
  if (!std::isfinite(c00) || c00 <= 0.0 || !std::isfinite(c11) || c11 <= 0.0) {
    c00 = floor_var * 2.0;
    c01 = 0.0;
    c11 = floor_var * 2.0;
  }
  c00 = std::max(floor_var, c00);
  c11 = std::max(floor_var, c11);
  if (!std::isfinite(c01)) {
    c01 = 0.0;
  }
  // Ensure SPD covariance.
  const double max_off = 0.90 * std::sqrt(c00 * c11);
  c01 = std::clamp(c01, -max_off, max_off);

  out_r00 = c00;
  out_r01 = c01;
  out_r11 = c11;
}

void SensorFusion::compute_camera_covariance(
  const CameraHumanObservation & det,
  const std::optional<CameraFov2D> & camera_fov,
  double & out_r00,
  double & out_r01,
  double & out_r11) const
{
  const double depth = std::clamp(det.depth_m, config_.camera_min_depth_m, config_.camera_max_depth_m);
  const double sigma_lat =
    config_.camera_lateral_std_base_m + config_.camera_lateral_std_per_m * depth;
  const double sigma_depth =
    config_.camera_depth_std_base_m + config_.camera_depth_std_quad_coeff * depth * depth;

  const double conf = std::clamp(det.confidence, 0.25, 1.0);
  const double sample_factor =
    det.valid_depth_samples >= 40U ? 1.0 :
    std::clamp(40.0 / static_cast<double>(std::max<std::uint32_t>(10U, det.valid_depth_samples)), 1.0, 2.5);
  const double scale_var = sample_factor / conf;

  const double var_lat = sigma_lat * sigma_lat * scale_var;
  const double var_depth = sigma_depth * sigma_depth * scale_var;

  double theta = 0.0;
  if (camera_fov) {
    theta = std::atan2(det.y - camera_fov->y, det.x - camera_fov->x);
  } else {
    theta = std::atan2(det.y, det.x);
  }
  const double ct = std::cos(theta);
  const double st = std::sin(theta);

  // Rotate diag(var_depth, var_lat) from camera ray frame into odom XY.
  out_r00 = ct * ct * var_depth + st * st * var_lat;
  out_r01 = ct * st * (var_depth - var_lat);
  out_r11 = st * st * var_depth + ct * ct * var_lat;
}

void SensorFusion::merge_absorbed_track(
  FusedTrack & primary,
  const FusedTrack & absorbed,
  double timestamp_s)
{
  for (std::uint32_t lid : absorbed.lidar_ids) {
    primary.lidar_ids.insert(lid);
  }
  const double inv_p = 1.0 / std::max(1e-4, mat4_c(primary.P, 0U, 0U) + mat4_c(primary.P, 1U, 1U));
  const double inv_a = 1.0 / std::max(1e-4, mat4_c(absorbed.P, 0U, 0U) + mat4_c(absorbed.P, 1U, 1U));
  const double w_p = inv_p / (inv_p + inv_a);
  const double w_a = inv_a / (inv_p + inv_a);

  const double sep = std::hypot(primary.x - absorbed.x, primary.y - absorbed.y);
  primary.x = w_p * primary.x + w_a * absorbed.x;
  primary.y = w_p * primary.y + w_a * absorbed.y;
  primary.vx = w_p * primary.vx + w_a * absorbed.vx;
  primary.vy = w_p * primary.vy + w_a * absorbed.vy;
  primary.radius = std::clamp(
    std::max({primary.radius, absorbed.radius, 0.5 * sep + 0.10}),
    config_.min_person_radius_m,
    config_.max_person_radius_m);

  if (absorbed.has_lidar_stamp) {
    if (!primary.has_lidar_stamp || absorbed.last_lidar_stamp_s > primary.last_lidar_stamp_s) {
      primary.last_lidar_stamp_s = absorbed.last_lidar_stamp_s;
    }
    primary.has_lidar_stamp = true;
  }
  primary.lidar_hits = std::max(primary.lidar_hits, absorbed.lidar_hits);
  primary.age = std::max(primary.age, absorbed.age);
  primary.last_update_stamp_s = std::max(primary.last_update_stamp_s, timestamp_s);
}

void SensorFusion::update_motion_and_confidence(FusedTrack & track)
{
  const double speed = std::hypot(track.vx, track.vy);
  const std::uint32_t total_hits = track.lidar_hits + track.camera_hits;

  // Bootstrap from mature LiDAR tracker hint if unified history is still short,
  // otherwise classify from unified trajectory + velocity.
  if (track.observations.size() >= 3U) {
    const auto & first = track.observations.front();
    const auto & last = track.observations.back();
    const double disp = std::hypot(last.x - first.x, last.y - first.y);
    const double span = last.stamp - first.stamp;
    double max_excursion = 0.0;
    for (const auto & s : track.observations) {
      max_excursion = std::max(max_excursion, std::hypot(s.x - first.x, s.y - first.y));
    }
    if (span >= 0.25 && disp >= config_.min_dynamic_displacement_m &&
        disp / span >= config_.dynamic_speed_enter_mps &&
        speed >= config_.dynamic_speed_exit_mps)
    {
      track.motion_state = MotionState::DYNAMIC;
    } else if (span >= 0.35 && speed <= config_.dynamic_speed_exit_mps &&
               max_excursion <= config_.static_position_tolerance_m)
    {
      track.motion_state = MotionState::STATIC;
    } else if (track.lidar_hint_hits >= 3U && track.lidar_motion_hint != MotionState::UNKNOWN &&
               total_hits < 6U)
    {
      track.motion_state = track.lidar_motion_hint;
    } else if (track.motion_state == MotionState::DYNAMIC &&
               speed < 0.5 * config_.dynamic_speed_exit_mps)
    {
      track.motion_state = MotionState::UNKNOWN;
    }
  } else if (track.lidar_hint_hits >= 3U && track.lidar_motion_hint != MotionState::UNKNOWN) {
    track.motion_state = track.lidar_motion_hint;
  }

  const double maturity = std::min(1.0, static_cast<double>(total_hits) / 6.0);
  const double dual_bonus =
    (track.has_lidar_stamp && track.has_camera_stamp &&
     std::abs(track.last_lidar_stamp_s - track.last_camera_stamp_s) <= config_.source_active_timeout_s)
      ? 0.12
      : 0.0;
  const double miss_penalty = std::max(0.2, 1.0 - 0.12 * static_cast<double>(track.missed));
  track.confidence = std::clamp((0.40 + 0.55 * maturity + dual_bonus) * miss_penalty, 0.05, 0.99);
}

void SensorFusion::maintain_lifecycle(
  double timestamp_s,
  const std::optional<CameraFov2D> & camera_fov)
{
  std::vector<FusedTrack> alive;
  alive.reserve(tracks_.size());

  for (auto & track : tracks_) {
    const double unobserved_s = std::max(0.0, timestamp_s - track.last_update_stamp_s);
    const bool lidar_fresh =
      track.has_lidar_stamp && (timestamp_s - track.last_lidar_stamp_s) <= config_.source_active_timeout_s;
    const bool cam_fresh =
      track.has_camera_stamp && (timestamp_s - track.last_camera_stamp_s) <= config_.source_active_timeout_s;

    if (!lidar_fresh && !cam_fresh && unobserved_s > config_.coasted_after_s) {
      if (track.tracking_state == TrackingState::CONFIRMED) {
        track.tracking_state = TrackingState::COASTED;
      }
      track.missed += 1U;
    }

    // Decay semantic confidence if object is inside camera FOV without camera confirmation,
    // or very slowly if outside camera FOV (so leaving camera FOV keeps human identity).
    if (track.class_id == SemanticClass::PERSON && track.has_camera_stamp) {
      const double since_cam_s = std::max(0.0, timestamp_s - track.last_camera_stamp_s);
      if (since_cam_s > config_.camera_fov_decay_grace_s) {
        const bool in_fov = camera_fov ? camera_fov->contains(track.x, track.y) : false;
        double rate = in_fov ?
          config_.camera_fov_decay_rate_per_s :
          config_.camera_out_fov_decay_rate_per_s;
        if (!in_fov && track.motion_state == MotionState::STATIC) {
          rate = std::max(rate, 0.06);
        }
        const double dt_decay = std::min(0.25, since_cam_s - config_.camera_fov_decay_grace_s);
        // Only apply gentle proportional decay per maintenance step when no fresh camera hit.
        if (!cam_fresh) {
          track.semantic_confidence = std::max(
            0.0, track.semantic_confidence - rate * std::min(0.15, std::max(0.02, dt_decay * 0.15)));
          if (track.semantic_confidence < config_.semantic_demote_threshold) {
            track.class_id = SemanticClass::UNKNOWN;
          }
        }
      }
    }

    double max_unobserved = config_.max_missed_confirmed_s;
    if (track.tracking_state == TrackingState::TENTATIVE) {
      max_unobserved = config_.max_missed_tentative_s;
    } else if (track.motion_state == MotionState::STATIC) {
      max_unobserved = config_.max_missed_static_s;
    }

    if (unobserved_s <= max_unobserved) {
      update_motion_and_confidence(track);
      alive.push_back(std::move(track));
    }
  }

  tracks_ = std::move(alive);
}

std::vector<FusedObjectState> SensorFusion::step_to(double timestamp_s)
{
  if (!std::isfinite(timestamp_s)) {
    return fused_objects();
  }
  advance_to(timestamp_s);
  maintain_lifecycle(current_time_s_, std::nullopt);
  return fused_objects();
}

std::vector<FusedObjectState> SensorFusion::ingest_lidar(
  const std::vector<LidarTrackObservation> & observations,
  double timestamp_s)
{
  if (!std::isfinite(timestamp_s)) {
    return fused_objects();
  }
  if (has_time_ && (current_time_s_ - timestamp_s) > config_.max_out_of_order_s) {
    return fused_objects();
  }

  const double eval_dt = has_time_ && timestamp_s < current_time_s_ ?
    (timestamp_s - current_time_s_) : 0.0;
  advance_to(timestamp_s);

  // Only consume live LiDAR tracks (missed == 0); coasted LiDAR predictions should not
  // masquerade as fresh sensor measurements inside fusion.
  std::vector<const LidarTrackObservation *> valid_obs;
  valid_obs.reserve(observations.size());
  for (const auto & obs : observations) {
    if (obs.missed == 0U && std::isfinite(obs.x) && std::isfinite(obs.y)) {
      valid_obs.push_back(&obs);
    }
  }

  const std::size_t n_obs = valid_obs.size();
  const std::size_t n_tracks = tracks_.size();
  std::vector<bool> obs_assigned(n_obs, false);
  std::vector<bool> track_updated(n_tracks, false);

  // Phase 1: Match incoming LiDAR tracks via persistent lidar_id mapping,
  // grouping multiple leg LiDAR IDs absorbed into one unified PERSON track.
  for (std::size_t ti = 0; ti < n_tracks; ++ti) {
    auto & track = tracks_[ti];
    if (track.lidar_ids.empty()) {
      continue;
    }

    std::vector<std::size_t> matched_indices;
    for (std::size_t oi = 0; oi < n_obs; ++oi) {
      if (obs_assigned[oi]) {
        continue;
      }
      const auto * obs = valid_obs[oi];
      if (track.lidar_ids.count(obs->lidar_id) == 0U) {
        continue;
      }
      double px = track.x;
      double py = track.y;
      if (eval_dt < 0.0) {
        px += track.vx * eval_dt;
        py += track.vy * eval_dt;
      }
      if (std::hypot(obs->x - px, obs->y - py) <= config_.lidar_max_assoc_dist_m * 1.35) {
        matched_indices.push_back(oi);
      }
    }

    if (matched_indices.empty()) {
      continue;
    }

    // Keep only observations consistent with max_person_span_m if grouped.
    std::vector<std::size_t> accepted;
    accepted.push_back(matched_indices.front());
    const auto * anchor_obs = valid_obs[matched_indices.front()];
    for (std::size_t k = 1U; k < matched_indices.size(); ++k) {
      const auto * cand = valid_obs[matched_indices[k]];
      if (track.class_id == SemanticClass::PERSON &&
          std::hypot(cand->x - anchor_obs->x, cand->y - anchor_obs->y) <= config_.max_person_span_m)
      {
        accepted.push_back(matched_indices[k]);
      }
    }

    // Precision-weighted merge of accepted LiDAR observations for this track.
    double sum_wx = 0.0;
    double sum_wy = 0.0;
    double sum_w = 0.0;
    double r00_acc = 0.0;
    double r01_acc = 0.0;
    double r11_acc = 0.0;
    double max_rad = 0.0;
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    const LidarTrackObservation * best_obs = valid_obs[accepted.front()];

    for (std::size_t oi : accepted) {
      obs_assigned[oi] = true;
      const auto * obs = valid_obs[oi];
      double r00 = 0.0, r01 = 0.0, r11 = 0.0;
      compute_lidar_covariance(*obs, r00, r01, r11);
      const double w = 1.0 / std::max(1e-4, r00 + r11);
      sum_wx += w * obs->x;
      sum_wy += w * obs->y;
      sum_w += w;
      r00_acc += w * r00;
      r01_acc += w * r01;
      r11_acc += w * r11;
      max_rad = std::max(max_rad, obs->radius);
      min_x = std::min(min_x, obs->x);
      max_x = std::max(max_x, obs->x);
      min_y = std::min(min_y, obs->y);
      max_y = std::max(max_y, obs->y);
      if (obs->hits > best_obs->hits) {
        best_obs = obs;
      }
    }

    const double zx = sum_wx / sum_w;
    const double zy = sum_wy / sum_w;
    const double group_scale = 1.0 / static_cast<double>(accepted.size());
    const double r00 = (r00_acc / sum_w) * group_scale;
    const double r01 = (r01_acc / sum_w) * group_scale;
    const double r11 = (r11_acc / sum_w) * group_scale;

    kalman_update_2d(track, zx, zy, r00, r01, r11, eval_dt);
    const double span = std::hypot(max_x - min_x, max_y - min_y);
    const double target_rad = accepted.size() > 1U ?
      std::clamp(std::max(max_rad, 0.5 * span + 0.10),
                 config_.min_person_radius_m, config_.max_person_radius_m) :
      std::clamp(best_obs->radius, 0.10, 0.65);
    track.radius = 0.65 * track.radius + 0.35 * target_rad;

    track.has_lidar_stamp = true;
    track.last_lidar_stamp_s = timestamp_s;
    track.last_update_stamp_s = std::max(track.last_update_stamp_s, timestamp_s);
    track.lidar_hits += 1U;
    track.missed = 0U;
    track.lidar_motion_hint = best_obs->motion_state;
    track.lidar_hint_hits = best_obs->hits;
    if ((track.lidar_hits >= 1U && track.camera_hits >= 1U) ||
        track.lidar_hits + track.camera_hits >= config_.confirm_hits ||
        best_obs->tracking_state == TrackingState::CONFIRMED ||
        track.tracking_state == TrackingState::COASTED)
    {
      track.tracking_state = TrackingState::CONFIRMED;
    }
    track.observations.push_back({zx, zy, timestamp_s});
    while (track.observations.size() > std::max<std::size_t>(5U, config_.displacement_window_frames)) {
      track.observations.pop_front();
    }
    track_updated[ti] = true;
  }

  // Phase 2: Spatial/Mahalanobis Hungarian assignment for remaining tracks & unmatched LiDAR obs
  // (for example camera-only human tracks entering LiDAR range, or LiDAR ID switches).
  std::vector<std::size_t> rem_tracks;
  std::vector<std::size_t> rem_obs;
  for (std::size_t ti = 0; ti < n_tracks; ++ti) {
    if (!track_updated[ti]) {
      rem_tracks.push_back(ti);
    }
  }
  for (std::size_t oi = 0; oi < n_obs; ++oi) {
    if (!obs_assigned[oi]) {
      rem_obs.push_back(oi);
    }
  }

  if (!rem_tracks.empty() && !rem_obs.empty()) {
    const double gate_sentinel = config_.lidar_chi2_gate + 1.0;
    std::vector<std::vector<double>> cost(
      rem_tracks.size(), std::vector<double>(rem_obs.size(), gate_sentinel));

    for (std::size_t r = 0; r < rem_tracks.size(); ++r) {
      const auto & track = tracks_[rem_tracks[r]];
      double px = track.x;
      double py = track.y;
      std::array<double, 16> eval_P = track.P;
      if (eval_dt < 0.0) {
        predict_pose_cov(track, eval_dt, px, py, eval_P);
      }
      for (std::size_t c = 0; c < rem_obs.size(); ++c) {
        const auto * obs = valid_obs[rem_obs[c]];
        double r00 = 0.0, r01 = 0.0, r11 = 0.0;
        compute_lidar_covariance(*obs, r00, r01, r11);
        double d2 = 0.0;
        if (compute_mahalanobis_sq(
              px, py, eval_P, obs->x, obs->y, r00, r01, r11,
              config_.lidar_max_assoc_dist_m, config_.lidar_chi2_gate, d2))
        {
          cost[r][c] = d2;
        }
      }
    }

    const auto match = solve_hungarian_with_gating(cost, gate_sentinel);
    for (std::size_t r = 0; r < rem_tracks.size(); ++r) {
      if (match[r] < 0) {
        continue;
      }
      const std::size_t ti = rem_tracks[r];
      const std::size_t oi = rem_obs[static_cast<std::size_t>(match[r])];
      obs_assigned[oi] = true;
      track_updated[ti] = true;

      auto & track = tracks_[ti];
      const auto * obs = valid_obs[oi];
      double r00 = 0.0, r01 = 0.0, r11 = 0.0;
      compute_lidar_covariance(*obs, r00, r01, r11);
      kalman_update_2d(track, obs->x, obs->y, r00, r01, r11, eval_dt);

      track.lidar_ids.insert(obs->lidar_id);
      track.radius = 0.65 * track.radius + 0.35 * std::clamp(obs->radius, 0.10, 0.65);
      track.has_lidar_stamp = true;
      track.last_lidar_stamp_s = timestamp_s;
      track.last_update_stamp_s = std::max(track.last_update_stamp_s, timestamp_s);
      track.lidar_hits += 1U;
      track.missed = 0U;
      track.lidar_motion_hint = obs->motion_state;
      track.lidar_hint_hits = obs->hits;
      if ((track.lidar_hits >= 1U && track.camera_hits >= 1U) ||
          track.lidar_hits + track.camera_hits >= config_.confirm_hits ||
          obs->tracking_state == TrackingState::CONFIRMED ||
          track.tracking_state == TrackingState::COASTED)
      {
        track.tracking_state = TrackingState::CONFIRMED;
      }
      track.observations.push_back({obs->x, obs->y, timestamp_s});
      while (track.observations.size() > std::max<std::size_t>(5U, config_.displacement_window_frames)) {
        track.observations.pop_front();
      }
    }
  }

  // Phase 2b (E09.4C): Absorb any remaining stray leg cluster near an updated PERSON track,
  // unless it is closer to another PERSON track or exceeds max_person_span_m.
  if (config_.enable_many_to_one) {
    for (std::size_t oi = 0; oi < n_obs; ++oi) {
      if (obs_assigned[oi]) {
        continue;
      }
      const auto * obs = valid_obs[oi];
      int best_ti = -1;
      double best_dist = std::numeric_limits<double>::infinity();
      int second_person_ti = -1;
      double second_dist = std::numeric_limits<double>::infinity();

      for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
        const auto & t = tracks_[ti];
        if (t.class_id != SemanticClass::PERSON) {
          continue;
        }
        const double d = std::hypot(obs->x - t.x, obs->y - t.y);
        if (d < best_dist) {
          second_dist = best_dist;
          second_person_ti = best_ti;
          best_dist = d;
          best_ti = static_cast<int>(ti);
        } else if (d < second_dist) {
          second_dist = d;
          second_person_ti = static_cast<int>(ti);
        }
      }

      if (best_ti >= 0 && best_dist <= config_.person_merge_radius_m &&
          (second_person_ti < 0 || best_dist + 0.12 < second_dist))
      {
        auto & pt = tracks_[static_cast<std::size_t>(best_ti)];
        if (pt.radius + best_dist <= config_.max_person_span_m) {
          obs_assigned[oi] = true;
          pt.lidar_ids.insert(obs->lidar_id);
          double r00 = 0.0, r01 = 0.0, r11 = 0.0;
          compute_lidar_covariance(*obs, r00, r01, r11);
          kalman_update_2d(pt, obs->x, obs->y, r00 * 2.0, r01 * 2.0, r11 * 2.0, eval_dt);
          pt.has_lidar_stamp = true;
          pt.last_lidar_stamp_s = timestamp_s;
          pt.last_update_stamp_s = std::max(pt.last_update_stamp_s, timestamp_s);
          pt.missed = 0U;
        }
      }
    }
  }

  // Phase 3: Unmatched LiDAR observations create geometric tracks (class_id = UNKNOWN).
  for (std::size_t oi = 0; oi < n_obs; ++oi) {
    if (obs_assigned[oi]) {
      continue;
    }
    const auto * obs = valid_obs[oi];
    FusedTrack track;
    track.id = next_id_++;
    track.class_id = SemanticClass::UNKNOWN;
    track.tracking_state =
      (obs->tracking_state == TrackingState::CONFIRMED || config_.confirm_hits <= 1U)
        ? TrackingState::CONFIRMED
        : TrackingState::TENTATIVE;
    track.motion_state =
      obs->tracking_state == TrackingState::CONFIRMED ? obs->motion_state : MotionState::UNKNOWN;
    track.x = obs->x;
    track.y = obs->y;
    track.vx = obs->vx;
    track.vy = obs->vy;
    track.radius = std::clamp(obs->radius, 0.10, 0.65);

    double r00 = 0.0, r01 = 0.0, r11 = 0.0;
    compute_lidar_covariance(*obs, r00, r01, r11);
    const double p_pos = config_.init_pos_std_m * config_.init_pos_std_m;
    const double p_vel = config_.init_vel_std_mps * config_.init_vel_std_mps;
    track.P.fill(0.0);
    mat4(track.P, 0U, 0U) = std::max(p_pos, r00);
    mat4(track.P, 0U, 1U) = r01;
    mat4(track.P, 1U, 0U) = r01;
    mat4(track.P, 1U, 1U) = std::max(p_pos, r11);
    mat4(track.P, 2U, 2U) =
      (obs->tracking_state == TrackingState::CONFIRMED && obs->covariance[10] > 0.0)
        ? obs->covariance[10]
        : p_vel;
    mat4(track.P, 3U, 3U) =
      (obs->tracking_state == TrackingState::CONFIRMED && obs->covariance[15] > 0.0)
        ? obs->covariance[15]
        : p_vel;

    track.has_lidar_stamp = true;
    track.last_lidar_stamp_s = timestamp_s;
    track.last_update_stamp_s = timestamp_s;
    track.age = std::max<std::uint32_t>(1U, obs->age);
    track.lidar_hits = std::max<std::uint32_t>(1U, obs->hits);
    track.lidar_motion_hint = obs->motion_state;
    track.lidar_hint_hits = obs->hits;
    track.lidar_ids.insert(obs->lidar_id);
    track.observations.push_back({obs->x, obs->y, timestamp_s});
    update_motion_and_confidence(track);
    tracks_.push_back(std::move(track));
  }

  maintain_lifecycle(current_time_s_, std::nullopt);
  return fused_objects();
}

std::vector<FusedObjectState> SensorFusion::ingest_camera(
  const std::vector<CameraHumanObservation> & detections,
  double timestamp_s,
  const std::optional<CameraFov2D> & camera_fov)
{
  if (!std::isfinite(timestamp_s)) {
    return fused_objects();
  }
  if (has_time_ && (current_time_s_ - timestamp_s) > config_.max_out_of_order_s) {
    return fused_objects();
  }

  const double eval_dt = has_time_ && timestamp_s < current_time_s_ ?
    (timestamp_s - current_time_s_) : 0.0;
  advance_to(timestamp_s);

  // Only detections with valid 3D odom coordinates and valid depth can enter 2D fusion.
  std::vector<const CameraHumanObservation *> valid_dets;
  valid_dets.reserve(detections.size());
  for (const auto & det : detections) {
    if (det.has_odom_pose &&
        std::isfinite(det.x) && std::isfinite(det.y) &&
        det.depth_m >= config_.camera_min_depth_m &&
        det.depth_m <= config_.camera_max_depth_m &&
        det.valid_depth_samples > 0U &&
        det.confidence > 0.0)
    {
      valid_dets.push_back(&det);
    }
  }

  const std::size_t n_tracks = tracks_.size();
  const std::size_t n_dets = valid_dets.size();

  struct CamCov
  {
    double r00{0.01};
    double r01{0.0};
    double r11{0.01};
  };
  std::vector<CamCov> det_covs(n_dets);
  for (std::size_t j = 0; j < n_dets; ++j) {
    compute_camera_covariance(*valid_dets[j], camera_fov, det_covs[j].r00, det_covs[j].r01, det_covs[j].r11);
  }

  // E09.4B: 1-to-1 Mahalanobis + Hungarian matching between unified tracks and RGB-D detections.
  std::vector<int> track_to_det(n_tracks, -1);
  std::vector<bool> det_matched(n_dets, false);
  if (n_tracks > 0U && n_dets > 0U) {
    const double gate_sentinel = config_.camera_chi2_gate + 1.0;
    std::vector<std::vector<double>> cost(
      n_tracks, std::vector<double>(n_dets, gate_sentinel));

    for (std::size_t i = 0; i < n_tracks; ++i) {
      const auto & track = tracks_[i];
      double px = track.x;
      double py = track.y;
      std::array<double, 16> eval_P = track.P;
      if (eval_dt < 0.0) {
        predict_pose_cov(track, eval_dt, px, py, eval_P);
      }
      for (std::size_t j = 0; j < n_dets; ++j) {
        const auto * det = valid_dets[j];
        double d2 = 0.0;
        if (compute_mahalanobis_sq(
              px, py, eval_P, det->x, det->y,
              det_covs[j].r00, det_covs[j].r01, det_covs[j].r11,
              config_.camera_max_assoc_dist_m, config_.camera_chi2_gate, d2))
        {
          if (track.class_id == SemanticClass::PERSON) {
            d2 = std::max(0.0, d2 - config_.person_match_bonus);
          }
          cost[i][j] = d2;
        }
      }
    }

    track_to_det = solve_hungarian_with_gating(cost, gate_sentinel);
    for (std::size_t i = 0; i < n_tracks; ++i) {
      if (track_to_det[i] >= 0) {
        det_matched[static_cast<std::size_t>(track_to_det[i])] = true;
      }
    }
  }

  // E09.4C: Many-to-one merge of split geometric LiDAR leg tracks belonging to the same person.
  std::vector<bool> track_absorbed(n_tracks, false);
  if (config_.enable_many_to_one && n_tracks > 1U && n_dets > 0U) {
    for (std::size_t i = 0; i < n_tracks; ++i) {
      if (track_to_det[i] < 0 || track_absorbed[i]) {
        continue;
      }
      const std::size_t di = static_cast<std::size_t>(track_to_det[i]);
      const auto * det = valid_dets[di];
      auto & primary = tracks_[i];

      for (std::size_t k = 0; k < n_tracks; ++k) {
        if (k == i || track_to_det[k] >= 0 || track_absorbed[k]) {
          continue;
        }
        const auto & cand = tracks_[k];
        // Never absorb another track that is already a distinct PERSON or camera-backed.
        if (cand.class_id != SemanticClass::UNKNOWN || cand.camera_hits > 0U) {
          continue;
        }

        const double dist_to_det = std::hypot(cand.x - det->x, cand.y - det->y);
        const double dist_to_primary = std::hypot(cand.x - primary.x, cand.y - primary.y);
        if (dist_to_det > config_.person_merge_radius_m ||
            dist_to_primary > config_.max_person_span_m)
        {
          continue;
        }

        // Guard against merging two nearby people: do not absorb if candidate is nearly as close
        // to another HumanDetection in this frame.
        bool closer_to_other_det = false;
        for (std::size_t dj = 0; dj < n_dets; ++dj) {
          if (dj == di) {
            continue;
          }
          const double d_other = std::hypot(cand.x - valid_dets[dj]->x, cand.y - valid_dets[dj]->y);
          if (d_other <= dist_to_det + 0.12) {
            closer_to_other_det = true;
            break;
          }
        }
        if (closer_to_other_det) {
          continue;
        }

        merge_absorbed_track(primary, cand, timestamp_s);
        track_absorbed[k] = true;
      }
    }
  }

  // E09.4D: Uncertainty-aware Kalman update & semantic enrichment on matched tracks.
  for (std::size_t i = 0; i < n_tracks; ++i) {
    if (track_absorbed[i] || track_to_det[i] < 0) {
      continue;
    }
    const std::size_t j = static_cast<std::size_t>(track_to_det[i]);
    const auto * det = valid_dets[j];
    const auto & cov = det_covs[j];
    auto & track = tracks_[i];

    kalman_update_2d(track, det->x, det->y, cov.r00, cov.r01, cov.r11, eval_dt);
    track.radius = std::clamp(
      std::max(track.radius, config_.min_person_radius_m),
      config_.min_person_radius_m,
      config_.max_person_radius_m);

    track.has_camera_stamp = true;
    track.last_camera_stamp_s = timestamp_s;
    track.last_update_stamp_s = std::max(track.last_update_stamp_s, timestamp_s);
    track.camera_hits += 1U;
    track.missed = 0U;

    const double obs_sem = std::clamp(det->confidence, 0.0, 0.99);
    if (track.camera_hits == 1U) {
      track.semantic_confidence = std::clamp(0.85 * obs_sem + 0.10, 0.0, 0.99);
    } else {
      const double alpha = std::clamp(config_.semantic_ema_alpha, 0.05, 1.0);
      const double reinforced = std::min(0.99, obs_sem + 0.08 * std::min(2.0, static_cast<double>(track.camera_hits - 1U)));
      track.semantic_confidence = std::clamp(
        (1.0 - alpha) * track.semantic_confidence + alpha * reinforced, 0.0, 0.99);
    }
    if (track.semantic_confidence >= config_.semantic_confirm_threshold) {
      track.class_id = SemanticClass::PERSON;
    }

    if ((track.lidar_hits >= 1U && track.camera_hits >= 1U) ||
        track.lidar_hits + track.camera_hits >= config_.confirm_hits ||
        track.camera_hits >= config_.camera_confirm_hits ||
        track.tracking_state == TrackingState::COASTED)
    {
      track.tracking_state = TrackingState::CONFIRMED;
    }
    track.observations.push_back({det->x, det->y, timestamp_s});
    while (track.observations.size() > std::max<std::size_t>(5U, config_.displacement_window_frames)) {
      track.observations.pop_front();
    }
  }

  // Remove absorbed leg tracks before creating new camera-only tracks.
  if (std::any_of(track_absorbed.begin(), track_absorbed.end(), [](bool v) { return v; })) {
    std::vector<FusedTrack> compacted;
    compacted.reserve(tracks_.size());
    for (std::size_t i = 0; i < n_tracks; ++i) {
      if (!track_absorbed[i]) {
        compacted.push_back(std::move(tracks_[i]));
      }
    }
    tracks_ = std::move(compacted);
  }

  // Unmatched valid camera detections spawn camera-only PERSON tracks.
  for (std::size_t j = 0; j < n_dets; ++j) {
    if (det_matched[j]) {
      continue;
    }
    const auto * det = valid_dets[j];
    const auto & cov = det_covs[j];
    FusedTrack track;
    track.id = next_id_++;
    track.class_id = SemanticClass::PERSON;
    track.tracking_state =
      config_.camera_confirm_hits <= 1U ? TrackingState::CONFIRMED : TrackingState::TENTATIVE;
    track.motion_state = MotionState::UNKNOWN;
    track.x = det->x;
    track.y = det->y;
    track.vx = 0.0;
    track.vy = 0.0;
    track.radius = config_.default_person_radius_m;

    const double p_pos = config_.init_pos_std_m * config_.init_pos_std_m;
    const double p_vel = config_.init_vel_std_mps * config_.init_vel_std_mps;
    track.P.fill(0.0);
    mat4(track.P, 0U, 0U) = std::max(p_pos, cov.r00);
    mat4(track.P, 0U, 1U) = cov.r01;
    mat4(track.P, 1U, 0U) = cov.r01;
    mat4(track.P, 1U, 1U) = std::max(p_pos, cov.r11);
    mat4(track.P, 2U, 2U) = p_vel;
    mat4(track.P, 3U, 3U) = p_vel;

    track.has_camera_stamp = true;
    track.last_camera_stamp_s = timestamp_s;
    track.last_update_stamp_s = timestamp_s;
    track.age = 1U;
    track.camera_hits = 1U;
    track.semantic_confidence = std::clamp(0.85 * det->confidence, 0.0, 0.99);
    track.observations.push_back({det->x, det->y, timestamp_s});
    update_motion_and_confidence(track);
    tracks_.push_back(std::move(track));
  }

  maintain_lifecycle(current_time_s_, camera_fov);
  return fused_objects();
}

std::vector<FusedObjectState> SensorFusion::fused_objects() const
{
  std::vector<FusedObjectState> out;
  out.reserve(tracks_.size());
  for (const auto & track : tracks_) {
    FusedObjectState obj;
    obj.id = track.id;
    obj.class_id = track.class_id;
    obj.class_name = track.class_id == SemanticClass::PERSON ? "person" : "unknown";
    obj.tracking_state = track.tracking_state;
    obj.motion_state = track.motion_state;

    std::uint8_t mask = 0U;
    if (track.has_lidar_stamp && has_time_ &&
        (current_time_s_ - track.last_lidar_stamp_s) <= config_.source_active_timeout_s)
    {
      mask |= kSourceLidar;
    }
    if (track.has_camera_stamp && has_time_ &&
        (current_time_s_ - track.last_camera_stamp_s) <= config_.source_active_timeout_s)
    {
      mask |= kSourceRgbd;
    }
    obj.source_mask = mask;

    obj.x = track.x;
    obj.y = track.y;
    obj.vx = track.vx;
    obj.vy = track.vy;
    obj.radius = track.radius;
    obj.confidence = track.confidence;
    obj.semantic_confidence = track.semantic_confidence;
    obj.covariance = track.P;
    obj.has_lidar_stamp = track.has_lidar_stamp;
    obj.has_camera_stamp = track.has_camera_stamp;
    obj.last_lidar_stamp_s = track.last_lidar_stamp_s;
    obj.last_camera_stamp_s = track.last_camera_stamp_s;
    obj.age = track.age;
    obj.lidar_hits = track.lidar_hits;
    obj.camera_hits = track.camera_hits;
    obj.missed = track.missed;
    out.push_back(std::move(obj));
  }
  return out;
}

}  // namespace dynamuhsim_perception
