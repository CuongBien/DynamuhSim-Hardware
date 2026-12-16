#include "dynamuhsim_perception/object_tracker.hpp"

#include <algorithm>
#include <cmath>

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

}  // namespace

ObjectTracker::ObjectTracker(const ObjectTrackerConfig & config)
: config_(config)
{
}

void ObjectTracker::set_config(const ObjectTrackerConfig & config)
{
  config_ = config;
}

void ObjectTracker::reset()
{
  tracks_.clear();
  next_id_ = 1U;
  has_timestamp_ = false;
  last_timestamp_s_ = 0.0;
}

void ObjectTracker::predict_track(Track & track, double dt) const
{
  track.x += track.vx * dt;
  track.y += track.vy * dt;

  // F * P * F^T + Q for 4D constant velocity [x, y, vx, vy].
  std::array<double, 16> fp{};
  for (std::size_t c = 0; c < 4U; ++c) {
    fp[0U * 4U + c] = mat4_c(track.P, 0U, c) + dt * mat4_c(track.P, 2U, c);
    fp[1U * 4U + c] = mat4_c(track.P, 1U, c) + dt * mat4_c(track.P, 3U, c);
    fp[2U * 4U + c] = mat4_c(track.P, 2U, c);
    fp[3U * 4U + c] = mat4_c(track.P, 3U, c);
  }

  std::array<double, 16> next_p{};
  for (std::size_t r = 0; r < 4U; ++r) {
    next_p[r * 4U + 0U] = fp[r * 4U + 0U] + dt * fp[r * 4U + 2U];
    next_p[r * 4U + 1U] = fp[r * 4U + 1U] + dt * fp[r * 4U + 3U];
    next_p[r * 4U + 2U] = fp[r * 4U + 2U];
    next_p[r * 4U + 3U] = fp[r * 4U + 3U];
  }

  const double sigma_a2 = config_.process_noise_accel_mps2 * config_.process_noise_accel_mps2;
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;
  const double q_pp = 0.25 * dt4 * sigma_a2;
  const double q_pv = 0.5 * dt3 * sigma_a2;
  const double q_vv = dt2 * sigma_a2;

  mat4(next_p, 0U, 0U) += q_pp;
  mat4(next_p, 1U, 1U) += q_pp;
  mat4(next_p, 0U, 2U) += q_pv;
  mat4(next_p, 2U, 0U) += q_pv;
  mat4(next_p, 1U, 3U) += q_pv;
  mat4(next_p, 3U, 1U) += q_pv;
  mat4(next_p, 2U, 2U) += q_vv;
  mat4(next_p, 3U, 3U) += q_vv;

  track.P = next_p;
}

bool ObjectTracker::mahalanobis_sq(
  const Track & track,
  const ClusterDetection & det,
  double & out_d2) const
{
  const double dx = det.x - track.x;
  const double dy = det.y - track.y;
  if (std::hypot(dx, dy) > config_.max_association_dist_m) {
    return false;
  }
  if (config_.max_radius_diff_m > 0.0 &&
      std::abs(det.radius - track.radius) > config_.max_radius_diff_m)
  {
    return false;
  }

  const double s00 = mat4_c(track.P, 0U, 0U) + det.cov_xx;
  const double s01 = mat4_c(track.P, 0U, 1U) + det.cov_xy;
  const double s11 = mat4_c(track.P, 1U, 1U) + det.cov_yy;
  const double det_s = s00 * s11 - s01 * s01;
  if (det_s <= 1e-12) {
    return false;
  }

  const double inv00 = s11 / det_s;
  const double inv01 = -s01 / det_s;
  const double inv11 = s00 / det_s;
  const double d2 = dx * (inv00 * dx + inv01 * dy) + dy * (inv01 * dx + inv11 * dy);
  if (!std::isfinite(d2) || d2 > config_.chi2_gate) {
    return false;
  }

  out_d2 = d2;
  return true;
}

void ObjectTracker::update_track(
  Track & track,
  const ClusterDetection & det,
  double timestamp_s)
{
  const double y0 = det.x - track.x;
  const double y1 = det.y - track.y;

  const double s00 = mat4_c(track.P, 0U, 0U) + det.cov_xx;
  const double s01 = mat4_c(track.P, 0U, 1U) + det.cov_xy;
  const double s11 = mat4_c(track.P, 1U, 1U) + det.cov_yy;
  const double det_s = s00 * s11 - s01 * s01;
  if (det_s <= 1e-12) {
    return;
  }

  const double inv00 = s11 / det_s;
  const double inv01 = -s01 / det_s;
  const double inv11 = s00 / det_s;

  // Kalman gain K = P * H^T * S^-1 (4x2).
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

  // P = (I - K*H) * P
  std::array<double, 16> new_p{};
  for (std::size_t r = 0; r < 4U; ++r) {
    for (std::size_t c = 0; c < 4U; ++c) {
      new_p[r * 4U + c] =
        mat4_c(track.P, r, c) - (K[r][0] * mat4_c(track.P, 0U, c) + K[r][1] * mat4_c(track.P, 1U, c));
    }
  }
  // Symmetrize covariance against floating-point drift.
  for (std::size_t r = 0; r < 4U; ++r) {
    for (std::size_t c = r + 1U; c < 4U; ++c) {
      const double sym = 0.5 * (new_p[r * 4U + c] + new_p[c * 4U + r]);
      new_p[r * 4U + c] = sym;
      new_p[c * 4U + r] = sym;
    }
  }
  track.P = new_p;

  const double alpha = std::clamp(config_.radius_ema_alpha, 0.05, 1.0);
  track.radius = (1.0 - alpha) * track.radius + alpha * det.radius;

  track.hits += 1U;
  track.hit_streak += 1U;
  track.missed = 0U;

  if (track.hit_streak >= config_.confirm_hits || track.tracking_state == TrackingState::COASTED) {
    track.tracking_state = TrackingState::CONFIRMED;
  }

  track.observations.push_back({det.x, det.y, timestamp_s});
  while (track.observations.size() > std::max<std::size_t>(5U, config_.displacement_window_frames)) {
    track.observations.pop_front();
  }
}

void ObjectTracker::classify_track(Track & track) const
{
  if (track.tracking_state == TrackingState::TENTATIVE ||
      track.age < config_.min_age_for_classification) {
    track.motion_state = MotionState::UNKNOWN;
    track.confidence = std::clamp(0.25 + 0.10 * static_cast<double>(track.hits), 0.1, 0.6);
    return;
  }

  const double speed = std::hypot(track.vx, track.vy);
  const auto & first = track.observations.front();
  const auto & last = track.observations.back();
  const double dx = last.x - first.x;
  const double dy = last.y - first.y;
  const double disp = std::hypot(dx, dy);
  const double span = last.stamp - first.stamp;
  double max_excursion = 0.0;
  double max_step = 0.0;
  double positive_advance = 0.0;
  unsigned forward_steps = 0U;
  for (std::size_t i = 1; i < track.observations.size(); ++i) {
    const auto & p = track.observations[i];
    const auto & prev = track.observations[i - 1];
    max_excursion = std::max(max_excursion, std::hypot(p.x - first.x, p.y - first.y));
    if (disp > 1e-6) {
      const double advance = ((p.x - prev.x) * dx + (p.y - prev.y) * dy) / disp;
      if (advance > 0.006) {
        ++forward_steps;
        positive_advance += advance;
        max_step = std::max(max_step, advance);
      }
    }
  }

  // Velocity Mahalanobis significance v^T P_vv^-1 v.
  const double v00 = mat4_c(track.P, 2U, 2U);
  const double v01 = mat4_c(track.P, 2U, 3U);
  const double v11 = mat4_c(track.P, 3U, 3U);
  const double det_v = v00 * v11 - v01 * v01;
  double vel_chi2 = 0.0;
  if (det_v > 1e-12) {
    const double iv00 = v11 / det_v;
    const double iv01 = -v01 / det_v;
    const double iv11 = v00 / det_v;
    vel_chi2 =
      track.vx * (iv00 * track.vx + iv01 * track.vy) +
      track.vy * (iv01 * track.vx + iv11 * track.vy);
  }

  double mean_t = 0.0;
  double mean_x = 0.0;
  double mean_y = 0.0;
  const double count = static_cast<double>(track.observations.size());
  for (const auto & p : track.observations) {
    mean_t += (p.stamp - first.stamp) / count;
    mean_x += (p.x - first.x) / count;
    mean_y += (p.y - first.y) / count;
  }
  double time_variation = 0.0;
  double xt = 0.0;
  double yt = 0.0;
  for (const auto & p : track.observations) {
    const double dt = p.stamp - first.stamp - mean_t;
    time_variation += dt * dt;
    xt += (p.x - first.x - mean_x) * dt;
    yt += (p.y - first.y - mean_y) * dt;
  }
  if (time_variation > 1e-8) {
    const double fit_vx = xt / time_variation;
    const double fit_vy = yt / time_variation;
    double residual = 0.0;
    for (const auto & p : track.observations) {
      const double dt = p.stamp - first.stamp - mean_t;
      const double ex = p.x - first.x - mean_x - fit_vx * dt;
      const double ey = p.y - first.y - mean_y - fit_vy * dt;
      residual += ex * ex + ey * ey;
    }
    // Use measured scatter for slow persistent motion. The floor prevents a
    // short run of quantized measurements from becoming arbitrarily certain.
    const double variance = std::max(0.035 * 0.035, residual / std::max(1.0, count - 2.0));
    const double observed_chi2 = (fit_vx * fit_vx + fit_vy * fit_vy) * time_variation / variance;
    vel_chi2 = std::max(vel_chi2, observed_chi2);
  }

  // A one-frame centroid jump can excite the filter for several scans. Require
  // independent observed advances over time before treating it as object motion.
  const bool coherent_motion = span >= 0.25 && forward_steps >= 3U &&
    max_step <= 0.65 * positive_advance && disp >= 0.65 * positive_advance;
  const bool dyn_sample = coherent_motion &&
    disp >= config_.min_dynamic_displacement_m &&
    disp / span >= config_.dynamic_speed_enter_mps &&
    speed >= config_.dynamic_speed_exit_mps &&
    vel_chi2 >= config_.velocity_chi2_threshold;
  const bool static_sample = span >= 0.35 &&
    speed <= config_.dynamic_speed_exit_mps &&
    max_excursion <= config_.static_position_tolerance_m;
  if (track.missed == 0U) {
    track.dyn_streak = dyn_sample ? track.dyn_streak + 1U : 0U;
    if (dyn_sample) {
      track.last_motion_evidence_s = last.stamp;
    }
    track.static_streak = static_sample ? track.static_streak + 1U : 0U;
    if (track.motion_state == MotionState::STATIC &&
      std::hypot(last.x - track.static_x, last.y - track.static_y) >
      config_.static_position_tolerance_m)
    {
      track.motion_state = MotionState::UNKNOWN;
    }
    if (track.dyn_streak >= config_.dynamic_confirm_frames) {
      track.motion_state = MotionState::DYNAMIC;
    } else if (track.static_streak >= (track.motion_state == MotionState::DYNAMIC ?
      config_.static_recover_frames : config_.static_confirm_frames))
    {
      if (track.motion_state != MotionState::STATIC) {
        track.static_x = track.x;
        track.static_y = track.y;
      }
      track.motion_state = MotionState::STATIC;
    } else if (track.motion_state == MotionState::DYNAMIC &&
      last.stamp - track.last_motion_evidence_s > config_.max_unverified_motion_s)
    {
      track.motion_state = MotionState::UNKNOWN;
    }
  }

  const double maturity = std::min(1.0, static_cast<double>(track.hits) / 8.0);
  const double miss_penalty =
    1.0 - 0.12 * static_cast<double>(track.missed);
  double class_score = 0.5;
  if (track.motion_state == MotionState::DYNAMIC) {
    const double vel_ratio = std::min(1.0, vel_chi2 / (2.0 * config_.velocity_chi2_threshold));
    class_score = 0.55 + 0.45 * vel_ratio;
  } else if (track.motion_state == MotionState::STATIC) {
    const double stillness =
      1.0 - std::min(1.0, speed / std::max(0.05, config_.dynamic_speed_enter_mps));
    class_score = 0.55 + 0.45 * stillness;
  } else {
    class_score = 0.45;
  }

  track.confidence = std::clamp(maturity * miss_penalty * class_score, 0.05, 0.99);
}

ObjectTracker::Track ObjectTracker::create_track(
  const ClusterDetection & det,
  double timestamp_s)
{
  Track track;
  track.id = next_id_++;
  track.tracking_state =
    config_.confirm_hits <= 1U ? TrackingState::CONFIRMED : TrackingState::TENTATIVE;
  track.motion_state = MotionState::UNKNOWN;
  track.x = det.x;
  track.y = det.y;
  track.vx = 0.0;
  track.vy = 0.0;
  track.radius = det.radius;
  track.age = 1U;
  track.hits = 1U;
  track.hit_streak = 1U;
  track.missed = 0U;

  const double p_pos = config_.init_pos_std_m * config_.init_pos_std_m;
  const double p_vel = config_.init_vel_std_mps * config_.init_vel_std_mps;
  track.P.fill(0.0);
  mat4(track.P, 0U, 0U) = std::max(p_pos, det.cov_xx);
  mat4(track.P, 1U, 1U) = std::max(p_pos, det.cov_yy);
  mat4(track.P, 2U, 2U) = p_vel;
  mat4(track.P, 3U, 3U) = p_vel;
  track.observations.push_back({det.x, det.y, timestamp_s});
  return track;
}

std::vector<TrackedObjectState> ObjectTracker::update(
  const std::vector<ClusterDetection> & detections,
  double timestamp_s)
{
  if (!std::isfinite(timestamp_s) ||
    (has_timestamp_ && timestamp_s <= last_timestamp_s_))
  {
    return {};
  }
  double dt = config_.default_dt_s;
  if (has_timestamp_) {
    dt = timestamp_s - last_timestamp_s_;
    if (dt > config_.max_dt_s) {
      tracks_.clear();
      dt = config_.default_dt_s;
    }
  }
  has_timestamp_ = true;
  last_timestamp_s_ = timestamp_s;

  // 1. Predict all existing tracks forward by dt.
  for (auto & track : tracks_) {
    predict_track(track, dt);
    track.age += 1U;
  }

  // 2. Build gated Mahalanobis cost matrix and solve Hungarian matching.
  const std::size_t n_tracks = tracks_.size();
  const std::size_t n_dets = detections.size();
  const double gate_sentinel = config_.chi2_gate + 1.0;

  std::vector<bool> ambiguous(n_dets, false);
  for (std::size_t j = 0; j < n_dets; ++j) {
    const auto & det = detections[j];
    std::size_t supported = 0;
    for (const auto & track : tracks_) {
      const double distance = std::hypot(det.x - track.x, det.y - track.y);
      if (track.tracking_state != TrackingState::TENTATIVE &&
        det.radius >= track.radius + 0.05 && distance <= det.radius)
      {
        ++supported;
      }
    }
    ambiguous[j] = supported >= 2U;
  }

  std::vector<int> track_to_det(n_tracks, -1);
  if (n_tracks > 0U && n_dets > 0U) {
    std::vector<std::vector<double>> cost(
      n_tracks, std::vector<double>(n_dets, gate_sentinel));
    for (std::size_t i = 0; i < n_tracks; ++i) {
      for (std::size_t j = 0; j < n_dets; ++j) {
        const auto & track = tracks_[i];
        const auto & det = detections[j];
        const auto & anchor = track.observations.front();
        const bool anchored = track.motion_state == MotionState::STATIC;
        const bool same_stationary_support = track.motion_state != MotionState::DYNAMIC &&
          std::hypot(det.x - (anchored ? track.static_x : anchor.x),
            det.y - (anchored ? track.static_y : anchor.y)) <=
          config_.static_position_tolerance_m &&
          std::abs(det.radius - track.radius) <= 0.06;
        double d2 = 0.0;
        const bool usable_visible_part = !det.is_occluded ||
          (det.in_free_space && !det.on_static_background &&
          track.motion_state == MotionState::DYNAMIC &&
          std::hypot(det.x - track.x, det.y - track.y) <= track.radius &&
          std::abs(det.radius - track.radius) <= 0.08);
        if (!ambiguous[j] && usable_visible_part &&
          (!det.on_static_background || same_stationary_support) &&
          mahalanobis_sq(track, det, d2))
        {
          cost[i][j] = d2;
        }
      }
    }
    track_to_det = solve_hungarian_with_gating(cost, gate_sentinel);
  }

  std::vector<bool> det_matched = ambiguous;
  for (const int j : track_to_det) {
    if (j >= 0) {
      det_matched[static_cast<std::size_t>(j)] = true;
    }
  }
  // Reassemble small fragments only inside one established footprint. Measurements
  // also supported by another established track remain available to that track.
  for (std::size_t i = 0; i < n_tracks; ++i) {
    auto & track = tracks_[i];
    const int j = track_to_det[i];
    if (j < 0) {
      track.missed += 1U;
      track.hit_streak = 0U;
      track.dyn_streak = 0U;
      track.static_streak = 0U;
      if (track.tracking_state == TrackingState::CONFIRMED) {
        track.tracking_state = TrackingState::COASTED;
      }
      continue;
    }
    ClusterDetection observation = detections[static_cast<std::size_t>(j)];
    if (track.tracking_state != TrackingState::TENTATIVE &&
      !observation.on_static_background && observation.radius + 0.04 < track.radius)
    {
      for (std::size_t k = 0; k < n_dets; ++k) {
        const auto & part = detections[k];
        if (det_matched[k] || part.is_occluded || part.on_static_background ||
          part.radius + 0.04 >= track.radius ||
          std::hypot(part.x - track.x, part.y - track.y) > track.radius ||
          std::hypot(observation.x - track.x, observation.y - track.y) > track.radius)
        {
          continue;
        }
        bool shared = false;
        for (std::size_t l = 0; l < n_tracks; ++l) {
          if (l != i && tracks_[l].tracking_state != TrackingState::TENTATIVE &&
            std::hypot(part.x - tracks_[l].x, part.y - tracks_[l].y) <= tracks_[l].radius)
          {
            shared = true;
            break;
          }
        }
        if (!shared) {
          const double fraction = static_cast<double>(part.point_count) /
            static_cast<double>(std::max<std::size_t>(1U, part.point_count + observation.point_count));
          observation.x += fraction * (part.x - observation.x);
          observation.y += fraction * (part.y - observation.y);
          observation.radius = track.radius;
          observation.cov_xx = std::max(observation.cov_xx, part.cov_xx);
          observation.cov_yy = std::max(observation.cov_yy, part.cov_yy);
          det_matched[k] = true;
          break;
        }
      }
    }
    update_track(track, observation, timestamp_s);
  }

  // Keep confirmed movers and uncertain tracks briefly for ID recovery.
  tracks_.erase(
    std::remove_if(
      tracks_.begin(),
      tracks_.end(),
      [&](const Track & t) {
        if (t.tracking_state == TrackingState::TENTATIVE) {
          return t.missed > config_.max_missed_tentative;
        }
        if (t.motion_state == MotionState::STATIC) {
          return t.missed > config_.max_missed_static;
        }
        return t.missed > config_.max_missed_confirmed;
      }),
    tracks_.end());

  // 4. Spawn new tracks only from un-occluded clusters not sitting on static background walls.
  for (std::size_t j = 0; j < n_dets; ++j) {
    if (!det_matched[j] && !detections[j].is_occluded && !detections[j].on_static_background) {
      tracks_.push_back(create_track(detections[j], timestamp_s));
    }
  }

  // 5. Classify motion state and materialize output snapshots.
  std::vector<TrackedObjectState> out;
  out.reserve(tracks_.size());
  for (auto & track : tracks_) {
    classify_track(track);
    TrackedObjectState state;
    state.id = track.id;
    state.tracking_state = track.tracking_state;
    state.motion_state = track.motion_state;
    const bool anchored = track.motion_state == MotionState::STATIC;
    state.x = anchored ? track.static_x : track.x;
    state.y = anchored ? track.static_y : track.y;
    state.vx = anchored ? 0.0 : track.vx;
    state.vy = anchored ? 0.0 : track.vy;
    state.radius = track.radius;
    state.confidence = track.confidence;
    state.covariance = track.P;
    state.age = track.age;
    state.hits = track.hits;
    state.missed = track.missed;
    out.push_back(state);
  }

  return out;
}

}  // namespace dynamuhsim_perception
