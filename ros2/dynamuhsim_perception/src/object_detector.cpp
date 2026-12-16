#include "dynamuhsim_perception/object_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_map>

namespace dynamuhsim_perception
{

namespace
{

class DisjointSet
{
public:
  explicit DisjointSet(std::size_t n)
  : parent_(n)
  {
    std::iota(parent_.begin(), parent_.end(), 0U);
  }

  std::size_t find(std::size_t x)
  {
    while (parent_[x] != x) {
      parent_[x] = parent_[parent_[x]];
      x = parent_[x];
    }
    return x;
  }

  void unite(std::size_t a, std::size_t b)
  {
    const std::size_t ra = find(a);
    const std::size_t rb = find(b);
    if (ra != rb) {
      parent_[rb] = ra;
    }
  }

private:
  std::vector<std::size_t> parent_;
};

struct ClusterGeometry
{
  double cx{0.0};
  double cy{0.0};
  double mean_range{0.0};
  double min_range{0.0};
  double r_max{0.0};
  double diameter{0.0};
  double ext_major{0.0};
  double ext_minor{0.0};
  double rms_line{0.0};
};

ClusterGeometry compute_geometry(
  const std::vector<Point2D> & points,
  const std::vector<std::size_t> & indices)
{
  ClusterGeometry g;
  const double inv = 1.0 / static_cast<double>(indices.size());
  double min_r = std::numeric_limits<double>::infinity();
  for (std::size_t idx : indices) {
    g.cx += points[idx].x;
    g.cy += points[idx].y;
    g.mean_range += points[idx].range;
    min_r = std::min(min_r, points[idx].range);
  }
  g.cx *= inv;
  g.cy *= inv;
  g.mean_range *= inv;
  g.min_range = min_r;

  double cxx = 0.0;
  double cxy = 0.0;
  double cyy = 0.0;
  for (std::size_t idx : indices) {
    const double dx = points[idx].x - g.cx;
    const double dy = points[idx].y - g.cy;
    g.r_max = std::max(g.r_max, std::hypot(dx, dy));
    cxx += dx * dx;
    cxy += dx * dy;
    cyy += dy * dy;
  }
  g.diameter = 2.0 * g.r_max;
  cxx *= inv;
  cxy *= inv;
  cyy *= inv;

  // Exact 2x2 symmetric eigenvalue decomposition for PCA wall/line classification.
  const double trace = cxx + cyy;
  const double diff = cxx - cyy;
  const double disc = std::sqrt(std::max(0.0, diff * diff + 4.0 * cxy * cxy));
  const double lambda_min = std::max(0.0, 0.5 * (trace - disc));
  g.rms_line = std::sqrt(lambda_min);

  const double theta = 0.5 * std::atan2(2.0 * cxy, diff);
  const double ux = std::cos(theta);
  const double uy = std::sin(theta);
  const double vx = -uy;
  const double vy = ux;

  double maj_min = std::numeric_limits<double>::infinity();
  double maj_max = -std::numeric_limits<double>::infinity();
  double min_min = std::numeric_limits<double>::infinity();
  double min_max = -std::numeric_limits<double>::infinity();
  for (std::size_t idx : indices) {
    const double dx = points[idx].x - g.cx;
    const double dy = points[idx].y - g.cy;
    const double pmaj = dx * ux + dy * uy;
    const double pmin = dx * vx + dy * vy;
    maj_min = std::min(maj_min, pmaj);
    maj_max = std::max(maj_max, pmaj);
    min_min = std::min(min_min, pmin);
    min_max = std::max(min_max, pmin);
  }
  g.ext_major = maj_max - maj_min;
  g.ext_minor = min_max - min_min;
  return g;
}

}  // namespace

ObjectDetector::ObjectDetector(const ObjectDetectorConfig & config)
: config_(config)
{
}

void ObjectDetector::set_config(const ObjectDetectorConfig & config)
{
  config_ = config;
}

double ObjectDetector::adaptive_threshold(double r1, double r2, double angle_increment) const
{
  const double r_ref = std::min(r1, r2);
  const double d_theta = std::abs(angle_increment);
  return config_.base_cluster_dist_m + config_.adaptive_range_coeff * r_ref * d_theta;
}

std::vector<ClusterDetection> ObjectDetector::detect(
  const std::vector<Point2D> & points_odom,
  double angle_increment, std::size_t beam_count) const
{
  std::vector<ClusterDetection> detections;
  const std::size_t n = points_odom.size();
  if (n < config_.min_cluster_points) {
    return detections;
  }

  if (beam_count == 0U) {
    beam_count = points_odom.back().beam_index + 1U;
  }
  const bool full_circle =
    std::abs(std::abs(angle_increment) * static_cast<double>(beam_count) - 2.0 * std::acos(-1.0))
    <= 2.0 * std::abs(angle_increment);
  const auto beam_gap = [beam_count, full_circle](std::size_t a, std::size_t b) {
    if (b >= a) {
      return b - a;
    }
    return full_circle && a < beam_count ? beam_count - a + b :
           std::numeric_limits<std::size_t>::max();
  };

  // Pass 1: ordered clustering along scan order + wrap-around closure.
  std::vector<std::vector<std::size_t>> raw_clusters;
  raw_clusters.emplace_back(1U, 0U);
  for (std::size_t i = 1; i < n; ++i) {
    const Point2D & prev = points_odom[i - 1U];
    const Point2D & curr = points_odom[i];
    const double dist = std::hypot(curr.x - prev.x, curr.y - prev.y);
    const double thresh = adaptive_threshold(prev.range, curr.range, angle_increment);
    if (beam_gap(prev.beam_index, curr.beam_index) <= 3U && dist <= thresh) {
      raw_clusters.back().push_back(i);
    } else {
      raw_clusters.emplace_back(1U, i);
    }
  }

  if (raw_clusters.size() > 1U) {
    const Point2D & first = points_odom.front();
    const Point2D & last = points_odom.back();
    const double wrap_dist = std::hypot(first.x - last.x, first.y - last.y);
    const double wrap_thresh = adaptive_threshold(first.range, last.range, angle_increment);
    if (full_circle && beam_gap(last.beam_index, first.beam_index) <= 3U &&
      wrap_dist <= wrap_thresh)
    {
      auto & head = raw_clusters.front();
      auto & tail = raw_clusters.back();
      head.insert(head.end(), tail.begin(), tail.end());
      raw_clusters.pop_back();
    }
  }

  // Pass 2: Euclidean merge across small beam dropouts.
  const std::size_t m = raw_clusters.size();
  std::vector<ClusterGeometry> raw_geom(m);
  for (std::size_t c = 0; c < m; ++c) {
    raw_geom[c] = compute_geometry(points_odom, raw_clusters[c]);
  }

  DisjointSet dsu(m);
  const double merge_sq = config_.cluster_merge_dist_m * config_.cluster_merge_dist_m;
  for (std::size_t i = 0; i < m; ++i) {
    for (std::size_t j = i + 1U; j < m; ++j) {
      if (dsu.find(i) == dsu.find(j)) {
        continue;
      }
      const double center_dist =
        std::hypot(raw_geom[i].cx - raw_geom[j].cx, raw_geom[i].cy - raw_geom[j].cy);
      if (center_dist > raw_geom[i].r_max + raw_geom[j].r_max + config_.cluster_merge_dist_m) {
        continue;
      }
      bool touch = false;
      for (std::size_t pi : raw_clusters[i]) {
        const Point2D & a = points_odom[pi];
        for (std::size_t pj : raw_clusters[j]) {
          const Point2D & b = points_odom[pj];
          const double dx = a.x - b.x;
          const double dy = a.y - b.y;
          if (dx * dx + dy * dy <= merge_sq &&
            std::min(beam_gap(a.beam_index, b.beam_index), beam_gap(b.beam_index, a.beam_index)) <= 4U)
          {
            touch = true;
            break;
          }
        }
        if (touch) {
          break;
        }
      }
      if (touch) {
        dsu.unite(i, j);
      }
    }
  }

  std::unordered_map<std::size_t, std::vector<std::size_t>> grouped_map;
  grouped_map.reserve(m);
  for (std::size_t i = 0; i < m; ++i) {
    auto & dst = grouped_map[dsu.find(i)];
    dst.insert(dst.end(), raw_clusters[i].begin(), raw_clusters[i].end());
  }

  std::vector<std::vector<std::size_t>> clusters;
  clusters.reserve(grouped_map.size());
  for (auto & kv : grouped_map) {
    clusters.push_back(std::move(kv.second));
  }

  // Pass 3: merge nearby compact foreground parts (e.g. walking human legs) without merging walls.
  if (config_.person_merge_dist_m > config_.cluster_merge_dist_m && clusters.size() > 1U) {
    const std::size_t k = clusters.size();
    std::vector<ClusterGeometry> cg(k);
    std::vector<bool> is_compact(k, false);
    for (std::size_t i = 0; i < k; ++i) {
      cg[i] = compute_geometry(points_odom, clusters[i]);
      const bool flat_wall =
        config_.filter_flat_walls &&
        cg[i].ext_major >= config_.wall_min_length_m &&
        cg[i].ext_minor <= config_.wall_max_thickness_m &&
        cg[i].rms_line <= config_.wall_max_rms_m;
      is_compact[i] =
        !flat_wall &&
        clusters[i].size() >= 3U &&
        cg[i].diameter <= config_.person_merge_max_part_diam_m;
    }

    struct Pair
    {
      double distance_sq;
      std::size_t first;
      std::size_t second;
    };
    std::vector<Pair> pairs;
    const double leg_sq = config_.person_merge_dist_m * config_.person_merge_dist_m;
    for (std::size_t i = 0; i < k; ++i) {
      if (!is_compact[i]) {
        continue;
      }
      for (std::size_t j = i + 1U; j < k; ++j) {
        if (!is_compact[j]) {
          continue;
        }
        const double cd = std::hypot(cg[i].cx - cg[j].cx, cg[i].cy - cg[j].cy);
        if (cd + cg[i].r_max + cg[j].r_max > config_.max_object_diameter_m) {
          continue;
        }
        double nearest = std::numeric_limits<double>::infinity();
        for (std::size_t pi : clusters[i]) {
          for (std::size_t pj : clusters[j]) {
            const double dx = points_odom[pi].x - points_odom[pj].x;
            const double dy = points_odom[pi].y - points_odom[pj].y;
            nearest = std::min(nearest, dx * dx + dy * dy);
          }
        }
        if (nearest <= leg_sq) {
          pairs.push_back({nearest, i, j});
        }
      }
    }
    // Pair only the closest two parts. Transitive unions can join a line of people into one blob.
    std::sort(pairs.begin(), pairs.end(), [](const Pair & a, const Pair & b) {
      return a.distance_sq < b.distance_sq;
    });
    DisjointSet leg_dsu(k);
    std::vector<bool> paired(k, false);
    for (const auto & pair : pairs) {
      if (!paired[pair.first] && !paired[pair.second]) {
        leg_dsu.unite(pair.first, pair.second);
        paired[pair.first] = paired[pair.second] = true;
      }
    }

    std::unordered_map<std::size_t, std::vector<std::size_t>> merged_legs;
    merged_legs.reserve(k);
    for (std::size_t i = 0; i < k; ++i) {
      auto & dst = merged_legs[leg_dsu.find(i)];
      dst.insert(dst.end(), clusters[i].begin(), clusters[i].end());
    }
    clusters.clear();
    for (auto & kv : merged_legs) {
      clusters.push_back(std::move(kv.second));
    }
  }

  // Label every point in points_odom with its final cluster id for exact occlusion-edge check.
  std::vector<int> point_cluster(n, -1);
  for (std::size_t cid = 0; cid < clusters.size(); ++cid) {
    for (std::size_t idx : clusters[cid]) {
      point_cluster[idx] = static_cast<int>(cid);
    }
  }

  detections.reserve(clusters.size());
  for (std::size_t cid = 0; cid < clusters.size(); ++cid) {
    const auto & indices = clusters[cid];
    if (indices.size() < config_.min_cluster_points || indices.size() > config_.max_cluster_points) {
      continue;
    }

    const ClusterGeometry geom = compute_geometry(points_odom, indices);
    if (geom.diameter < config_.min_object_diameter_m) {
      continue;
    }
    if (config_.max_object_diameter_m > 0.0 && geom.diameter > config_.max_object_diameter_m) {
      continue;
    }
    if (
      config_.filter_flat_walls &&
      geom.ext_major >= config_.wall_min_length_m &&
      geom.ext_minor <= config_.wall_max_thickness_m &&
      geom.rms_line <= config_.wall_max_rms_m)
    {
      continue;
    }

    bool is_occluded = false;
    if (config_.detect_occlusion && n > indices.size()) {
      for (std::size_t idx : indices) {
        const std::size_t prev_i = (idx + n - 1U) % n;
        const std::size_t next_i = (idx + 1U) % n;
        const std::size_t b_curr = points_odom[idx].beam_index;
        if (point_cluster[prev_i] != static_cast<int>(cid) &&
          beam_gap(points_odom[prev_i].beam_index, b_curr) <= config_.occlusion_beam_gap &&
          points_odom[prev_i].range < geom.min_range - config_.occlusion_jump_m)
        {
          is_occluded = true;
          break;
        }
        if (point_cluster[next_i] != static_cast<int>(cid) &&
          beam_gap(b_curr, points_odom[next_i].beam_index) <= config_.occlusion_beam_gap &&
          points_odom[next_i].range < geom.min_range - config_.occlusion_jump_m)
        {
          is_occluded = true;
          break;
        }
      }
    }

    const double radius = std::clamp(
      geom.r_max + config_.radius_padding_m,
      config_.min_object_radius_m,
      config_.max_object_radius_m);
    const double sigma =
      config_.meas_pos_std_base_m +
      config_.meas_pos_std_range_coeff * geom.mean_range +
      0.08 * geom.r_max;
    const double var = sigma * sigma;

    std::vector<std::pair<double, double>> cluster_pts;
    cluster_pts.reserve(indices.size());
    for (std::size_t idx : indices) {
      cluster_pts.emplace_back(points_odom[idx].x, points_odom[idx].y);
    }

    detections.push_back(ClusterDetection{
      geom.cx,
      geom.cy,
      radius,
      geom.diameter,
      indices.size(),
      var,
      0.0,
      var,
      is_occluded,
      false,
      false,
      std::move(cluster_pts)
    });
  }

  std::sort(
    detections.begin(),
    detections.end(),
    [](const ClusterDetection & a, const ClusterDetection & b) {
      if (a.x != b.x) {
        return a.x < b.x;
      }
      return a.y < b.y;
    });

  return detections;
}

}  // namespace dynamuhsim_perception
