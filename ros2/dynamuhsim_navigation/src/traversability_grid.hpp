#ifndef DYNAMUHSIM_NAVIGATION__TRAVERSABILITY_GRID_HPP_
#define DYNAMUHSIM_NAVIGATION__TRAVERSABILITY_GRID_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

namespace dynamuhsim_navigation
{

struct GroundPoint {float x, y, z;};
using GroundPlane = std::array<float, 4>;

struct GroundGrid
{
  static constexpr float resolution = 0.06f;
  static constexpr int width = 50;
  static constexpr int height = 40;
  // Include the footprint and nearby floor. Unobserved cells remain unknown.
  static constexpr float origin_x = -0.60f;
  static constexpr float origin_y = -1.20f;
  static constexpr int8_t unknown = -1;
  static constexpr int8_t traversable = 0;
  static constexpr int8_t blocked = 100;

  std::vector<int8_t> state = std::vector<int8_t>(width * height, unknown);
  std::vector<int8_t> edges = std::vector<int8_t>(width * height, unknown);

  static int cell(float x, float y)
  {
    if (!(x >= origin_x && x < origin_x + width * resolution &&
      y >= origin_y && y < origin_y + height * resolution))
    {
      return -1;
    }
    const auto col = static_cast<int>((x - origin_x) / resolution);
    const auto row = static_cast<int>((y - origin_y) / resolution);
    return col < width && row < height ? row * width + col : -1;
  }
};

inline float planeHeight(const GroundPlane & plane, float x, float y, float z)
{
  return plane[0] * x + plane[1] * y + plane[2] * z + plane[3];
}

template<typename Returns, typename Obstacles>
GroundGrid classifyGround(
  const Returns & returns, const Obstacles & obstacles,
  const std::optional<GroundPlane> & plane, const std::optional<GroundPoint> & sensor)
{
  GroundGrid grid;
  for (const auto & hit : obstacles) {
    const int cell = grid.cell(hit.x, hit.y);
    if (cell >= 0) {
      grid.state[cell] = GroundGrid::blocked;
    }
  }
  if (!plane) {
    return grid;
  }

  constexpr float floor_band_m = 0.035f;
  constexpr float min_drop_m = 0.10f;
  constexpr float max_lower_height_span_m = 0.075f;
  constexpr float min_lower_patch_spread_m2 = 0.0025f;
  constexpr int patch_radius_cells = 3;
  constexpr float max_unsupported_gap_m = 0.32f;
  constexpr float floor_refutation_window_m = 0.16f;
  constexpr float min_bearing_step_rad = 0.02617994f;  // 1.5 degrees
  constexpr int bearing_count = 240;
  constexpr float pi = 3.14159265f;
  const auto bearing_index = [&](float dx, float dy) {
      const float angle = std::atan2(dy, dx) + pi;
      return std::clamp(static_cast<int>(angle / min_bearing_step_rad), 0, bearing_count - 1);
    };

  std::array<uint8_t, GroundGrid::width * GroundGrid::height> floor_hits{};
  std::array<std::vector<float>, bearing_count> floor_ranges;
  for (const auto & hit : returns) {
    const int cell = grid.cell(hit.x, hit.y);
    if (cell < 0 || !(std::abs(planeHeight(*plane, hit.x, hit.y, hit.z)) <= floor_band_m)) {
      continue;
    }
    if (floor_hits[cell] < 3) {
      ++floor_hits[cell];
    }
    if (sensor) {
      const float dx = hit.x - sensor->x, dy = hit.y - sensor->y;
      floor_ranges[bearing_index(dx, dy)].push_back(std::hypot(dx, dy));
    }
  }
  for (size_t i = 0; i < grid.state.size(); ++i) {
    if (floor_hits[i] >= 3 && grid.state[i] == GroundGrid::unknown) {
      grid.state[i] = GroundGrid::traversable;
    }
  }
  if (!sensor) {
    return grid;
  }
  const float sensor_height = planeHeight(*plane, sensor->x, sensor->y, sensor->z);
  if (!(sensor_height > min_drop_m)) {
    return grid;
  }
  for (auto & ranges : floor_ranges) {
    std::sort(ranges.begin(), ranges.end());
  }

  // Reflections of corridor walls can produce many returns below a shiny floor.
  // A candidate lower floor must occupy a two-dimensional patch at a consistent
  // height, not a thin strip or a set of returns spanning many heights.
  struct LowerCell
  {
    float x{0.0f}, y{0.0f}, height{0.0f}, low{0.0f}, high{0.0f};
    int count{0};
  };
  std::array<LowerCell, GroundGrid::width * GroundGrid::height> lower{};
  for (const auto & hit : returns) {
    const int cell = grid.cell(hit.x, hit.y);
    const float height = planeHeight(*plane, hit.x, hit.y, hit.z);
    if (cell < 0 || !std::isfinite(height) || height > -min_drop_m) {
      continue;
    }
    auto & part = lower[cell];
    part.x += hit.x;
    part.y += hit.y;
    part.height += height;
    part.low = part.count ? std::min(part.low, height) : height;
    part.high = part.count ? std::max(part.high, height) : height;
    ++part.count;
  }
  for (auto & part : lower) {
    if (part.count < 3 || part.high - part.low > max_lower_height_span_m) {
      part.count = 0;
      continue;
    }
    part.x /= part.count;
    part.y /= part.count;
    part.height /= part.count;
  }
  std::array<bool, GroundGrid::width * GroundGrid::height> has_lower_patch{};
  for (int id = 0; id < GroundGrid::width * GroundGrid::height; ++id) {
    const auto & center = lower[id];
    if (!center.count) {
      continue;
    }
    const int col = id % GroundGrid::width;
    const int row = id / GroundGrid::width;
    float x_sum = 0.0f, y_sum = 0.0f, xx_sum = 0.0f, yy_sum = 0.0f, xy_sum = 0.0f;
    int support = 0;
    for (int y = std::max(0, row - patch_radius_cells);
      y <= std::min(GroundGrid::height - 1, row + patch_radius_cells); ++y)
    {
      for (int x = std::max(0, col - patch_radius_cells);
        x <= std::min(GroundGrid::width - 1, col + patch_radius_cells); ++x)
      {
        const auto & part = lower[y * GroundGrid::width + x];
        if (!part.count || std::abs(part.height - center.height) > 0.045f) {
          continue;
        }
        const float dx = part.x - center.x, dy = part.y - center.y;
        x_sum += dx;
        y_sum += dy;
        xx_sum += dx * dx;
        yy_sum += dy * dy;
        xy_sum += dx * dy;
        ++support;
      }
    }
    if (support >= 6) {
      const float xx = xx_sum / support - x_sum * x_sum / (support * support);
      const float yy = yy_sum / support - y_sum * y_sum / (support * support);
      const float xy = xy_sum / support - x_sum * y_sum / (support * support);
      const float smallest = 0.5f * (xx + yy - std::hypot(xx - yy, 2.0f * xy));
      has_lower_patch[id] = smallest >= min_lower_patch_spread_m2;
    }
  }

  // Positive returns below the floor support an edge only when another ray in
  // the same bearing has measured the near floor. Invalid rays never vote.
  std::array<std::map<int, uint8_t>, bearing_count> votes;
  for (const auto & hit : returns) {
    const float height = planeHeight(*plane, hit.x, hit.y, hit.z);
    const int lower_cell = grid.cell(hit.x, hit.y);
    if (lower_cell < 0 || !has_lower_patch[lower_cell] || !std::isfinite(height) ||
      height > -min_drop_m || std::abs(height - lower[lower_cell].height) > 0.045f)
    {
      continue;
    }
    const float dx = hit.x - sensor->x, dy = hit.y - sensor->y;
    const float range = std::hypot(dx, dy);
    if (!(range > GroundGrid::resolution && range <= 3.8f)) {
      continue;
    }
    const int bearing = bearing_index(dx, dy);
    const auto & ground = floor_ranges[bearing];
    const float crossing = range * sensor_height / (sensor_height - height);
    const auto first_after = std::upper_bound(ground.begin(), ground.end(), crossing - 0.02f);
    const auto after_window = std::upper_bound(first_after, ground.end(),
        crossing + floor_refutation_window_m);
    // Floor returns around and beyond the intersection contradict a step
    // here, even when those pixels fall into several different grid cells.
    if (std::distance(first_after, after_window) >= 2 ||
      std::distance(ground.begin(), first_after) < 2)
    {
      continue;
    }
    const float near_floor = *(first_after - 1);
    if (crossing - near_floor > max_unsupported_gap_m ||
      crossing - *(first_after - 2) > max_unsupported_gap_m)
    {
      continue;
    }
    // The true edge lies somewhere after the last supported floor and before
    // the plane intersection. Mark the nearest unresolved cell in that bracket.
    for (float d = std::min(crossing, near_floor + 0.5f * GroundGrid::resolution);
      d <= crossing + 1e-5f; d += 0.5f * GroundGrid::resolution)
    {
      const int cell = grid.cell(sensor->x + d * dx / range, sensor->y + d * dy / range);
      if (cell < 0 || grid.state[cell] == GroundGrid::traversable) {
        continue;
      }
      // A measured obstacle takes precedence over a suspected drop.
      if (grid.state[cell] == GroundGrid::blocked) {
        break;
      }
      auto & count = votes[bearing][cell];
      if (count < 2) {
        ++count;
      }
      break;
    }
  }
  const auto nearby_vote = [&](int bearing, int cell) {
      for (const auto & [other, count] : votes[bearing]) {
        const int dx = (other % GroundGrid::width) - (cell % GroundGrid::width);
        const int dy = (other / GroundGrid::width) - (cell / GroundGrid::width);
        if (count >= 2 && dx * dx + dy * dy <= 4) {
          return true;
        }
      }
      return false;
    };

  // Require a cluster in three adjacent angular bins, with at least two
  // distinct depth samples voting per bin.
  for (int bearing = 1; bearing < bearing_count - 1; ++bearing) {
    for (const auto & [cell, count] : votes[bearing]) {
      if (count >= 2 && nearby_vote(bearing - 1, cell) && nearby_vote(bearing + 1, cell)) {
        grid.state[cell] = GroundGrid::blocked;
        grid.edges[cell] = GroundGrid::blocked;
      }
    }
  }
  return grid;
}

}  // namespace dynamuhsim_navigation

#endif  // DYNAMUHSIM_NAVIGATION__TRAVERSABILITY_GRID_HPP_
