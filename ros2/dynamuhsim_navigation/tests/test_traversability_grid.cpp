#include "traversability_grid.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <vector>

using dynamuhsim_navigation::classifyGround;
using dynamuhsim_navigation::GroundGrid;
using dynamuhsim_navigation::GroundPlane;
using dynamuhsim_navigation::GroundPoint;

int main()
{
  const GroundPoint camera{0.0f, 0.0f, 0.24f};
  const GroundPlane plane{0.0f, 0.0f, 1.0f, 0.0f};
  // A camera that really observes nearby floor must be able to report it.
  // Cropping everything at x < 0.18 creates a permanent unknown gap ahead
  // of the 0.1375 m footprint, even on an entirely observed floor.
  const std::vector<GroundPoint> nearby_floor{
    {0.15f, 0.0f, 0.0f}, {0.151f, 0.002f, 0.0f}, {0.152f, 0.004f, 0.0f},
    {-0.21f, 0.15f, 0.0f}, {-0.211f, 0.152f, 0.0f}, {-0.212f, 0.154f, 0.0f}};
  const std::vector<GroundPoint> no_obstacles;
  const auto nearby = classifyGround(nearby_floor, no_obstacles, plane, camera);
  const auto front_cell = nearby.cell(0.15f, 0.0f);
  const auto rear_cell = nearby.cell(-0.21f, 0.15f);
  assert(front_cell >= 0 && rear_cell >= 0);
  assert(nearby.state[front_cell] == GroundGrid::traversable);
  assert(nearby.state[rear_cell] == GroundGrid::traversable);
  assert(nearby.state[nearby.cell(0.40f, -0.40f)] == GroundGrid::unknown);

  constexpr float step_x = 1.0f;
  const auto nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<GroundPoint> near_floor;
  std::vector<GroundPoint> lower_floor;
  std::vector<GroundPoint> far_flat_floor;
  for (int col = -18; col <= 18; ++col) {
    const float angle = static_cast<float>(col) * 0.012f;
    const float tangent = std::tan(angle);
    for (int row = 0; row < 65; ++row) {
      const float x = 0.30f + static_cast<float>(row) * 0.0105f;
      near_floor.push_back({x, x * tangent, 0.0f});
    }
    for (int row = 0; row < 10; ++row) {
      const float crossing_x = step_x + static_cast<float>(row) * 0.012f;
      const float hit_x = crossing_x * (0.24f + 0.20f) / 0.24f;
      lower_floor.push_back({hit_x, hit_x * tangent, -0.20f});
      far_flat_floor.push_back({crossing_x, crossing_x * tangent, 0.0f});
    }
  }
  const std::vector<GroundPoint> obstacles{{0.72f, 0.1f, 0.2f}};
  auto hole = near_floor;
  hole.insert(hole.end(), 2000, GroundPoint{nan, nan, nan});
  const auto unknown = classifyGround(hole, obstacles, plane, camera);
  assert(std::count(unknown.edges.begin(), unknown.edges.end(), GroundGrid::blocked) == 0);
  assert(unknown.state[unknown.cell(1.08f, 0.0f)] == GroundGrid::unknown);
  assert(unknown.state[unknown.cell(0.64f, 0.0f)] == GroundGrid::traversable);
  assert(unknown.state[unknown.cell(0.72f, 0.1f)] == GroundGrid::blocked);

  auto flat = near_floor;
  flat.insert(flat.end(), far_flat_floor.begin(), far_flat_floor.end());
  const auto flat_grid = classifyGround(flat, obstacles, plane, camera);
  assert(std::count(flat_grid.edges.begin(), flat_grid.edges.end(), GroundGrid::blocked) == 0);
  assert(flat_grid.state[flat_grid.cell(1.08f, 0)] == GroundGrid::traversable);

  auto stepped = near_floor;
  stepped.insert(stepped.end(), lower_floor.begin(), lower_floor.end());
  const auto edge = classifyGround(stepped, obstacles, plane, camera);
  int verified_edge_cells = 0;
  for (size_t cell = 0; cell < edge.edges.size(); ++cell) {
    if (edge.edges[cell] == GroundGrid::blocked) {
      const float x = GroundGrid::origin_x +
        (static_cast<float>(cell % GroundGrid::width) + 0.5f) * GroundGrid::resolution;
      assert(std::abs(x - step_x) <= 0.13f);
      assert(edge.state[cell] == GroundGrid::blocked);
      ++verified_edge_cells;
    }
  }
  assert(verified_edge_cells >= 3);

  auto combined_obstacles = obstacles;
  for (size_t cell = 0; cell < edge.edges.size(); ++cell) {
    if (edge.edges[cell] != GroundGrid::blocked) {
      continue;
    }
    combined_obstacles.push_back({
      GroundGrid::origin_x + (cell % GroundGrid::width + 0.5f) * GroundGrid::resolution,
      GroundGrid::origin_y + (cell / GroundGrid::width + 0.5f) * GroundGrid::resolution,
      0.2f});
  }
  const auto combined = classifyGround(stepped, combined_obstacles, plane, camera);
  for (const auto & obstacle : combined_obstacles) {
    const auto cell = combined.cell(obstacle.x, obstacle.y);
    assert(combined.state[cell] == GroundGrid::blocked);
    assert(combined.edges[cell] == GroundGrid::unknown);
  }

  auto reflected_wall = near_floor;
  for (const auto & hit : lower_floor) {
    if (hit.y >= 0.03f && hit.y <= 0.12f) {
      reflected_wall.push_back(hit);
    }
  }
  const auto skinny = classifyGround(reflected_wall, obstacles, plane, camera);
  assert(std::count(skinny.edges.begin(), skinny.edges.end(), GroundGrid::blocked) == 0);

  auto contradicted = flat;
  contradicted.insert(contradicted.end(), lower_floor.begin(), lower_floor.end());
  const auto covered = classifyGround(contradicted, obstacles, plane, camera);
  assert(std::count(covered.edges.begin(), covered.edges.end(), GroundGrid::blocked) == 0);

  auto one_ray = near_floor;
  one_ray.insert(one_ray.end(), 30, GroundPoint{1.90f, 0.005f, -0.20f});
  const auto no_cluster = classifyGround(one_ray, obstacles, plane, camera);
  assert(std::count(no_cluster.edges.begin(), no_cluster.edges.end(), GroundGrid::blocked) == 0);

  const auto no_plane = classifyGround(stepped, obstacles, std::nullopt, camera);
  assert(std::count(no_plane.state.begin(), no_plane.state.end(), GroundGrid::traversable) == 0);
  assert(std::count(no_plane.edges.begin(), no_plane.edges.end(), GroundGrid::blocked) == 0);
  assert(no_plane.state[no_plane.cell(0.72f, 0.1f)] == GroundGrid::blocked);
  const auto no_sensor = classifyGround(stepped, obstacles, plane, std::nullopt);
  assert(std::count(no_sensor.edges.begin(), no_sensor.edges.end(), GroundGrid::blocked) == 0);
  assert(GroundGrid::cell(nan, 0) == -1);
}
