#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "dynamuhsim_perception/types.hpp"

namespace dynamuhsim_perception
{

/**
 * @brief Lightweight rolling 2D free-space and static-background grid in the odom frame.
 *
 * Tracks whether each 0.15 m cell has been traversed as free space or persistently hit
 * as static architecture so shadow-chopped wall segments cannot spawn phantom objects.
 */
class LocalOccupancyGrid
{
public:
  static constexpr std::size_t kDim = 128U;  // 128 x 0.15 m = 19.2 m rolling window
  static constexpr double kResolution = 0.15;

  LocalOccupancyGrid()
  {
    reset();
  }

  void reset()
  {
    frame_count_ = 0U;
    for (auto & c : cells_) {
      c = Cell{};
    }
  }

  std::uint32_t frame_count() const { return frame_count_; }

  void update(const Pose2D & sensor_odom, const std::vector<Point2D> & points_odom)
  {
    frame_count_ += 1U;
    const double step = kResolution * 0.85;
    for (const auto & pt : points_odom) {
      const double origin_x = std::isfinite(pt.origin_x) ? pt.origin_x : sensor_odom.x;
      const double origin_y = std::isfinite(pt.origin_y) ? pt.origin_y : sensor_odom.y;
      const double dx = pt.x - origin_x;
      const double dy = pt.y - origin_y;
      const double dist = std::hypot(dx, dy);
      if (dist < 0.20) {
        continue;
      }
      const double ux = dx / dist;
      const double uy = dy / dist;

      // Raycast free space up to 0.22 m before the endpoint hit.
      const double free_end = dist - 0.22;
      int prev_gx = 0;
      int prev_gy = 0;
      bool has_prev = false;
      for (double s = step; s <= free_end; s += step) {
        const int gx = to_grid(origin_x + s * ux);
        const int gy = to_grid(origin_y + s * uy);
        if (has_prev && gx == prev_gx && gy == prev_gy) {
          continue;
        }
        prev_gx = gx;
        prev_gy = gy;
        has_prev = true;
        auto & cell = touch_cell(gx, gy);
        if (cell.last_free != frame_count_) {
          cell.last_free = frame_count_;
          if (cell.free_hits < 25U) {
            cell.free_hits += 1U;
          }
          if (cell.occ_hits > 0U) {
            cell.occ_hits -= 1U;
          }
        }
      }

      const int end_gx = to_grid(pt.x);
      const int end_gy = to_grid(pt.y);
      auto & end_cell = touch_cell(end_gx, end_gy);
      if (end_cell.last_hit != frame_count_) {
        end_cell.last_hit = frame_count_;
        if (end_cell.occ_hits < 25U) {
          end_cell.occ_hits += 1U;
        }
        if (end_cell.free_hits > 0U) {
          end_cell.free_hits -= 1U;
        }
      }
    }
  }

  void annotate(std::vector<ClusterDetection> & detections) const
  {
    // Wait a few scans for background occupancy/free-space evidence to build.
    if (frame_count_ < 4U) {
      return;
    }
    for (auto & det : detections) {
      if (det.points.empty()) {
        continue;
      }
      std::size_t free_cnt = 0U;
      std::size_t bg_cnt = 0U;
      for (const auto & p : det.points) {
        const int gx = to_grid(p.first);
        const int gy = to_grid(p.second);
        const auto * center = find_cell(gx, gy);
        const std::uint8_t c_free = center && frame_count_ - center->last_free <= kEvidenceTtlScans ?
          center->free_hits : 0U;
        if (c_free >= 2U) {
          free_cnt += 1U;
        } else {
          // Check 3x3 neighborhood for persistent background occupancy (absorbs small odom drift).
          std::uint8_t max_occ = 0U;
          std::uint8_t max_free = 0U;
          for (int ox = -1; ox <= 1; ++ox) {
            for (int oy = -1; oy <= 1; ++oy) {
              const auto * nb = find_cell(gx + ox, gy + oy);
              if (nb && frame_count_ - nb->last_hit <= kEvidenceTtlScans) {
                max_occ = std::max(max_occ, nb->occ_hits);
              }
              if (nb && frame_count_ - nb->last_free <= kEvidenceTtlScans) {
                max_free = std::max(max_free, nb->free_hits);
              }
            }
          }
          if (max_free >= 3U) {
            free_cnt += 1U;
          } else if (max_occ >= 4U) {
            bg_cnt += 1U;
          }
        }
      }
      const double n = static_cast<double>(det.points.size());
      det.in_free_space = (static_cast<double>(free_cnt) / n) >= 0.35;
      det.on_static_background = !det.in_free_space && ((static_cast<double>(bg_cnt) / n) >= 0.60);
    }
  }

private:
  struct Cell
  {
    std::int32_t gx{0};
    std::int32_t gy{0};
    std::uint8_t free_hits{0};
    std::uint8_t occ_hits{0};
    bool valid{false};
    std::uint32_t last_hit{0};
    std::uint32_t last_free{0};
  };

  static constexpr std::uint32_t kEvidenceTtlScans = 40U;

  static int to_grid(double coord_m)
  {
    return static_cast<int>(std::floor(coord_m / kResolution));
  }

  static std::size_t slot_index(int gx, int gy)
  {
    const std::size_t ix = static_cast<std::size_t>(gx) & (kDim - 1U);
    const std::size_t iy = static_cast<std::size_t>(gy) & (kDim - 1U);
    return (iy * kDim) + ix;
  }

  Cell & touch_cell(int gx, int gy)
  {
    auto & cell = cells_[slot_index(gx, gy)];
    if (!cell.valid || cell.gx != gx || cell.gy != gy) {
      cell = Cell{gx, gy, 0U, 0U, true};
    }
    if (frame_count_ - cell.last_hit > kEvidenceTtlScans) {
      cell.occ_hits = 0;
    }
    if (frame_count_ - cell.last_free > kEvidenceTtlScans) {
      cell.free_hits = 0;
    }
    return cell;
  }

  const Cell * find_cell(int gx, int gy) const
  {
    const auto & cell = cells_[slot_index(gx, gy)];
    if (cell.valid && cell.gx == gx && cell.gy == gy) {
      return &cell;
    }
    return nullptr;
  }

  std::array<Cell, kDim * kDim> cells_{};
  std::uint32_t frame_count_{0U};
};

}  // namespace dynamuhsim_perception
