#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include "mecanum_social_grid/msg/timed_grid.hpp"

namespace social_grid
{
using Grid = mecanum_social_grid::msg::TimedGrid;

inline double horizon(const Grid & g)
{
  return 12.0 * g.step_ns * 1.e-9;
}

inline bool valid(const Grid & g)
{
  return (g.step_ns == 100000000u || g.step_ns == 200000000u || g.step_ns == 400000000u) &&
         g.width >= 2 && g.height >= 2 && g.width <= 1024 && g.height <= 1024 &&
         g.data.size() == 13u * g.width * g.height &&
         std::isfinite(g.origin_x) && std::isfinite(g.origin_y) &&
         g.resolution >= 0.01f && g.resolution <= 1.f &&
         g.cost_scale >= 1.f && g.cost_scale <= 12.f &&
         g.header.stamp.sec >= 0 && g.header.stamp.nanosec < 1000000000u &&
         (g.header.stamp.sec || g.header.stamp.nanosec) &&
         std::all_of(g.data.begin(), g.data.end(), [](uint8_t c) {return c <= 100;});
}

// Interpolate at cell centers and between two adjacent observation-relative times.
inline float sample(const Grid & g, double x, double y, double seconds)
{
  const double gx = (x - g.origin_x) / g.resolution - 0.5;
  const double gy = (y - g.origin_y) / g.resolution - 0.5;
  if (!(gx >= -0.5 && gy >= -0.5 && gx < g.width - 0.5 && gy < g.height - 0.5 &&
    g.step_ns && seconds >= 0. && seconds <= horizon(g) + 1.e-6))
  {
    return 0.f;
  }
  const double u = std::clamp(gx, 0., g.width - 1.);
  const double v = std::clamp(gy, 0., g.height - 1.);
  const double t = std::min(seconds * 1.e9 / g.step_ns, 12.);
  const auto i = static_cast<size_t>(u);
  const auto j = static_cast<size_t>(v);
  const auto k = static_cast<size_t>(t);
  auto plane = [&](size_t index) {
      const auto p = g.data.data() + (index * g.height + j) * g.width + i;
      const size_t dx = i + 1 < g.width ? 1 : 0;
      const size_t dy = j + 1 < g.height ? g.width : 0;
      const auto a = p[0] + (p[dx] - p[0]) * (u - i);
      const auto b = p[dy] + (p[dy + dx] - p[dy]) * (u - i);
      return a + (b - a) * (v - j);
    };
  const auto a = plane(k);
  return static_cast<float>(g.cost_scale * (k == 12 ? a : a + (plane(k + 1) - a) * (t - k)) / 100.);
}
}  // namespace social_grid
