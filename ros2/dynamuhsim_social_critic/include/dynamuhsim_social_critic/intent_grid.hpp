// Bản đồ chiếm dụng theo Ý ĐỊNH của người, vẽ từ kết quả của WindingCostModel (thuần C++, không ROS, để unit test).
// Dùng cho demo / debug: thấy ngay critic đánh giá người sắp đi về phía nào và robot chọn vượt phía nào.
//
// Quy ước (theo winding_cost.hpp, "trái/phải" tính theo hướng đi của ROBOT):
//   sigma = +1 : winding CCW = robot vòng sang PHẢI  -> người được cho là sẽ đi về bên TRÁI của robot
//   sigma = -1 : winding CW  = robot vòng sang TRÁI  -> người sẽ đi về bên PHẢI của robot
//   sigma =  0 : chưa rõ (|S| < deadband), không ép phía
// Ô lưới (0..100, kiểu nav_msgs/OccupancyGrid):
//   thân người hiện tại           100
//   vùng người sắp đi tới (lobe)  40 + 60 * kappa  (chỉ khi sigma != 0)
//   quỹ đạo dự báo (CVM)          path_value
//   còn lại                       0 (trống)
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "dynamuhsim_social_critic/winding_cost.hpp"

namespace dynamuhsim_social_critic
{

struct IntentGridParams
{
  float size{6.0f};           // m, lưới vuông tâm tại robot
  float resolution{0.05f};    // m/ô
  float person_radius{0.30f};
  float lobe_shift{0.50f};    // m, tâm vùng ý định lệch ngang khỏi người
  float lobe_radius{0.40f};
  float path_radius{0.12f};
  int8_t path_value{50};
  float pass_offset{0.70f};   // m, điểm robot vượt qua (cho marker), lệch ngang về phía ngược lại
};

struct IntentPath
{
  std::vector<float> x, y;    // các điểm dự báo (frame toàn cục)
};

struct IntentGrid
{
  float origin_x{0.0f}, origin_y{0.0f}, resolution{0.05f};
  uint32_t width{0}, height{0};
  std::vector<int8_t> data;   // hàng theo y, cột theo x (như OccupancyGrid)
};

// Pháp tuyến TRÁI của hướng robot.
inline void leftNormal(float ryaw, float & nx, float & ny)
{
  nx = -std::sin(ryaw);
  ny = std::cos(ryaw);
}

// Tâm vùng người sắp đi tới (sigma = +1 -> bên trái robot).
inline void lobeCenter(const WindingIntent & in, float ryaw, const IntentGridParams & p, float & cx, float & cy)
{
  float nx, ny;
  leftNormal(ryaw, nx, ny);
  cx = in.hx + static_cast<float>(in.sigma) * p.lobe_shift * nx;
  cy = in.hy + static_cast<float>(in.sigma) * p.lobe_shift * ny;
}

// Điểm robot vượt qua người (phía ngược với vùng ý định).
inline void passPoint(const WindingIntent & in, float ryaw, const IntentGridParams & p, float & px, float & py)
{
  float nx, ny;
  leftNormal(ryaw, nx, ny);
  px = in.hx - static_cast<float>(in.sigma) * p.pass_offset * nx;
  py = in.hy - static_cast<float>(in.sigma) * p.pass_offset * ny;
}

// "RIGHT" / "LEFT" / "?" : phía ROBOT vượt.
inline const char * robotPassSide(int sigma)
{
  return sigma > 0 ? "RIGHT" : (sigma < 0 ? "LEFT" : "?");
}

// "LEFT" / "RIGHT" / "?" : phía NGƯỜI sắp đi tới (theo hướng robot).
inline const char * personIntentSide(int sigma)
{
  return sigma > 0 ? "LEFT" : (sigma < 0 ? "RIGHT" : "?");
}

inline void paintDisk(IntentGrid & g, float cx, float cy, float r, int8_t value)
{
  if (g.width == 0 || g.height == 0 || r <= 0.0f) {return;}
  const int i0 = static_cast<int>(std::floor((cx - r - g.origin_x) / g.resolution));
  const int i1 = static_cast<int>(std::floor((cx + r - g.origin_x) / g.resolution));
  const int j0 = static_cast<int>(std::floor((cy - r - g.origin_y) / g.resolution));
  const int j1 = static_cast<int>(std::floor((cy + r - g.origin_y) / g.resolution));
  const float r2 = r * r;
  for (int j = std::max(j0, 0); j <= std::min(j1, static_cast<int>(g.height) - 1); ++j) {
    const float y = g.origin_y + (static_cast<float>(j) + 0.5f) * g.resolution - cy;
    for (int i = std::max(i0, 0); i <= std::min(i1, static_cast<int>(g.width) - 1); ++i) {
      const float x = g.origin_x + (static_cast<float>(i) + 0.5f) * g.resolution - cx;
      if (x * x + y * y > r2) {continue;}
      auto & c = g.data[static_cast<size_t>(j) * g.width + static_cast<size_t>(i)];
      c = std::max(c, value);
    }
  }
}

inline int8_t cellAt(const IntentGrid & g, float x, float y)
{
  const int i = static_cast<int>(std::floor((x - g.origin_x) / g.resolution));
  const int j = static_cast<int>(std::floor((y - g.origin_y) / g.resolution));
  if (i < 0 || j < 0 || i >= static_cast<int>(g.width) || j >= static_cast<int>(g.height)) {return -1;}
  return g.data[static_cast<size_t>(j) * g.width + static_cast<size_t>(i)];
}

// paths[k] ứng với intents[k] (có thể rỗng). Lưới căn theo trục toàn cục, gốc làm tròn theo ô để không rung.
inline IntentGrid paintIntentGrid(
  float rx, float ry, float ryaw, const std::vector<WindingIntent> & intents,
  const std::vector<IntentPath> & paths, const IntentGridParams & p)
{
  IntentGrid g;
  g.resolution = std::max(p.resolution, 0.01f);
  const uint32_t n = static_cast<uint32_t>(std::max(1.0f, std::round(p.size / g.resolution)));
  g.width = g.height = n;
  g.origin_x = std::floor((rx - 0.5f * p.size) / g.resolution) * g.resolution;
  g.origin_y = std::floor((ry - 0.5f * p.size) / g.resolution) * g.resolution;
  g.data.assign(static_cast<size_t>(n) * n, 0);

  for (size_t k = 0; k < intents.size(); ++k) {
    const auto & in = intents[k];
    if (k < paths.size()) {
      const auto & ph = paths[k];
      for (size_t q = 0; q < std::min(ph.x.size(), ph.y.size()); ++q) {
        paintDisk(g, ph.x[q], ph.y[q], p.path_radius, p.path_value);
      }
    }
    if (in.sigma != 0) {
      float cx, cy;
      lobeCenter(in, ryaw, p, cx, cy);
      const float v = 40.0f + 60.0f * std::clamp(in.kappa, 0.0f, 1.0f);
      paintDisk(g, cx, cy, p.lobe_radius, static_cast<int8_t>(std::lround(v)));
    }
    paintDisk(g, in.hx, in.hy, p.person_radius, 100);
  }
  return g;
}

}  // namespace dynamuhsim_social_critic
