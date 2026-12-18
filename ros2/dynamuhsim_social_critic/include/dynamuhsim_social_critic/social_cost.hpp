// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/include/social_mppi_critic/social_cost.hpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs.
// Hàm chi phí xã hội theo thời gian cho MPPI: thuần C++, không phụ thuộc ROS, để unit test được.
//
// Với mỗi quỹ đạo mẫu b của MPPI, tại bước j (thời điểm tau_j = age + (j+1)*dt), so vị trí robot
// với vị trí người được DỰ BÁO TẠI CÙNG THỜI ĐIỂM (không gộp mất chiều thời gian như costmap):
//   - Va chạm: hợp các mode có trọng số >= w_min, nới bán kính bằng conformal q(tau).
//   - Vùng cá nhân: Gaussian bất đối xứng theo hướng đi của người (Kirby 2010), phía trước kéo dài
//     theo tốc độ (cùng tinh thần PGIF-MPPI 2026), khoảng cách được trừ bớt q(tau).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace dynamuhsim_social_critic
{

struct SocialCostParams
{
  float weight{10.0f};               // lambda, nhân vào toàn bộ chi phí (đã chia cho số bước T)
  float collision_cost{50.0f};       // C_col cho mỗi bước có va chạm
  float collision_distance{0.525f};  // r_robot + r_human + margin
  float min_mode_weight{0.1f};       // mode nhẹ hơn không được tính va chạm (khớp conformal)
  float sigma_front{0.6f};           // sigma phía trước người khi đứng yên (m)
  float sigma_front_speed_gain{0.5f};// cộng thêm sigma_front theo tốc độ (s)
  float sigma_rear{0.45f};
  float sigma_side{0.45f};
  float discount{0.98f};             // chiết khấu mỗi bước MPPI cho phần tiện nghi
  float no_discount_time{1.5f};      // phần va chạm không chiết khấu trong khoảng thời gian này (s)
  float active_radius{5.0f};         // bỏ qua người ở xa hơn khoảng này so với robot hiện tại
  float max_conformal_radius{1.0f};
  float cutoff_distance{3.0f};       // bỏ qua cặp điểm xa hơn cutoff + q
};

struct Mode
{
  float weight{1.0f};
  float dt{0.4f};
  std::vector<float> x;  // x[0] = hiện tại
  std::vector<float> y;
};

struct Human
{
  std::vector<Mode> modes;
};

// Nội suy tuyến tính v tại chỉ số thực u (kẹp vào biên, không ngoại suy).
inline float interpAt(const std::vector<float> & v, float u)
{
  if (v.empty()) {return 0.0f;}
  if (v.size() == 1) {return v[0];}
  const float uc = std::max(u, 0.0f);
  const size_t k = std::min(static_cast<size_t>(uc), v.size() - 2);
  const float a = std::clamp(uc - static_cast<float>(k), 0.0f, 1.0f);
  return v[k] + a * (v[k + 1] - v[k]);
}

class SocialCostModel
{
public:
  explicit SocialCostModel(const SocialCostParams & p = SocialCostParams())
  : p_(p) {}

  const SocialCostParams & params() const {return p_;}
  void setParams(const SocialCostParams & p) {p_ = p;}

  // Chuẩn bị các mảng mẫu theo lưới thời gian của MPPI. Gọi một lần cho mỗi chu kỳ score().
  //   humans: dự báo (frame trùng với frame của quỹ đạo MPPI)
  //   q: bán kính conformal theo lưới q_dt (q[0] = 0); có thể rỗng
  //   age: now - stamp của dự báo (s); model_dt, T: thông số MPPI
  //   rx, ry: vị trí robot hiện tại
  // Trả về false nếu không có người nào cần xét.
  bool prepare(
    const std::vector<Human> & humans, const std::vector<float> & q, float q_dt,
    float age, float model_dt, size_t T, float rx, float ry)
  {
    T_ = T;
    sampled_.clear();
    q_.assign(T, 0.0f);
    disc_.assign(T, 1.0f);
    disc_col_.assign(T, 1.0f);
    for (size_t j = 0; j < T; ++j) {
      const float tau = age + static_cast<float>(j + 1) * model_dt;
      if (!q.empty() && q_dt > 0.0f) {
        q_[j] = std::clamp(interpAt(q, tau / q_dt), 0.0f, p_.max_conformal_radius);
      }
      disc_[j] = std::pow(p_.discount, static_cast<float>(j));
      disc_col_[j] = (tau <= p_.no_discount_time) ? 1.0f : disc_[j];
    }
    for (const auto & h : humans) {
      std::vector<SampledMode> modes;
      for (const auto & m : h.modes) {
        if (m.x.size() < 2 || m.x.size() != m.y.size() || m.dt <= 0.0f) {continue;}
        if (std::hypot(m.x[0] - rx, m.y[0] - ry) > p_.active_radius) {continue;}
        SampledMode s;
        s.w = m.weight;
        s.col = m.weight >= p_.min_mode_weight;
        s.hx.resize(T); s.hy.resize(T); s.c.resize(T); s.s.resize(T); s.sf.resize(T);
        const size_t K = m.x.size();
        for (size_t j = 0; j < T; ++j) {
          const float u = (age + static_cast<float>(j + 1) * model_dt) / m.dt;
          s.hx[j] = interpAt(m.x, u);
          s.hy[j] = interpAt(m.y, u);
          const size_t k = std::min(static_cast<size_t>(std::max(u, 0.0f)), K - 2);
          const float vx = (m.x[k + 1] - m.x[k]) / m.dt;
          const float vy = (m.y[k + 1] - m.y[k]) / m.dt;
          const float speed = std::hypot(vx, vy);
          const float th = speed > 1e-3f ? std::atan2(vy, vx) : 0.0f;
          s.c[j] = std::cos(th);
          s.s[j] = std::sin(th);
          // Người đứng yên: vùng đối xứng (sigma_front = sigma_rear).
          s.sf[j] = speed > 0.1f ? p_.sigma_front + p_.sigma_front_speed_gain * speed : p_.sigma_rear;
        }
        modes.push_back(std::move(s));
      }
      if (!modes.empty()) {sampled_.push_back(std::move(modes));}
    }
    return !sampled_.empty();
  }

  // Chi phí của một quỹ đạo robot (xs, ys có T phần tử, cùng lưới với prepare()).
  float trajectoryCost(const float * xs, const float * ys) const
  {
    const float inv2ss = 1.0f / (2.0f * p_.sigma_side * p_.sigma_side);
    float c = 0.0f;
    for (const auto & modes : sampled_) {
      for (size_t j = 0; j < T_; ++j) {
        const float qj = q_[j];
        const float rc = p_.collision_distance + qj;
        const float cut = p_.cutoff_distance + qj;
        bool hit = false;
        for (const auto & s : modes) {
          const float dx = xs[j] - s.hx[j];
          const float dy = ys[j] - s.hy[j];
          const float d2 = dx * dx + dy * dy;
          if (d2 > cut * cut) {continue;}
          const float d = std::sqrt(d2);
          if (s.col && d < rc) {hit = true;}
          const float shrink = d > 1e-3f ? std::max(d - qj, 0.0f) / d : 0.0f;
          const float al = (dx * s.c[j] + dy * s.s[j]) * shrink;   // dọc hướng đi của người
          const float la = (-dx * s.s[j] + dy * s.c[j]) * shrink;  // ngang
          const float sa = al > 0.0f ? s.sf[j] : p_.sigma_rear;
          c += s.w * disc_[j] * std::exp(-al * al / (2.0f * sa * sa) - la * la * inv2ss);
        }
        if (hit) {c += p_.collision_cost * disc_col_[j];}
      }
    }
    return T_ > 0 ? p_.weight * c / static_cast<float>(T_) : 0.0f;
  }

  size_t numHumans() const {return sampled_.size();}
  const std::vector<float> & radii() const {return q_;}

private:
  struct SampledMode
  {
    float w{1.0f};
    bool col{true};
    std::vector<float> hx, hy, c, s, sf;
  };

  SocialCostParams p_;
  size_t T_{0};
  std::vector<std::vector<SampledMode>> sampled_;
  std::vector<float> q_, disc_, disc_col_;
};

}  // namespace dynamuhsim_social_critic
