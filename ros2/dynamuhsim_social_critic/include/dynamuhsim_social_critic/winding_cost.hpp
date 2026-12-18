// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/include/social_mppi_critic/winding_cost.hpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs;
//          WindingIntent mang thêm vị trí người (hx, hy) cho bản đồ ý định / marker demo (không đổi chi phí).
// Chi phí topo theo số vòng cuốn (winding number) cho MPPI: thuần C++, không phụ thuộc ROS, để unit test.
//
// Theo Mavrogiannis et al., "Winding Through: Crowd Navigation via Topological Invariance", RA-L 2023:
//   x_k^i = p_i(t_k) - p_robot(t_k)  (vector từ robot tới người i, frame toàn cục)
//   lambda^i = (1 / 2pi) * sum_k dtheta_k,  dtheta_k = góc có dấu giữa x_k^i và x_{k+1}^i
//   lambda > 0: x quay ngược chiều kim đồng hồ (CCW) = hai bên đi lệch về PHẢI của mình (robot vòng sang phải)
//   lambda < 0: quay theo chiều kim đồng hồ (CW)    = robot vòng sang TRÁI.
//   Chi phí của bài báo (Eq. 6): J_p = -(1/n) sum_i (lambda^i)^2  -> thưởng TIẾN ĐỘ vượt, không quan tâm phía nào;
//   đổi phía giữa chừng làm |lambda| nhỏ lại nên tự bị phạt.
//
// Mở rộng cho repo này (không có trong bài báo, cần kiểm chứng thực nghiệm):
//   1. Phía ưu tiên sigma in {-1, 0, +1} cho mỗi người, suy từ ba tín hiệu ý định:
//        m: chiều quay mà chuyển động tương đối hiện tại sẽ tạo ra = dấu của khoảng lệch có hướng tại điểm gần nhất
//           D = r0 x v_rel / |v_rel| (r0: robot->người, v_rel = v_người(dự báo) - v_robot); người nhích ngang
//           hay đứng lệch khỏi đường đi của robot đều làm D khác 0,
//        y: hướng thân từ leg_pose_tracker (Gao et al. 2025) - thân xoay trước khi vận tốc đổi,
//        c: winding đã tích lũy thật trong quá khứ (robot đã bắt đầu vượt phía nào thì giữ phía đó).
//      S = clamp(g_m*m + g_y*conf_yaw*y + g_c*c, -1, 1); |S| < deadband -> không ép phía (chỉ còn J_p gốc).
//      Có trễ (hysteresis): chỉ đổi phía khi tín hiệu ngược vượt deadband + switch_hysteresis.
//   2. Phạt đi sai phía:  side_weight * kappa * min(max(0, -sigma*lambda) / lambda_ref, 1).
//      Hàm bản lề bão hòa: rollout PHANH (lambda ~ 0) gần như không bị phạt, nên khi người đổi hướng đột ngột
//      critic không ép robot vòng đường xa mà để phanh cạnh tranh được (giới hạn nêu trong mô tả hướng đi).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "dynamuhsim_social_critic/social_cost.hpp"

namespace dynamuhsim_social_critic
{

constexpr float kTwoPi = 6.28318530717958647692f;

// atan2 xấp xỉ (sai số tuyệt đối < 1e-4 rad), nhanh hơn std::atan2 nhiều trên ARM.
inline float fastAtan2(float y, float x)
{
  const float ax = std::fabs(x), ay = std::fabs(y);
  const float mx = std::max(ax, ay);
  if (mx < 1e-12f) {return 0.0f;}
  const float a = std::min(ax, ay) / mx;
  const float s = a * a;
  float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  if (ay > ax) {r = 1.57079637f - r;}
  if (x < 0.0f) {r = 3.14159274f - r;}
  return y < 0.0f ? -r : r;
}

// Góc có dấu từ vector (x0, y0) sang (x1, y1), trong (-pi, pi].
inline float signedAngle(float x0, float y0, float x1, float y1)
{
  return fastAtan2(x0 * y1 - y0 * x1, x0 * x1 + y0 * y1);
}

inline float wrapPi(float a)
{
  while (a > 3.14159265f) {a -= kTwoPi;}
  while (a < -3.14159265f) {a += kTwoPi;}
  return a;
}

struct WindingParams
{
  float progress_weight{1.0f};   // a_p: thưởng -(lambda/lambda_ref)^2 (Eq. 6 của bài báo, đã chuẩn hóa)
  float side_weight{4.0f};       // phạt đi ngược phía ý định (mở rộng)
  float lambda_ref{0.25f};       // vòng; 0.25 = robot quét 90 độ quanh người trong horizon
  float max_progress_ratio{2.0f};// kẹp |lambda|/lambda_ref để thưởng tiến độ không áp đảo GoalCritic
  float active_radius{4.0f};     // chỉ xét người trong bán kính này
  float behind_margin{0.3f};     // người nằm sau robot quá khoảng này (theo hướng thân) coi như đã vượt
  float min_mode_weight{0.1f};
  int stride{4};
  float min_clearance{0.45f};    // rollout đi gần người hơn mức này: winding không xác định (xuyên qua người)
                                 // -> không thưởng tiến độ; va chạm do SocialPredictionCritic phạt                 // lấy mẫu góc mỗi `stride` bước MPPI (56 bước -> 14 điểm)
  // Ý định
  float motion_gain{1.0f};
  float miss_scale{0.5f};            // m: |D| tại đó tín hiệu chuyển động bão hòa
  float min_rel_speed{0.15f};        // m/s: tốc độ tương đối nhỏ hơn -> không có tín hiệu chuyển động
  float motion_horizon{1.2f};        // s: vận tốc người lấy trung bình trên đoạn dự báo đầu này
  float yaw_gain{1.0f};
  float yaw_saturation{0.35f};       // rad (~20 độ): thân lệch bấy nhiêu so với hướng nhìn robot là bão hòa
  float yaw_facing_cos{0.5f};        // chỉ dùng yaw khi người quay mặt về phía robot trong +-60 độ
  float yaw_max_std{0.6f};           // rad; yaw_std >= giá trị này -> tin cậy 0
  float commit_gain{1.0f};
  float commit_lambda_scale{0.06f};  // winding đã xảy ra (vòng) tại đó cam kết bão hòa
  float deadband{0.15f};
  float switch_hysteresis{0.3f};
};

struct WindingHuman
{
  uint32_t id{0};
  std::vector<Mode> modes;  // cùng định dạng với SocialPredictionCritic
  bool has_yaw{false};
  float yaw{0.0f};
  float yaw_std{1.0f};
};

struct WindingIntent
{
  uint32_t id{0};
  int sigma{0};          // +1 CCW (robot vòng phải), -1 CW (robot vòng trái), 0 chưa rõ
  float kappa{0.0f};     // độ tin cậy [0, 1]
  float score{0.0f};     // S trước trễ
  float motion{0.0f}, yaw{0.0f}, commit{0.0f};
  float lambda_past{0.0f};
  float hx{0.0f}, hy{0.0f};  // vị trí người hiện tại (frame toàn cục), cho bản đồ ý định / marker
};

class WindingCostModel
{
public:
  explicit WindingCostModel(const WindingParams & p = WindingParams())
  : p_(p) {}

  const WindingParams & params() const {return p_;}
  void setParams(const WindingParams & p) {p_ = p;}
  void reset() {state_.clear();}

  // Chuẩn bị cho một chu kỳ score(). (rx, ry, ryaw): tư thế robot hiện tại, cùng frame với dự báo.
  // age, model_dt, T: như SocialCostModel. Trạng thái cam kết (winding quá khứ) được giữ giữa các lần gọi.
  // (rvx, rvy): vận tốc robot hiện tại trong frame toàn cục (cho tín hiệu chuyển động tương đối).
  bool prepare(
    const std::vector<WindingHuman> & humans, float age, float model_dt, size_t T,
    float rx, float ry, float ryaw, float rvx = 0.0f, float rvy = 0.0f)
  {
    T_ = T;
    humans_.clear();
    intents_.clear();
    rx_ = rx;
    ry_ = ry;
    const size_t stride = static_cast<size_t>(std::max(p_.stride, 1));
    idx_.clear();
    for (size_t j = stride - 1; j < T; j += stride) {idx_.push_back(j);}
    if (T > 0 && (idx_.empty() || idx_.back() != T - 1)) {idx_.push_back(T - 1);}

    const float hc = std::cos(ryaw), hs = std::sin(ryaw);
    std::unordered_map<uint32_t, State> next;
    for (const auto & h : humans) {
      // Vị trí hiện tại = trung bình theo trọng số của x[0] (các mode chung điểm đầu).
      const Mode * m0 = nullptr;
      for (const auto & m : h.modes) {
        if (m.x.size() >= 2 && m.x.size() == m.y.size() && m.dt > 0.0f &&
          (!m0 || m.weight > m0->weight)) {m0 = &m;}
      }
      if (!m0) {continue;}
      const float h0x = interpAt(m0->x, age / m0->dt), h0y = interpAt(m0->y, age / m0->dt);
      const float dx = h0x - rx, dy = h0y - ry;
      const float dist = std::hypot(dx, dy);
      if (dist > p_.active_radius || dist < 1e-3f) {continue;}
      if (dx * hc + dy * hs < -p_.behind_margin) {continue;}  // đã vượt qua: bỏ, xóa cam kết

      SampledHuman sh;
      sh.x0 = dx;
      sh.y0 = dy;
      float wsum = 0.0f;
      float hvx = 0.0f, hvy = 0.0f;  // vận tốc người trung bình theo mode
      for (const auto & m : h.modes) {
        if (m.x.size() < 2 || m.x.size() != m.y.size() || m.dt <= 0.0f) {continue;}
        if (m.weight < p_.min_mode_weight && &m != m0) {continue;}
        SampledMode s;
        s.w = m.weight;
        s.hx.resize(idx_.size());
        s.hy.resize(idx_.size());
        for (size_t k = 0; k < idx_.size(); ++k) {
          const float u = (age + static_cast<float>(idx_[k] + 1) * model_dt) / m.dt;
          s.hx[k] = interpAt(m.x, u);
          s.hy[k] = interpAt(m.y, u);
        }
        const float u1 = (age + p_.motion_horizon) / m.dt, u0 = age / m.dt;
        hvx += s.w * (interpAt(m.x, u1) - interpAt(m.x, u0)) / p_.motion_horizon;
        hvy += s.w * (interpAt(m.y, u1) - interpAt(m.y, u0)) / p_.motion_horizon;
        wsum += s.w;
        sh.modes.push_back(std::move(s));
      }
      if (sh.modes.empty() || wsum <= 0.0f) {continue;}
      for (auto & s : sh.modes) {s.w /= wsum;}
      hvx /= wsum;
      hvy /= wsum;

      // Trạng thái cam kết: tích lũy winding thật giữa các chu kỳ.
      State st;
      const auto it = state_.find(h.id);
      const float theta = std::atan2(dy, dx);
      if (it != state_.end()) {
        st = it->second;
        st.lambda_past += wrapPi(theta - st.theta) / kTwoPi;
      }
      st.theta = theta;

      WindingIntent in;
      in.id = h.id;
      in.hx = h0x;
      in.hy = h0y;
      {
        const float vx = hvx - rvx, vy = hvy - rvy;
        const float vr = std::hypot(vx, vy);
        if (vr > p_.min_rel_speed) {
          const float miss = (dx * vy - dy * vx) / vr;  // > 0: quay CCW
          in.motion = std::clamp(miss / p_.miss_scale, -1.0f, 1.0f);
        }
      }
      if (h.has_yaw) {
        const float ux = dx / dist, uy = dy / dist;   // robot -> người
        const float yc = std::cos(h.yaw), ys = std::sin(h.yaw);
        const float facing = -(ux * yc + uy * ys);    // cos góc giữa hướng thân và hướng về robot
        const float conf = std::clamp(1.0f - h.yaw_std / p_.yaw_max_std, 0.0f, 1.0f);
        if (facing > p_.yaw_facing_cos && conf > 0.0f) {
          // Dấu của (robot->người) x (hướng thân) = chiều quay người đang tự tạo ra.
          const float cr = ux * ys - uy * yc;
          in.yaw = conf * std::clamp(cr / std::sin(p_.yaw_saturation), -1.0f, 1.0f);
        }
      }
      in.commit = std::clamp(st.lambda_past / p_.commit_lambda_scale, -1.0f, 1.0f);
      in.lambda_past = st.lambda_past;
      in.score = std::clamp(
        p_.motion_gain * in.motion + p_.yaw_gain * in.yaw + p_.commit_gain * in.commit, -1.0f, 1.0f);

      // Trễ: giữ phía cũ trừ khi tín hiệu ngược đủ mạnh.
      const int want = std::fabs(in.score) >= p_.deadband ? (in.score > 0.0f ? 1 : -1) : 0;
      if (st.sigma != 0 && want != st.sigma) {
        const float against = -static_cast<float>(st.sigma) * in.score;  // > 0 nếu tín hiệu chống phía cũ
        if (against > p_.deadband + p_.switch_hysteresis) {
          st.sigma = want;
          in.kappa = std::fabs(in.score);
        } else {
          in.kappa = std::clamp(p_.switch_hysteresis - against, 0.0f, 1.0f);
        }
      } else {
        st.sigma = want;
        in.kappa = want != 0 ? std::fabs(in.score) : 0.0f;
      }
      in.sigma = st.sigma;
      if (in.sigma == 0) {in.kappa = 0.0f;}
      sh.sigma = static_cast<float>(in.sigma);
      sh.kappa = in.kappa;

      next[h.id] = st;
      intents_.push_back(in);
      humans_.push_back(std::move(sh));
    }
    state_.swap(next);  // người biến mất / đã vượt qua -> quên cam kết
    return !humans_.empty();
  }

  // Winding (vòng) của rollout (xs, ys: T phần tử) so với mode s của người i. Dùng cho test và debug.
  // min_d2 (tùy chọn): bình phương khoảng cách nhỏ nhất robot-người trên các điểm lấy mẫu.
  float lambda(
    size_t i, size_t mode, const float * xs, const float * ys, float * min_d2 = nullptr) const
  {
    const auto & sh = humans_[i];
    const auto & s = sh.modes[mode];
    float px = sh.x0, py = sh.y0, lam = 0.0f;
    float md2 = px * px + py * py;
    for (size_t k = 0; k < idx_.size(); ++k) {
      const size_t j = idx_[k];
      const float qx = s.hx[k] - xs[j], qy = s.hy[k] - ys[j];
      lam += signedAngle(px, py, qx, qy);
      md2 = std::min(md2, qx * qx + qy * qy);
      px = qx;
      py = qy;
    }
    if (min_d2) {*min_d2 = md2;}
    return lam / kTwoPi;
  }

  float trajectoryCost(const float * xs, const float * ys) const
  {
    if (humans_.empty()) {return 0.0f;}
    const float inv_ref = 1.0f / p_.lambda_ref;
    float c = 0.0f;
    for (size_t i = 0; i < humans_.size(); ++i) {
      const auto & sh = humans_[i];
      for (size_t m = 0; m < sh.modes.size(); ++m) {
        float md2 = 0.0f;
        const float r = lambda(i, m, xs, ys, &md2) * inv_ref;
        float ci = 0.0f;
        if (md2 >= p_.min_clearance * p_.min_clearance) {
          const float rp = std::min(std::fabs(r), p_.max_progress_ratio);
          ci = -p_.progress_weight * rp * rp;
        }
        if (sh.sigma != 0.0f) {
          ci += p_.side_weight * sh.kappa * std::min(std::max(-sh.sigma * r, 0.0f), 1.0f);
        }
        c += sh.modes[m].w * ci;
      }
    }
    return c / static_cast<float>(humans_.size());
  }

  size_t numHumans() const {return humans_.size();}
  const std::vector<WindingIntent> & intents() const {return intents_;}

private:
  struct SampledMode
  {
    float w{1.0f};
    std::vector<float> hx, hy;  // tại các chỉ số idx_
  };
  struct SampledHuman
  {
    float x0{0.0f}, y0{0.0f};   // người - robot tại thời điểm hiện tại
    float sigma{0.0f}, kappa{0.0f};
    std::vector<SampledMode> modes;
  };
  struct State
  {
    float theta{0.0f};
    float lambda_past{0.0f};
    int sigma{0};
  };

  WindingParams p_;
  size_t T_{0};
  float rx_{0.0f}, ry_{0.0f};
  std::vector<size_t> idx_;
  std::vector<SampledHuman> humans_;
  std::vector<WindingIntent> intents_;
  std::unordered_map<uint32_t, State> state_;
};

}  // namespace dynamuhsim_social_critic
