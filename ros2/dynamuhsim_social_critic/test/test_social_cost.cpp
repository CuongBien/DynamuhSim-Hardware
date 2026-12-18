// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/test/test_social_cost.cpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs.
#include <gtest/gtest.h>

#include <vector>

#include "dynamuhsim_social_critic/social_cost.hpp"

using dynamuhsim_social_critic::Human;
using dynamuhsim_social_critic::Mode;
using dynamuhsim_social_critic::SocialCostModel;
using dynamuhsim_social_critic::SocialCostParams;

namespace
{
constexpr float kDt = 0.05f;   // model_dt của MPPI
constexpr size_t kT = 56;      // time_steps

// Người đi thẳng theo +x với vận tốc v từ (x0, y0), lưới dự báo 0.4 s, 12 bước.
Human walker(float x0, float y0, float vx, float vy, float w = 1.0f)
{
  Mode m;
  m.weight = w;
  m.dt = 0.4f;
  for (int k = 0; k <= 12; ++k) {
    m.x.push_back(x0 + vx * 0.4f * k);
    m.y.push_back(y0 + vy * 0.4f * k);
  }
  Human h;
  h.modes.push_back(m);
  return h;
}

// Robot đi thẳng theo +x với vận tốc v.
void robotLine(float x0, float y0, float vx, float vy, std::vector<float> & xs, std::vector<float> & ys)
{
  xs.resize(kT);
  ys.resize(kT);
  for (size_t j = 0; j < kT; ++j) {
    const float t = (j + 1) * kDt;
    xs[j] = x0 + vx * t;
    ys[j] = y0 + vy * t;
  }
}
}  // namespace

TEST(SocialCost, FarHumanCostsNothing)
{
  SocialCostModel m;
  ASSERT_TRUE(m.prepare({walker(4.0f, 2.9f, 0.0f, 0.0f)}, {}, 0.4f, 0.0f, kDt, kT, 0.0f, 0.0f));
  std::vector<float> xs, ys;
  robotLine(-10.0f, -10.0f, 0.0f, 0.0f, xs, ys);
  EXPECT_FLOAT_EQ(m.trajectoryCost(xs.data(), ys.data()), 0.0f);
}

TEST(SocialCost, OutOfActiveRadiusIgnored)
{
  SocialCostModel m;
  EXPECT_FALSE(m.prepare({walker(9.0f, 0.0f, 0.0f, 0.0f)}, {}, 0.4f, 0.0f, kDt, kT, 0.0f, 0.0f));
}

// Tính chất cốt lõi: chi phí phụ thuộc THỜI GIAN. Robot đi qua đúng chỗ người sẽ có mặt,
// nhưng vào lúc người đã đi khỏi, thì không bị tính va chạm.
TEST(SocialCost, TimeIndexedCollision)
{
  SocialCostParams p;
  p.sigma_front = p.sigma_rear = p.sigma_side = 0.01f;  // tắt phần tiện nghi để chỉ xét va chạm
  p.sigma_front_speed_gain = 0.0f;
  SocialCostModel m(p);
  // Người cắt ngang: từ (1.0, -1.0) đi lên +y với 1 m/s, tới y = 0 sau 1 s.
  ASSERT_TRUE(m.prepare({walker(1.0f, -1.0f, 0.0f, 1.0f)}, {}, 0.4f, 0.0f, kDt, kT, 0.0f, 0.0f));
  std::vector<float> xs, ys;
  // Robot đi +x với 1 m/s: có mặt ở x = 1 lúc t = 1 s, đúng lúc người cũng ở đó.
  robotLine(0.0f, 0.0f, 1.0f, 0.0f, xs, ys);
  const float meet = m.trajectoryCost(xs.data(), ys.data());
  // Robot đứng chờ ở x = 0.3 (vẫn nằm trên đường người đi qua (1, *)? không, cách 0.7 m).
  robotLine(0.3f, 0.0f, 0.0f, 0.0f, xs, ys);
  const float wait = m.trajectoryCost(xs.data(), ys.data());
  // Robot tới x = 1 sau khi người đã đi qua (đi chậm, tới nơi lúc t = 2.5 s, người đã ở y = 1.5).
  robotLine(0.0f, 0.0f, 0.4f, 0.0f, xs, ys);
  const float late = m.trajectoryCost(xs.data(), ys.data());
  EXPECT_GT(meet, 0.0f);
  EXPECT_LT(wait, meet);
  EXPECT_LT(late, meet);
}

TEST(SocialCost, FrontIsWorseThanRear)
{
  SocialCostModel m;
  ASSERT_TRUE(m.prepare({walker(0.0f, 0.0f, 1.0f, 0.0f)}, {}, 0.4f, 0.0f, kDt, kT, 0.0f, 0.0f));
  std::vector<float> xs(kT), ys(kT);
  // Robot luôn đứng trước người 0.9 m (cùng tốc độ).
  for (size_t j = 0; j < kT; ++j) {xs[j] = 0.9f + (j + 1) * kDt; ys[j] = 0.0f;}
  const float front = m.trajectoryCost(xs.data(), ys.data());
  for (size_t j = 0; j < kT; ++j) {xs[j] = -0.9f + (j + 1) * kDt; ys[j] = 0.0f;}
  const float rear = m.trajectoryCost(xs.data(), ys.data());
  EXPECT_GT(front, rear);
}

TEST(SocialCost, ConformalRadiusEnlargesCollisionZone)
{
  SocialCostParams p;
  p.sigma_front = p.sigma_rear = p.sigma_side = 0.01f;
  p.sigma_front_speed_gain = 0.0f;
  SocialCostModel m(p);
  std::vector<float> xs, ys;
  robotLine(0.0f, 0.7f, 0.0f, 0.0f, xs, ys);  // đứng cách người đứng yên 0.7 m
  ASSERT_TRUE(m.prepare({walker(0.0f, 0.0f, 0.0f, 0.0f)}, {}, 0.4f, 0.0f, kDt, kT, 0.0f, 0.7f));
  const float without_q = m.trajectoryCost(xs.data(), ys.data());
  std::vector<float> q(13, 0.3f);
  q[0] = 0.0f;
  ASSERT_TRUE(m.prepare({walker(0.0f, 0.0f, 0.0f, 0.0f)}, q, 0.4f, 0.0f, kDt, kT, 0.0f, 0.7f));
  const float with_q = m.trajectoryCost(xs.data(), ys.data());
  EXPECT_FLOAT_EQ(without_q, 0.0f);
  EXPECT_GT(with_q, 0.0f);
}

TEST(SocialCost, LightModesDoNotTriggerCollision)
{
  SocialCostParams p;
  p.sigma_front = p.sigma_rear = p.sigma_side = 0.01f;
  p.sigma_front_speed_gain = 0.0f;
  SocialCostModel m(p);
  Human h = walker(0.0f, 0.0f, 0.0f, 0.0f, 0.05f);  // mode có trọng số < min_mode_weight
  std::vector<float> xs, ys;
  robotLine(0.0f, 0.2f, 0.0f, 0.0f, xs, ys);
  ASSERT_TRUE(m.prepare({h}, {}, 0.4f, 0.0f, kDt, kT, 0.0f, 0.2f));
  EXPECT_LT(m.trajectoryCost(xs.data(), ys.data()), 1.0f);
}

TEST(SocialCost, InterpClamps)
{
  std::vector<float> v{0.0f, 1.0f, 2.0f};
  EXPECT_FLOAT_EQ(dynamuhsim_social_critic::interpAt(v, -1.0f), 0.0f);
  EXPECT_FLOAT_EQ(dynamuhsim_social_critic::interpAt(v, 0.5f), 0.5f);
  EXPECT_FLOAT_EQ(dynamuhsim_social_critic::interpAt(v, 5.0f), 2.0f);
}
