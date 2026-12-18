// Ported from AI4Robotics@62cee62:ros/social_mppi_critic/test/test_winding_cost.cpp
// Changes: package/namespace social_mppi_critic -> dynamuhsim_social_critic, messages -> dynamuhsim_perception_msgs.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "dynamuhsim_social_critic/winding_cost.hpp"

using dynamuhsim_social_critic::Mode;
using dynamuhsim_social_critic::WindingCostModel;
using dynamuhsim_social_critic::WindingHuman;
using dynamuhsim_social_critic::WindingParams;

namespace
{
constexpr float kDt = 0.05f;
constexpr size_t kT = 56;

// Người đi thẳng từ (x0, y0) với vận tốc (vx, vy), lưới dự báo 0.4 s, 12 bước.
WindingHuman walker(uint32_t id, float x0, float y0, float vx, float vy)
{
  Mode m;
  m.dt = 0.4f;
  for (int k = 0; k <= 12; ++k) {
    m.x.push_back(x0 + vx * 0.4f * k);
    m.y.push_back(y0 + vy * 0.4f * k);
  }
  WindingHuman h;
  h.id = id;
  h.modes.push_back(m);
  return h;
}

// Robot đi từ (0,0) theo +x với vận tốc vx, đồng thời dịch ngang vy (mecanum).
void rollout(float vx, float vy, std::vector<float> & xs, std::vector<float> & ys)
{
  xs.resize(kT);
  ys.resize(kT);
  for (size_t j = 0; j < kT; ++j) {
    const float t = (j + 1) * kDt;
    xs[j] = vx * t;
    ys[j] = vy * t;
  }
}
}  // namespace

TEST(Winding, FastAtan2MatchesStd)
{
  for (float a = -3.1f; a < 3.1f; a += 0.01f) {
    EXPECT_NEAR(dynamuhsim_social_critic::fastAtan2(std::sin(a) * 2.0f, std::cos(a) * 2.0f), a, 2e-4f);
  }
}

// Quy ước dấu của bài báo: robot vòng sang PHẢI (y âm khi đi +x) -> vector robot->người quay CCW -> lambda > 0.
TEST(Winding, SignConvention)
{
  WindingCostModel m;
  ASSERT_TRUE(m.prepare({walker(1, 2.0f, 0.0f, -1.0f, 0.0f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  std::vector<float> xs, ys;
  rollout(0.5f, -0.4f, xs, ys);
  EXPECT_GT(m.lambda(0, 0, xs.data(), ys.data()), 0.05f);
  rollout(0.5f, 0.4f, xs, ys);
  EXPECT_LT(m.lambda(0, 0, xs.data(), ys.data()), -0.05f);
}

// Cơ chế gốc (Eq. 6): đối đầu thẳng, không có ý định -> hai phía như nhau, và cả hai rẻ hơn đứng yên.
TEST(Winding, ProgressRewardIsSymmetricWithoutIntent)
{
  WindingCostModel m;
  ASSERT_TRUE(m.prepare({walker(1, 2.5f, 0.0f, -1.0f, 0.0f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  EXPECT_EQ(m.intents()[0].sigma, 0);
  std::vector<float> xs, ys;
  rollout(0.5f, -0.4f, xs, ys);
  const float right = m.trajectoryCost(xs.data(), ys.data());
  rollout(0.5f, 0.4f, xs, ys);
  const float left = m.trajectoryCost(xs.data(), ys.data());
  rollout(0.0f, 0.0f, xs, ys);
  const float stop = m.trajectoryCost(xs.data(), ys.data());
  EXPECT_NEAR(right, left, 1e-3f);
  EXPECT_LT(right, stop);
}

// Người nhích sang trái của họ (đi -x, lệch về -y) -> winding tự gây ra âm -> robot nên vòng TRÁI (sigma = -1).
TEST(Winding, MotionIntentPicksNonCrossingSide)
{
  WindingCostModel m;
  ASSERT_TRUE(m.prepare({walker(1, 3.0f, 0.0f, -1.0f, -0.25f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  ASSERT_EQ(m.intents()[0].sigma, -1);
  std::vector<float> xs, ys;
  rollout(0.5f, 0.4f, xs, ys);   // robot vòng trái (y dương), không cắt đường người
  const float left = m.trajectoryCost(xs.data(), ys.data());
  rollout(0.5f, -0.4f, xs, ys);  // robot vòng phải, cắt đường người
  const float right = m.trajectoryCost(xs.data(), ys.data());
  rollout(0.0f, 0.0f, xs, ys);   // phanh
  const float stop = m.trajectoryCost(xs.data(), ys.data());
  EXPECT_LT(left, right);
  // Phạt sai phía bão hòa: phanh không đắt hơn vòng sai phía (không ép đi đường xa).
  EXPECT_LT(stop, right);
}

// Yaw thân từ LiDAR quyết định phía khi người còn đi thẳng (thân xoay trước vận tốc).
TEST(Winding, YawIntentLeadsVelocity)
{
  WindingCostModel m;
  WindingHuman h = walker(1, 3.0f, 0.0f, -1.0f, 0.0f);
  h.has_yaw = true;
  h.yaw = 3.14159f + 0.3f;   // quay sang trái của người (về -y)
  h.yaw_std = 0.1f;
  ASSERT_TRUE(m.prepare({h}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  EXPECT_EQ(m.intents()[0].sigma, -1);

  WindingCostModel m2;
  h.yaw_std = 1.0f;          // yaw không tin cậy -> bỏ qua
  ASSERT_TRUE(m2.prepare({h}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  EXPECT_EQ(m2.intents()[0].sigma, 0);

  WindingCostModel m3;
  h.yaw_std = 0.1f;
  h.yaw = 0.3f;              // người quay lưng về robot -> không dùng yaw
  ASSERT_TRUE(m3.prepare({h}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  EXPECT_EQ(m3.intents()[0].sigma, 0);
}

// Trễ: đã cam kết phía trái thì tín hiệu ngược yếu không lật phía; tín hiệu ngược mạnh thì lật.
TEST(Winding, HysteresisPreventsFlipFlop)
{
  WindingCostModel m;
  ASSERT_TRUE(m.prepare({walker(7, 3.0f, 0.0f, -1.0f, -0.25f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  ASSERT_EQ(m.intents()[0].sigma, -1);
  ASSERT_TRUE(m.prepare({walker(7, 3.0f, 0.0f, -1.0f, 0.03f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  EXPECT_EQ(m.intents()[0].sigma, -1);
  ASSERT_TRUE(m.prepare({walker(7, 3.0f, 0.0f, -1.0f, 0.4f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  EXPECT_EQ(m.intents()[0].sigma, 1);
}

// Cam kết từ winding đã xảy ra: robot đã đi lệch phải so với người -> giữ phía phải.
TEST(Winding, CommitmentFromPastWinding)
{
  WindingParams p;
  p.motion_gain = 0.0f;  // chỉ xét cam kết
  WindingCostModel m(p);
  // Robot đứng tại (0, y) giảm dần (đi sang phải), người đứng yên ở (2, 0).
  for (int k = 0; k < 10; ++k) {
    ASSERT_TRUE(m.prepare({walker(3, 2.0f, 0.0f, 0.0f, 0.0f)}, 0.0f, kDt, kT, 0.0f, -0.05f * k, 0.0f));
  }
  EXPECT_GT(m.intents()[0].lambda_past, 0.0f);
  EXPECT_EQ(m.intents()[0].sigma, 1);
}

TEST(Winding, IgnoresHumansBehindAndFar)
{
  WindingCostModel m;
  EXPECT_FALSE(m.prepare({walker(1, -2.0f, 0.0f, 0.0f, 0.0f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  EXPECT_FALSE(m.prepare({walker(1, 9.0f, 0.0f, 0.0f, 0.0f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 0.0f));
  // Robot quay mặt về -x thì người ở -x là phía trước.
  EXPECT_TRUE(m.prepare({walker(1, -2.0f, 0.0f, 0.0f, 0.0f)}, 0.0f, kDt, kT, 0.0f, 0.0f, 3.14159f));
}
