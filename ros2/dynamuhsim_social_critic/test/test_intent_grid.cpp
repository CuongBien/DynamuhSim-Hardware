// Kịch bản demo "micro-displacement": người nhích ~5 cm / xoay thân -> critic chọn phía vượt ngược lại,
// và lưới ý định (/social/intent_grid) vẽ đúng phía. Thuần C++, không cần ROS.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "dynamuhsim_social_critic/intent_grid.hpp"
#include "dynamuhsim_social_critic/winding_cost.hpp"

namespace dsc = dynamuhsim_social_critic;

namespace
{
// Khớp nav2_mecanum.yaml: model_dt 0.05, time_steps 35 (1.75 s), vx_max 0.28.
constexpr float kDt = 0.05f;
constexpr size_t kT = 35;
constexpr float kV = 0.28f;
constexpr float kPi = 3.14159265f;

dsc::WindingParams demoParams()
{
  dsc::WindingParams p;  // như nav2_social.yaml
  p.lambda_ref = 0.10f;
  p.min_clearance = 0.45f;
  p.side_weight = 4.0f;
  return p;
}

// CVM của người: đứng ở (x0, y0), vận tốc ngang vy (5 cm trong ~1 s -> 0.05 m/s).
dsc::WindingHuman person(float x0, float y0, float vx, float vy)
{
  dsc::Mode m;
  m.dt = 0.4f;
  for (int k = 0; k <= 12; ++k) {
    m.x.push_back(x0 + vx * 0.4f * k);
    m.y.push_back(y0 + vy * 0.4f * k);
  }
  dsc::WindingHuman h;
  h.id = 7;
  h.modes.push_back(m);
  return h;
}

// Rollout DiffDrive từ (0,0) hướng +x: vận tốc v, vận tốc góc w (w < 0 = rẽ phải).
void arc(float v, float w, std::vector<float> & xs, std::vector<float> & ys)
{
  xs.resize(kT);
  ys.resize(kT);
  float x = 0.0f, y = 0.0f, th = 0.0f;
  for (size_t j = 0; j < kT; ++j) {
    th += w * kDt;
    x += v * std::cos(th) * kDt;
    y += v * std::sin(th) * kDt;
    xs[j] = x;
    ys[j] = y;
  }
}

float cost(const dsc::WindingCostModel & m, float w)
{
  std::vector<float> xs, ys;
  arc(kV, w, xs, ys);
  return m.trajectoryCost(xs.data(), ys.data());
}
}  // namespace

// Người trước mặt 2.5 m nhích sang TRÁI robot 5 cm/s -> robot vượt PHẢI, và rẽ phải rẻ hơn rẽ trái.
TEST(DemoMicroCue, DriftLeftMeansPassRight)
{
  dsc::WindingCostModel m(demoParams());
  ASSERT_TRUE(m.prepare({person(2.5f, 0.0f, 0.0f, 0.05f)}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  const auto & in = m.intents()[0];
  EXPECT_EQ(in.sigma, +1);
  EXPECT_GT(in.kappa, 0.5f);
  EXPECT_STREQ(dsc::personIntentSide(in.sigma), "LEFT");
  EXPECT_STREQ(dsc::robotPassSide(in.sigma), "RIGHT");
  EXPECT_LT(cost(m, -0.6f), cost(m, +0.6f));
}

TEST(DemoMicroCue, DriftRightMeansPassLeft)
{
  dsc::WindingCostModel m(demoParams());
  ASSERT_TRUE(m.prepare({person(2.5f, 0.0f, 0.0f, -0.05f)}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  EXPECT_EQ(m.intents()[0].sigma, -1);
  EXPECT_LT(cost(m, +0.6f), cost(m, -0.6f));
}

// Chỉ xoay thân ~10 độ sang trái robot (chưa dịch): yaw từ leg_pose_tracker đủ để chọn phía.
TEST(DemoMicroCue, BodyTurnAloneChoosesSide)
{
  dsc::WindingCostModel m(demoParams());
  auto h = person(2.5f, 0.0f, 0.0f, 0.0f);
  h.has_yaw = true;
  h.yaw = kPi - 10.0f * kPi / 180.0f;  // đang nhìn về robot (pi), xoay về +y
  h.yaw_std = 0.15f;
  ASSERT_TRUE(m.prepare({h}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  EXPECT_EQ(m.intents()[0].sigma, +1);
  EXPECT_EQ(m.intents()[0].motion, 0.0f);
  h.yaw = -kPi + 10.0f * kPi / 180.0f;
  dsc::WindingCostModel m2(demoParams());
  ASSERT_TRUE(m2.prepare({h}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  EXPECT_EQ(m2.intents()[0].sigma, -1);
}

// Người đứng yên ngay trước mặt, không xoay: chưa ép phía (tránh chọn theo nhiễu).
TEST(DemoMicroCue, NoCueNoSide)
{
  dsc::WindingCostModel m(demoParams());
  ASSERT_TRUE(m.prepare({person(2.5f, 0.0f, 0.0f, 0.0f)}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  EXPECT_EQ(m.intents()[0].sigma, 0);
}

// Giới hạn đã biết: robot ĐỨNG YÊN thì nhích 5 cm/s < min_rel_speed -> không có tín hiệu chuyển động.
TEST(DemoMicroCue, RobotMustBeMovingForMotionCue)
{
  dsc::WindingCostModel m(demoParams());
  ASSERT_TRUE(m.prepare({person(2.5f, 0.0f, 0.0f, 0.05f)}, 0.0f, kDt, kT, 0, 0, 0, 0, 0));
  EXPECT_EQ(m.intents()[0].sigma, 0);
}

// Không lắc: đã chọn PHẢI, nhiễu ngược yếu (~2 cm/s) không làm đổi phía; tín hiệu ngược rõ thì đổi.
TEST(DemoMicroCue, HysteresisPreventsDance)
{
  dsc::WindingCostModel m(demoParams());
  ASSERT_TRUE(m.prepare({person(2.5f, 0.0f, 0.0f, 0.05f)}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  ASSERT_EQ(m.intents()[0].sigma, +1);
  ASSERT_TRUE(m.prepare({person(2.5f, 0.0f, 0.0f, -0.02f)}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  EXPECT_EQ(m.intents()[0].sigma, +1);
  ASSERT_TRUE(m.prepare({person(2.5f, 0.0f, 0.0f, -0.10f)}, 0.0f, kDt, kT, 0, 0, 0, kV, 0));
  EXPECT_EQ(m.intents()[0].sigma, -1);
}

TEST(IntentGrid, LobeOnPersonIntentSide)
{
  dsc::WindingIntent in;
  in.sigma = +1;  // người -> TRÁI robot
  in.kappa = 1.0f;
  in.hx = 2.0f;
  in.hy = 0.0f;
  dsc::IntentGridParams p;
  const auto g = dsc::paintIntentGrid(0.0f, 0.0f, 0.0f, {in}, {}, p);
  EXPECT_EQ(g.width, 120u);
  EXPECT_EQ(dsc::cellAt(g, 2.0f, 0.0f), 100);   // thân người
  EXPECT_EQ(dsc::cellAt(g, 2.0f, 0.6f), 100);   // vùng ý định bên trái (+y), kappa 1 -> 100
  EXPECT_EQ(dsc::cellAt(g, 2.0f, -0.6f), 0);    // phía robot sẽ vượt: trống
  float px, py;
  dsc::passPoint(in, 0.0f, p, px, py);
  EXPECT_LT(py, 0.0f);                           // robot vượt bên phải (-y)

  in.sigma = 0;  // chưa rõ: chỉ có thân người
  const auto g0 = dsc::paintIntentGrid(0.0f, 0.0f, 0.0f, {in}, {}, p);
  EXPECT_EQ(dsc::cellAt(g0, 2.0f, 0.6f), 0);
}

// "Trái/phải" theo hướng robot: robot hướng +y thì trái của robot là -x.
TEST(IntentGrid, FollowsRobotHeadingAndPath)
{
  dsc::WindingIntent in;
  in.sigma = +1;
  in.kappa = 0.0f;
  in.hx = 0.0f;
  in.hy = 2.0f;
  dsc::IntentPath path;
  path.x = {0.0f, 0.0f};
  path.y = {2.0f, 1.0f};
  const auto g = dsc::paintIntentGrid(0.0f, 0.0f, kPi / 2, {in}, {path}, dsc::IntentGridParams());
  EXPECT_EQ(dsc::cellAt(g, -0.6f, 2.0f), 40);    // kappa 0 -> 40
  EXPECT_EQ(dsc::cellAt(g, 0.6f, 2.0f), 0);
  EXPECT_EQ(dsc::cellAt(g, 0.0f, 1.0f), 50);     // quỹ đạo dự báo
  EXPECT_EQ(dsc::cellAt(g, 9.0f, 9.0f), -1);     // ngoài lưới
}
