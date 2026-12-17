#include <cmath>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "dynamuhsim_perception/human_localizer.hpp"

namespace dynamuhsim_perception
{
namespace
{

TEST(HumanLocalizerTest, LetterboxAndNormalizeResizesPreservesAspectAndScales)
{
  cv::Mat rgb(480, 640, CV_8UC3, cv::Scalar(255, 128, 0));
  std::vector<float> nchw;
  LetterboxInfo info;

  letterbox_and_normalize_rgb(rgb, 640, 640, nchw, info);

  EXPECT_FLOAT_EQ(info.scale, 1.0F);
  EXPECT_EQ(info.pad_x, 0);
  EXPECT_EQ(info.pad_y, 80);
  ASSERT_EQ(nchw.size(), 3U * 640U * 640U);

  const std::size_t plane = 640U * 640U;
  // Top padding bar (row 10) should be gray 114/255.
  EXPECT_NEAR(nchw[10U * 640U + 100U], 114.0F / 255.0F, 1e-4F);
  // Active image area (row 120) should preserve R=1.0, G=128/255, B=0.0.
  EXPECT_NEAR(nchw[120U * 640U + 100U], 1.0F, 1e-4F);
  EXPECT_NEAR(nchw[plane + 120U * 640U + 100U], 128.0F / 255.0F, 1e-4F);
  EXPECT_NEAR(nchw[2U * plane + 120U * 640U + 100U], 0.0F, 1e-4F);
}

TEST(HumanLocalizerTest, DecodeYoloHandlesChannelsFirstAndEndToEndWithNms)
{
  const LetterboxInfo lb = compute_letterbox(640, 480, 640, 640);  // scale=1, pad_y=80
  // Standard [1, 84, 3] YOLO26/YOLOv8 layout (84 = 4 + 80 classes, 3 anchor predictions).
  constexpr std::int64_t N = 3;
  std::vector<float> out(84U * static_cast<std::size_t>(N), 0.0F);
  auto set_val = [&](std::int64_t ch, std::int64_t idx, float v) {
      out[static_cast<std::size_t>(ch * N + idx)] = v;
    };

  // Prediction 0: person (class 0) high confidence -> letterbox center (320, 320), size (100, 200).
  set_val(0, 0, 320.0F);
  set_val(1, 0, 320.0F);
  set_val(2, 0, 100.0F);
  set_val(3, 0, 200.0F);
  set_val(4 + 0, 0, 0.90F);

  // Prediction 1: overlapping lower-confidence person -> suppressed by NMS.
  set_val(0, 1, 325.0F);
  set_val(1, 1, 324.0F);
  set_val(2, 1, 102.0F);
  set_val(3, 1, 198.0F);
  set_val(4 + 0, 1, 0.65F);

  // Prediction 2: non-person class (class 2) -> filtered out when target_class_id=0.
  set_val(0, 2, 100.0F);
  set_val(1, 2, 240.0F);
  set_val(2, 2, 60.0F);
  set_val(3, 2, 60.0F);
  set_val(4 + 2, 2, 0.95F);

  const auto dets = decode_yolo_detections(
    out.data(), {1, 84, N}, 0, 0.45F, 0.45F, lb, 640, 480);
  ASSERT_EQ(dets.size(), 1U);
  EXPECT_NEAR(dets[0].xmin, 270.0F, 1e-3F);
  EXPECT_NEAR(dets[0].ymin, 140.0F, 1e-3F);
  EXPECT_NEAR(dets[0].xmax, 370.0F, 1e-3F);
  EXPECT_NEAR(dets[0].ymax, 340.0F, 1e-3F);
  EXPECT_NEAR(dets[0].confidence, 0.90F, 1e-4F);

  // Also verify [1, 2, 6] end-to-end layout.
  const std::vector<float> e2e = {
    120.0F, 160.0F, 220.0F, 360.0F, 0.82F, 0.0F,
    400.0F, 180.0F, 480.0F, 340.0F, 0.91F, 2.0F,
  };
  const auto e2e_dets = decode_yolo_detections(
    e2e.data(), {1, 2, 6}, 0, 0.45F, 0.45F, lb, 640, 480);
  ASSERT_EQ(e2e_dets.size(), 1U);
  EXPECT_NEAR(e2e_dets[0].xmin, 120.0F, 1e-3F);
  EXPECT_NEAR(e2e_dets[0].ymin, 80.0F, 1e-3F);
  EXPECT_NEAR(e2e_dets[0].xmax, 220.0F, 1e-3F);
  EXPECT_NEAR(e2e_dets[0].ymax, 280.0F, 1e-3F);
}

TEST(HumanLocalizerTest, RobustForegroundDepthRejectsBackgroundWallAndOutliers)
{
  // Fill entire image with background wall at 5.20 m (5200 mm).
  cv::Mat depth(480, 640, CV_16UC1, cv::Scalar(5200));

  // Person bbox [220..420, 80..440]; inner torso ROI is roughly x=[275..365], y=[145..325].
  RawBboxDetection bbox{220.0F, 80.0F, 420.0F, 440.0F, 0.92F, 0};

  // Paint person torso in the lower-central 60% of the ROI at ~1.85 m, leaving 40% background wall
  // plus zero-depth holes and near-range speckles to stress outlier rejection.
  for (int y = 215; y < 330; ++y) {
    for (int x = 270; x < 370; ++x) {
      depth.at<std::uint16_t>(y, x) = static_cast<std::uint16_t>(1850 + ((x + y) % 21) - 10);
    }
  }
  depth.at<std::uint16_t>(220, 280) = 0;     // Dropout hole
  depth.at<std::uint16_t>(222, 282) = 320;   // Near speckle outlier
  depth.at<std::uint16_t>(224, 284) = 5300;  // Background peek

  DepthLocalizationConfig cfg;
  const auto est = estimate_robust_foreground_depth(depth, bbox, cfg);
  ASSERT_TRUE(est.has_value());
  EXPECT_NEAR(est->depth_m, 1.85, 0.03);
  EXPECT_GE(est->valid_samples, cfg.min_valid_samples);

  const CameraIntrinsics intrinsics{610.0, 610.0, 320.0, 240.0};
  const auto humans = localize_humans_rgbd(depth, {bbox}, intrinsics, cfg);
  ASSERT_EQ(humans.size(), 1U);
  ASSERT_TRUE(humans[0].has_depth);
  EXPECT_NEAR(humans[0].position_camera.z, 1.85, 0.03);
  // Center x=320 == cx => X ~ 0.0; torso y ~ 80 + 0.43 * 360 = 234.8 => slightly negative Y.
  EXPECT_NEAR(humans[0].position_camera.x, 0.0, 0.02);
  EXPECT_LT(humans[0].position_camera.y, 0.0);
}

}  // namespace
}  // namespace dynamuhsim_perception
