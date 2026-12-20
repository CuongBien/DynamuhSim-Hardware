#include <algorithm>
#include <cmath>
#include <vector>

#include <cuda_runtime.h>
#include <gtest/gtest.h>

#include "dynamuhsim_perception/human_localizer.hpp"
#include "../src/yolo_preprocess.hpp"

TEST(YoloCuda, MatchesCpuLetterbox)
{
  int devices = 0;
  if (cudaGetDeviceCount(&devices) != cudaSuccess || devices == 0) {
    GTEST_SKIP() << "GPU unavailable";
  }
  using namespace dynamuhsim_perception;
  for (const auto size : {cv::Size(640, 480), cv::Size(321, 481), cv::Size(854, 480)}) {
    cv::Mat rgb(size, CV_8UC3);
    cv::randu(rgb, 0, 256);
    LetterboxInfo info;
    std::vector<float> expected;
    letterbox_and_normalize_rgb(rgb, 640, 640, expected, info);
    const int rw = std::round(size.width * info.scale);
    const int rh = std::round(size.height * info.scale);
    unsigned char * src = nullptr;
    float * dst = nullptr;
    const auto bytes = expected.size() * sizeof(float);
    ASSERT_EQ(cudaSuccess, cudaMalloc(&src, rgb.total() * 3));
    ASSERT_EQ(cudaSuccess, cudaMalloc(&dst, bytes));
    ASSERT_EQ(cudaSuccess, cudaMemcpy(src, rgb.data, rgb.total() * 3, cudaMemcpyHostToDevice));
    ASSERT_EQ(cudaSuccess, preprocess_rgb(src, size.width, size.height, rw, rh, 640, 640, dst, nullptr));
    std::vector<float> result(expected.size());
    ASSERT_EQ(cudaSuccess, cudaMemcpy(result.data(), dst, bytes, cudaMemcpyDeviceToHost));
    cudaFree(src);
    cudaFree(dst);
    float max_error = 0.0F;
    for (std::size_t i = 0; i < result.size(); ++i) {
      max_error = std::max(max_error, std::abs(expected[i] - result[i]));
    }
    // OpenCV uses fixed-point interpolation. Allow one RGB level only for resized images.
    EXPECT_LE(max_error, size == cv::Size(640, 480) ? 1e-7F : 1.01F / 255.0F);
  }
}
