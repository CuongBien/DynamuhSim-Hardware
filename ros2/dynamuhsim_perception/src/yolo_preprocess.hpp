#pragma once

#include <cuda_runtime_api.h>

namespace dynamuhsim_perception
{
// rgb is tightly packed mapped Jetson memory. Output is the TensorRT FP32 input.
cudaError_t preprocess_rgb(
  const unsigned char * rgb, int width, int height, int resized_w, int resized_h,
  int target_w, int target_h, float * output, cudaStream_t stream);
}  // namespace dynamuhsim_perception
