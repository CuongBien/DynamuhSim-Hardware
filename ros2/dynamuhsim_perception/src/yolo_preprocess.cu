#include "yolo_preprocess.hpp"

namespace dynamuhsim_perception
{
namespace
{
// D435i 640x480 -> 640x640 needs padding only. Keep an interpolating path
// for other camera profiles and match OpenCV's half-pixel sampling convention.
template<bool resize>
__global__ void rgb_to_nchw(
  const unsigned char * rgb, int width, int height, int rw, int rh,
  int tw, int th, float * output)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= tw || y >= th) {
    return;
  }
  const int u = x - (tw - rw) / 2;
  const int v = y - (th - rh) / 2;
  const int i = y * tw + x;
  const int plane = tw * th;
  constexpr float scale = 1.0F / 255.0F;
  if (u < 0 || v < 0 || u >= rw || v >= rh) {
    output[i] = output[i + plane] = output[i + 2 * plane] = 114.0F * scale;
    return;
  }
  if constexpr (!resize) {
    const auto * p = rgb + (v * width + u) * 3;
    output[i] = p[0] * scale;
    output[i + plane] = p[1] * scale;
    output[i + 2 * plane] = p[2] * scale;
  } else {
    const float sx = fmaxf(0.0F, (u + 0.5F) * width / rw - 0.5F);
    const float sy = fmaxf(0.0F, (v + 0.5F) * height / rh - 0.5F);
    const int x0 = static_cast<int>(sx), y0 = static_cast<int>(sy);
    const int x1 = min(x0 + 1, width - 1), y1 = min(y0 + 1, height - 1);
    const float dx = sx - x0, dy = sy - y0;
    #pragma unroll
    for (int c = 0; c < 3; ++c) {
      const float a = rgb[(y0 * width + x0) * 3 + c] * (1 - dx) +
        rgb[(y0 * width + x1) * 3 + c] * dx;
      const float b = rgb[(y1 * width + x0) * 3 + c] * (1 - dx) +
        rgb[(y1 * width + x1) * 3 + c] * dx;
      output[i + c * plane] = roundf(a * (1 - dy) + b * dy) * scale;
    }
  }
}
}  // namespace

cudaError_t preprocess_rgb(
  const unsigned char * rgb, int width, int height, int rw, int rh,
  int tw, int th, float * output, cudaStream_t stream)
{
  const dim3 block(32, 8);
  const dim3 grid((tw + 31) / 32, (th + 7) / 8);
  if (width == rw && height == rh) {
    rgb_to_nchw<false><<<grid, block, 0, stream>>>(rgb, width, height, rw, rh, tw, th, output);
  } else {
    rgb_to_nchw<true><<<grid, block, 0, stream>>>(rgb, width, height, rw, rh, tw, th, output);
  }
  return cudaGetLastError();
}
}  // namespace dynamuhsim_perception
