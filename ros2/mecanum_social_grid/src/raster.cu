// One thread per cell. Keep the closest predicted center for each time slice.
// CPU and GPU use the same cell-center convention and metric distance units.
#include <cuda_runtime.h>
#include <math_constants.h>

namespace
{
constexpr int kMaxTracks = 12;
constexpr int kSlices = 13;

__global__ void raster_kernel(
  const double2 * paths, int n, int side, float resolution, float radius_sq,
  float gaussian_denominator, unsigned char * cost, unsigned char * occupancy)
{
  const int t = blockIdx.y;
  const int cell = blockIdx.x * blockDim.x + threadIdx.x;
  __shared__ double2 centers[kMaxTracks];
  if (threadIdx.x < n) {
    centers[threadIdx.x] = paths[t * n + threadIdx.x];
  }
  __syncthreads();
  if (cell >= side * side) {return;}
  const double x = cell % side + 0.5;
  const double y = cell / side + 0.5;
  float nearest = CUDART_INF_F;
  for (int i = 0; i < n; ++i) {
    const float dx = static_cast<float>(x - centers[i].x) * resolution;
    const float dy = static_cast<float>(y - centers[i].y) * resolution;
    // Round both squares before summing, just like the NumPy occupancy test.
    nearest = fminf(nearest, __fadd_rn(__fmul_rn(dx, dx), __fmul_rn(dy, dy)));
  }
  const int index = t * side * side + cell;
  cost[index] = static_cast<unsigned char>(__float2int_rn(100.0F * expf(-nearest / gaussian_denominator)));
  if (occupancy) {
    occupancy[index] = nearest <= radius_sq ? 100 : 0;
  }
}

// Same planes for uncertain positions. shape = inverse matrix xx, xy, yy and peak height.
__global__ void spread_kernel(
  const double2 * paths, const float4 * shapes, int n, int side, float resolution, float radius_sq,
  unsigned char * cost, unsigned char * occupancy)
{
  const int t = blockIdx.y;
  const int cell = blockIdx.x * blockDim.x + threadIdx.x;
  __shared__ double2 centers[kMaxTracks];
  __shared__ float4 shape[kMaxTracks];
  if (threadIdx.x < n) {
    centers[threadIdx.x] = paths[t * n + threadIdx.x];
    shape[threadIdx.x] = shapes[t * n + threadIdx.x];
  }
  __syncthreads();
  if (cell >= side * side) {return;}
  const double x = cell % side + 0.5;
  const double y = cell / side + 0.5;
  float nearest = CUDART_INF_F, highest = 0.0F;
  for (int i = 0; i < n; ++i) {
    const float dx = static_cast<float>(x - centers[i].x) * resolution;
    const float dy = static_cast<float>(y - centers[i].y) * resolution;
    const float4 s = shape[i];
    nearest = fminf(nearest, dx * dx + dy * dy);
    highest = fmaxf(highest, s.w * expf(-0.5F * (s.x * dx * dx + 2.0F * s.y * dx * dy + s.z * dy * dy)));
  }
  const int index = t * side * side + cell;
  cost[index] = static_cast<unsigned char>(__float2int_rn(100.0F * highest));
  if (occupancy) {
    occupancy[index] = nearest <= radius_sq ? 100 : 0;
  }
}
}  // namespace

extern "C" int social_raster(
  const double2 * paths, int n, int steps, int side, float resolution, float radius_sq,
  float gaussian_denominator, unsigned char * cost, unsigned char * occupancy, cudaStream_t stream)
{
  if (!paths || !cost || n < 1 || n > kMaxTracks || steps != kSlices || side != 120) {
    return cudaErrorInvalidValue;
  }
  constexpr int threads = 256;
  const dim3 blocks((side * side + threads - 1) / threads, steps);
  raster_kernel<<<blocks, threads, 0, stream>>>(
    paths, n, side, resolution, radius_sq, gaussian_denominator, cost, occupancy);
  return cudaGetLastError();
}

extern "C" int social_raster_spread(
  const double2 * paths, const float4 * shapes, int n, int steps, int side, float resolution,
  float radius_sq, unsigned char * cost, unsigned char * occupancy, cudaStream_t stream)
{
  if (!paths || !shapes || !cost || n < 1 || n > kMaxTracks || steps != kSlices || side != 120) {
    return cudaErrorInvalidValue;
  }
  constexpr int threads = 256;
  const dim3 blocks((side * side + threads - 1) / threads, steps);
  spread_kernel<<<blocks, threads, 0, stream>>>(
    paths, shapes, n, side, resolution, radius_sq, cost, occupancy);
  return cudaGetLastError();
}
