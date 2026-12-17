#include "ar_lane_perception/seg_kernels.hpp"

namespace ar_lane_perception
{
namespace
{
__global__ void preprocess_kernel(const uint8_t * src, bool src_rgb, PreprocessSpec s, float * dst)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  const int hp = s.height + 2 * s.pad;
  if (x >= s.width || y >= hp) {return;}
  const bool in_image = y >= s.pad && y < s.pad + s.height;
  const uint8_t * px = in_image ? src + ((y - s.pad) * s.width + x) * 3 : nullptr;
  for (int oc = 0; oc < 3; ++oc) {
    const int color = s.rgb ? oc : 2 - oc;           // 0 R, 1 G, 2 B
    const int si = src_rgb ? color : 2 - color;      // 입력 버퍼 안 채널
    const uint8_t u = in_image ? px[si] : s.pad_value;
    float v = u / 255.0f;
    if (s.norm) {v = (v - s.mean[oc]) / s.std[oc];}
    dst[(oc * hp + y) * s.width + x] = v;
  }
}

__global__ void postprocess_kernel(const float * prob, int width, int height, int pad, float thresh, uint8_t * mask)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= width || y >= height) {return;}
  mask[y * width + x] = prob[(y + pad) * width + x] >= thresh ? 255 : 0;
}

dim3 grid_for(int w, int h, dim3 block)
{
  return dim3((w + block.x - 1) / block.x, (h + block.y - 1) / block.y);
}
}  // namespace

void preprocess_gpu(const uint8_t * src, bool src_rgb, const PreprocessSpec & spec, float * dst, cudaStream_t stream)
{
  const dim3 block(32, 8);
  preprocess_kernel<<<grid_for(spec.width, spec.height + 2 * spec.pad, block), block, 0, stream>>>(
    src, src_rgb, spec, dst);
}

void postprocess_gpu(const float * prob, int width, int height, int pad, float thresh, uint8_t * mask,
  cudaStream_t stream)
{
  const dim3 block(32, 8);
  postprocess_kernel<<<grid_for(width, height, block), block, 0, stream>>>(prob, width, height, pad, thresh, mask);
}

}  // namespace ar_lane_perception
