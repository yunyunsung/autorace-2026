// 전처리·후처리 CUDA 커널 테스트. 정답은 옛 Python preprocess_cpu 와 같은 CPU 계산.
#include <cuda_runtime.h>
#include <gtest/gtest.h>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "ar_lane_perception/seg_kernels.hpp"

using ar_lane_perception::PreprocessSpec;

namespace
{
PreprocessSpec spec(bool rgb, bool norm)
{
  return {640, 360, 12, 114, rgb, norm, {0.485f, 0.456f, 0.406f}, {0.229f, 0.224f, 0.225f}};
}

// Python preprocess_cpu: 위아래 pad 를 114 로, rgb 면 BGR→RGB, /255, norm 이면 (x−mean)/std (텐서 채널 순서), CHW
std::vector<float> cpu_reference(const cv::Mat & bgr, const PreprocessSpec & s)
{
  cv::Mat img;
  cv::copyMakeBorder(bgr, img, s.pad, s.pad, 0, 0, cv::BORDER_CONSTANT,
    cv::Scalar(s.pad_value, s.pad_value, s.pad_value));
  if (s.rgb) {cv::cvtColor(img, img, cv::COLOR_BGR2RGB);}
  const int h = img.rows, w = img.cols;
  std::vector<float> out(3 * h * w);
  for (int c = 0; c < 3; ++c) {
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        float v = img.at<cv::Vec3b>(y, x)[c] / 255.0f;
        if (s.norm) {v = (v - s.mean[c]) / s.std[c];}
        out[(c * h + y) * w + x] = v;
      }
    }
  }
  return out;
}

std::vector<float> gpu_preprocess(const cv::Mat & img, bool img_rgb, const PreprocessSpec & s)
{
  const size_t n_in = img.total() * 3, n_out = 3 * (s.height + 2 * s.pad) * s.width;
  uint8_t * d_in = nullptr;
  float * d_out = nullptr;
  cudaMalloc(&d_in, n_in);
  cudaMalloc(&d_out, n_out * sizeof(float));
  cudaMemcpy(d_in, img.data, n_in, cudaMemcpyHostToDevice);
  ar_lane_perception::preprocess_gpu(d_in, img_rgb, s, d_out, nullptr);
  std::vector<float> out(n_out);
  cudaMemcpy(out.data(), d_out, n_out * sizeof(float), cudaMemcpyDeviceToHost);
  cudaFree(d_in);
  cudaFree(d_out);
  return out;
}

cv::Mat random_image()
{
  cv::Mat img(360, 640, CV_8UC3);
  cv::RNG rng(7);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  return img;
}
}  // namespace

// 모델 4가지 조합 × 입력 BGR/RGB 에서 CPU 와 비트 단위로 같은 텐서
TEST(Preprocess, MatchesCpuReference)
{
  const cv::Mat bgr = random_image();
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  for (bool model_rgb : {false, true}) {
    for (bool norm : {false, true}) {
      SCOPED_TRACE(std::string("rgb=") + (model_rgb ? "1" : "0") + " norm=" + (norm ? "1" : "0"));
      const PreprocessSpec s = spec(model_rgb, norm);
      const auto ref = cpu_reference(bgr, s);
      const auto from_bgr = gpu_preprocess(bgr, false, s);
      const auto from_rgb = gpu_preprocess(rgb, true, s);      // 카메라가 rgb8 이면 변환 없이 넣는다
      ASSERT_EQ(from_bgr.size(), ref.size());
      size_t bad = 0;
      for (size_t i = 0; i < ref.size(); ++i) {
        bad += (from_bgr[i] != ref[i]) + (from_rgb[i] != ref[i]);
      }
      EXPECT_EQ(bad, 0u);
    }
  }
}

TEST(Postprocess, CropsPadAndThresholds)
{
  const int w = 640, h = 360, pad = 12, hp = h + 2 * pad;
  std::vector<float> prob(hp * w);
  cv::RNG rng(3);
  for (auto & p : prob) {p = rng.uniform(0.f, 1.f);}
  prob[(pad + 5) * w + 7] = 0.5f;          // 정확히 임계값이면 da (≥)
  prob[(pad + 5) * w + 8] = 0.49999997f;
  float * d_prob = nullptr;
  uint8_t * d_mask = nullptr;
  cudaMalloc(&d_prob, prob.size() * sizeof(float));
  cudaMalloc(&d_mask, w * h);
  cudaMemcpy(d_prob, prob.data(), prob.size() * sizeof(float), cudaMemcpyHostToDevice);
  ar_lane_perception::postprocess_gpu(d_prob, w, h, pad, 0.5f, d_mask, nullptr);
  std::vector<uint8_t> mask(w * h);
  cudaMemcpy(mask.data(), d_mask, mask.size(), cudaMemcpyDeviceToHost);
  cudaFree(d_prob);
  cudaFree(d_mask);
  size_t bad = 0;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const uint8_t want = prob[(y + pad) * w + x] >= 0.5f ? 255 : 0;
      bad += mask[y * w + x] != want;
    }
  }
  EXPECT_EQ(bad, 0u);
  EXPECT_EQ(mask[5 * w + 7], 255);
  EXPECT_EQ(mask[5 * w + 8], 0);
}
