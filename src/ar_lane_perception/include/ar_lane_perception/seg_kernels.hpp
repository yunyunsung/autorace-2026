// 분할 모델 전처리·후처리 CUDA 커널. ROS 를 모른다.
// 학습 코드(ego-lane-v2/v3)와 같은 계산: 640x360 을 위아래 pad 줄 pad_value 로 채워 640x384,
// 채널 순서(RGB/BGR), /255, ImageNet 정규화(텐서 채널 순서대로), CHW float. 출력은 pad 를 잘라 ≥ 임계값이면 255.
#pragma once

#include <cuda_runtime.h>

#include <cstdint>

namespace ar_lane_perception
{

struct PreprocessSpec
{
  int width;           // 모델 입력 폭 [px] (640)
  int height;          // 패딩 전 높이 [px] (360)
  int pad;             // 위아래 패딩 줄 수 (12)
  uint8_t pad_value;   // 패딩 색 (114)
  bool rgb;            // 텐서 채널 순서 RGB (false 면 BGR)
  bool norm;           // ImageNet 정규화 (false 면 /255 만)
  float mean[3];       // 텐서 채널 순서대로 적용
  float std[3];
};

// src: width x height x 3 uint8 (src_rgb 면 RGB, 아니면 BGR). dst: 3 x (height+2·pad) x width float
void preprocess_gpu(const uint8_t * src, bool src_rgb, const PreprocessSpec & spec, float * dst, cudaStream_t stream);

// prob: (height+2·pad) x width 확률. mask: height x width, prob ≥ thresh 면 255 아니면 0
void postprocess_gpu(const float * prob, int width, int height, int pad, float thresh, uint8_t * mask,
  cudaStream_t stream);

}  // namespace ar_lane_perception
