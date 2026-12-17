// TensorRT 분할 엔진 실행: 640x360 영상 → da·ll (있으면 sl) 마스크. ROS 를 모른다.
// 엔진 계약 (tools/lane_model export_trt.py): 입력 float32 1x3x(H+2·pad)xW, 출력 확률 float32 1x(H+2·pad)xW 두 개
// (da_prob, ll_prob). 흰 가로선 채널이 있는 모델(hybridnets_mt_v2·v3·v3real)을 새로 export 하면 sl_prob 가 하나 더 있다.
// 전처리·후처리는 GPU 에서 하고, 오가는 데이터는 640x360 uint8 영상 하나와 마스크 두 장뿐이다.
// multitask 엔진을 새로 export 하면 검출 출력 det_boxes (1xNx4)·det_scores (1xNxC) 도 있다 → 문턱·NMS 해서 검출 목록.
// 설정에 없는 출력이 엔진에 있으면 버리는 버퍼에 묶는다 (TensorRT 는 모든 출력에 주소가 있어야 enqueue 된다).
#pragma once

#include <cuda_runtime.h>

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "ar_lane_perception/detection.hpp"
#include "ar_lane_perception/seg_kernels.hpp"

namespace nvinfer1
{
class IRuntime;
class ICudaEngine;
class IExecutionContext;
}

namespace ar_lane_perception
{

struct SegmenterConfig
{
  std::string engine_path;
  std::string input_tensor, da_tensor, ll_tensor;
  std::string sl_tensor;   // 흰 가로선 확률. 엔진에 이 이름의 출력이 있을 때만 쓴다 (없거나 비우면 sl 없음)
  std::string det_boxes_tensor, det_scores_tensor;   // 검출 출력. 둘 다 엔진에 있을 때만 쓴다
  PreprocessSpec spec;
  float da_thresh, ll_thresh, sl_thresh;
  DetectParams det;   // 문턱·NMS (pad·width·height 는 spec 과 같게)
};

// 단계별 시간 [ms] (profile=true 로 run 했을 때만)
struct SegTiming
{
  double preprocess = 0.0, infer = 0.0, postprocess = 0.0;
};

class TrtSegmenter
{
public:
  explicit TrtSegmenter(const SegmenterConfig & cfg);   // 엔진을 못 읽거나 계약과 다르면 std::runtime_error
  ~TrtSegmenter();
  TrtSegmenter(const TrtSegmenter &) = delete;
  TrtSegmenter & operator=(const TrtSegmenter &) = delete;

  // img: width x height CV_8UC3 (img_rgb 면 RGB, 아니면 BGR). da, ll: height x width CV_8U 0/255 (새로 할당)
  // profile 이면 단계마다 GPU 를 기다려 timing() 에 시간을 남긴다 (조금 느려진다)
  // sl 을 주면 흰 가로선 마스크를 같은 형식으로 채운다. 엔진에 sl 출력이 없으면 빈 Mat.
  // dets 를 주면 검출 목록을 채운다 (점수 내림차순, 영상 좌표). 엔진에 검출 출력이 없으면 빈 목록.
  void run(const cv::Mat & img, bool img_rgb, cv::Mat & da, cv::Mat & ll, bool profile = false,
    cv::Mat * sl = nullptr, std::vector<Detection> * dets = nullptr);
  bool has_sl() const {return has_sl_;}   // 엔진에 sl_tensor 출력이 있나
  bool has_det() const {return has_det_;}   // 엔진에 det_boxes·det_scores 출력이 있나
  int det_anchors() const {return det_n_;}
  int det_classes() const {return det_c_;}

  // 입력용 고정(pinned) 메모리 버퍼. 여기에 바로 resize 하면 복사 한 번이 준다
  cv::Mat input_buffer() const;
  const SegTiming & timing() const {return timing_;}
  const SegmenterConfig & config() const {return cfg_;}

private:
  SegmenterConfig cfg_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> ctx_;
  cudaStream_t stream_ = nullptr;
  bool has_sl_ = false, has_det_ = false;
  int det_n_ = 0, det_c_ = 0;
  float * d_det_boxes_ = nullptr, * d_det_scores_ = nullptr;   // device
  float * h_det_boxes_ = nullptr, * h_det_scores_ = nullptr;   // pinned host
  std::vector<void *> d_spare_;   // 설정에 없는 출력을 묶은 버리는 버퍼
  uint8_t * h_in_ = nullptr, * h_da_ = nullptr, * h_ll_ = nullptr, * h_sl_ = nullptr;   // pinned host
  uint8_t * d_in_ = nullptr, * d_da_ = nullptr, * d_ll_ = nullptr, * d_sl_ = nullptr;   // device
  float * d_tensor_ = nullptr, * d_da_prob_ = nullptr, * d_ll_prob_ = nullptr, * d_sl_prob_ = nullptr;
  SegTiming timing_;
};

}  // namespace ar_lane_perception
