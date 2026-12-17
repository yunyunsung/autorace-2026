// 갈림길 표지판 분류기: 크롭 → 흑백 → 96x96 → CLAHE → 모델 → [A, B, 없음] 확률.
// 전처리는 LimoPro_FOSCAR_Vision scripts/fork_crop_rule.py preprocess 와 같아야 한다 (학습·실행 입력이 같게): 흑백 → 96 INTER_AREA → CLAHE.
// 모델 (11-16): 경로가 .engine 이면 TensorRT 엔진(GPU, FP16 권장, 입력 "input" Nx1x96x96 → 출력 "prob" Nx3),
//   아니면 ONNX 를 cv::dnn(CPU)으로. TensorRT 가 없는 PC 에서 빌드하면 .engine 은 못 읽는다 (load false).
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

#include "ar_fork_sign/fork_sign_logic.hpp"

namespace ar_fork_sign
{

// crop: 3채널 uint8 (rgb 면 RGB 순서, 아니면 BGR). 결과: CV_8UC1 size x size
cv::Mat preprocess(const cv::Mat & crop, bool rgb, int size);

class TrtRunner;   // TensorRT 실행 (sign_classifier.cpp 안, TensorRT 로 빌드했을 때만)

class SignClassifier
{
public:
  SignClassifier();
  ~SignClassifier();
  // .engine 이면 TensorRT, 아니면 ONNX(cv::dnn). 파일이 없거나 깨졌으면 false (예외 없음)
  bool load(const std::string & path, int input_size);
  bool loaded() const {return loaded_;}
  // 지금 쓰는 실행 방식 ("TensorRT" / "cv::dnn CPU")
  std::string backend() const;
  // gray: preprocess 결과들. 모델이 없으면 빈 벡터
  std::vector<Probs> classify(const std::vector<cv::Mat> & gray);

private:
  cv::dnn::Net net_;
  std::unique_ptr<TrtRunner> trt_;
  bool loaded_ = false;
  int size_ = 96;
};

}  // namespace ar_fork_sign
