// 검출 후처리 (ROS·CUDA·OpenCV 없음): 엔진 출력 det_boxes·det_scores → 검출 목록.
// 학습 평가(HybridNets utils.postprocess)와 같은 절차: 앵커마다 가장 높은 클래스, 점수 > 문턱, 클래스별 NMS.
// 앵커 디코딩·자르기는 엔진 안에서 끝난다 (tools/lane_model adapters.py decode_boxes).
#pragma once

#include <vector>

namespace ar_lane_perception
{

struct Detection
{
  int class_id;
  float score;
  float x1, y1, x2, y2;   // 영상 좌표 [px] (pad 를 뺀 width x height)
};

struct DetectParams
{
  float score_thresh;   // 최대 클래스 점수가 이보다 커야 후보 (학습 평가 0.05)
  float iou_thresh;     // 같은 클래스에서 IoU 가 이보다 크면 점수 낮은 쪽을 버림 (학습 평가 0.5)
  int max_dets;         // 점수 높은 순으로 최대 개수
  int pad;              // 입력 텐서 위쪽 pad [px]. 박스 y 에서 뺀다
  int width, height;    // 영상 크기 [px]. 박스를 이 안으로 자른다
  std::vector<int> ignore_classes;   // 최대 클래스가 이것이면 버린다 (NMS 가 클래스별이라 다른 클래스 결과는 그대로)
};

// boxes: n x 4 (x1 y1 x2 y2, 입력 텐서 좌표 = pad 포함), scores: n x c (클래스 확률). 점수 내림차순
std::vector<Detection> decode_detections(
  const float * boxes, const float * scores, int n, int c, const DetectParams & p);

// torchvision box_iou 와 같은 식 (+1 없음)
float box_iou(const float * a, const float * b);

}  // namespace ar_lane_perception
