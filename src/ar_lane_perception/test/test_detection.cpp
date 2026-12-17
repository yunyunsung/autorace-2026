// 검출 후처리: 합성 사례 + 실물 신호등 3장에서 학습 평가(HybridNets utils.postprocess)와 같은 결과
#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "ar_lane_perception/detection.hpp"
#include "detect_frames_tl1113.hpp"

using ar_lane_perception::decode_detections;
using ar_lane_perception::DetectParams;
using ar_lane_perception::Detection;

namespace
{
DetectParams params(float thresh = 0.05f)
{
  DetectParams p;
  p.score_thresh = thresh;
  p.iou_thresh = 0.5f;
  p.max_dets = 100;
  p.pad = 12;
  p.width = 640;
  p.height = 360;
  return p;
}

constexpr int C = 12;

std::vector<float> one_hot(int k, float s)
{
  std::vector<float> v(C, 0.01f);
  v[k] = s;
  return v;
}
}  // namespace

// 같은 클래스에서 많이 겹치면 점수 낮은 쪽을 버리고, 다른 클래스는 겹쳐도 남는다 (신호등 몸체 안의 불빛)
TEST(Detection, ClassWiseNms)
{
  const std::vector<float> boxes = {
    100, 112, 140, 172,    // 0: 몸체 0.8
    102, 114, 142, 174,    // 1: 몸체 0.6 (0 과 IoU ~0.86 → 버림)
    110, 150, 130, 170,    // 2: 초록불 0.3 (몸체 안, 다른 클래스 → 남음)
    300, 112, 340, 172,    // 3: 몸체 0.7 (떨어져 있음 → 남음)
  };
  std::vector<float> scores;
  for (auto v : {one_hot(6, 0.8f), one_hot(6, 0.6f), one_hot(9, 0.3f), one_hot(6, 0.7f)}) {
    scores.insert(scores.end(), v.begin(), v.end());
  }
  const auto d = decode_detections(boxes.data(), scores.data(), 4, C, params());
  ASSERT_EQ(d.size(), 3u);
  EXPECT_EQ(d[0].class_id, 6);
  EXPECT_FLOAT_EQ(d[0].score, 0.8f);
  EXPECT_FLOAT_EQ(d[1].score, 0.7f);
  EXPECT_EQ(d[2].class_id, 9);
  // pad 12 를 빼서 영상 좌표로
  EXPECT_FLOAT_EQ(d[0].y1, 100.0f);
  EXPECT_FLOAT_EQ(d[0].y2, 160.0f);
}

// 문턱은 '보다 커야' (학습 평가 postprocess 와 같음), 앵커마다 가장 높은 클래스 하나
TEST(Detection, ThresholdIsStrictAndUsesBestClass)
{
  const std::vector<float> boxes = {0, 20, 10, 30, 50, 20, 60, 30};
  std::vector<float> scores = one_hot(3, 0.05f);   // 문턱과 같음 → 버림
  auto s2 = one_hot(8, 0.2f);
  s2[9] = 0.15f;   // 노랑 0.2 > 초록 0.15 → 노랑
  scores.insert(scores.end(), s2.begin(), s2.end());
  const auto d = decode_detections(boxes.data(), scores.data(), 2, C, params(0.05f));
  ASSERT_EQ(d.size(), 1u);
  EXPECT_EQ(d[0].class_id, 8);
}

// pad 영역에 걸친 박스는 영상 안으로 자르고, max_dets 를 넘지 않는다
TEST(Detection, ClipsToImageAndCapsCount)
{
  std::vector<float> boxes, scores;
  for (int i = 0; i < 10; ++i) {
    const float x = 60.0f * i;
    boxes.insert(boxes.end(), {x, 2.0f, x + 20.0f, 383.0f});   // 위 pad 2, 아래 pad 끝까지
    const auto s = one_hot(11, 0.5f + 0.01f * i);
    scores.insert(scores.end(), s.begin(), s.end());
  }
  DetectParams p = params();
  p.max_dets = 4;
  const auto d = decode_detections(boxes.data(), scores.data(), 10, C, p);
  ASSERT_EQ(d.size(), 4u);
  EXPECT_FLOAT_EQ(d[0].score, 0.59f);
  EXPECT_FLOAT_EQ(d[0].y1, 0.0f);
  EXPECT_FLOAT_EQ(d[0].y2, 359.0f);
}

// 무시할 클래스(cone: M8 은 라이다)는 버리고, 다른 클래스 결과는 그대로
TEST(Detection, IgnoredClassesAreDroppedOthersUnchanged)
{
  for (const auto & f : tl1113::kFrames) {
    DetectParams p = params(0.05f);
    const auto all = decode_detections(f.boxes, f.scores, f.n, C, p);
    p.ignore_classes = {11};
    const auto kept = decode_detections(f.boxes, f.scores, f.n, C, p);
    std::vector<Detection> want;
    for (const auto & d : all) {
      if (d.class_id != 11) {want.push_back(d);}
    }
    ASSERT_EQ(kept.size(), want.size()) << f.name;
    ASSERT_LT(kept.size(), all.size()) << f.name;   // 이 프레임들엔 cone 오검출이 있다
    for (size_t i = 0; i < kept.size(); ++i) {
      EXPECT_EQ(kept[i].class_id, want[i].class_id);
      EXPECT_FLOAT_EQ(kept[i].score, want[i].score);
      EXPECT_FLOAT_EQ(kept[i].x1, want[i].x1);
    }
  }
}

TEST(Detection, EmptyWhenNothingAboveThreshold)
{
  const std::vector<float> boxes = {0, 0, 10, 10};
  const auto s = one_hot(0, 0.04f);
  EXPECT_TRUE(decode_detections(boxes.data(), s.data(), 1, C, params()).empty());
}

// 실물 신호등 3장: 학습 평가 postprocess 결과와 개수·클래스·점수·박스가 같다
TEST(Detection, MatchesTrainingPostprocessOnRealTrafficLightFrames)
{
  for (const auto & f : tl1113::kFrames) {
    const auto d = decode_detections(f.boxes, f.scores, f.n, C, params(0.05f));
    ASSERT_EQ(static_cast<int>(d.size()), f.n_ref) << f.name;
    for (int i = 0; i < f.n_ref; ++i) {
      const float * r = f.ref + i * 6;
      EXPECT_EQ(d[i].class_id, static_cast<int>(r[0])) << f.name << " #" << i;
      EXPECT_NEAR(d[i].score, r[1], 1e-5) << f.name << " #" << i;
      EXPECT_NEAR(d[i].x1, std::clamp(r[2], 0.0f, 639.0f), 1e-3) << f.name;
      EXPECT_NEAR(d[i].y1, std::clamp(r[3] - 12.0f, 0.0f, 359.0f), 1e-3) << f.name;
      EXPECT_NEAR(d[i].x2, std::clamp(r[4], 0.0f, 639.0f), 1e-3) << f.name;
      EXPECT_NEAR(d[i].y2, std::clamp(r[5] - 12.0f, 0.0f, 359.0f), 1e-3) << f.name;
    }
    // 신호등 몸체(6)가 1등이고 그 안에 불빛(7·8·9)이 있다 (1.2 m)
    EXPECT_EQ(d[0].class_id, 6) << f.name;
  }
}
