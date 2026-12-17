#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "ar_fork_sign/fork_sign_logic.hpp"

using ar_fork_sign::Box;
using ar_fork_sign::CropParams;
using ar_fork_sign::Probs;
using ar_fork_sign::Rect;
using ar_fork_sign::StampBuffer;
using ar_fork_sign::crop_rect;
using ar_fork_sign::passthrough;
using ar_fork_sign::pick_sign;
using ar_fork_sign::select_candidates;

namespace
{
const CropParams kCrop{0.3, 64};   // config/fork_sign.yaml 기본값
const std::vector<std::string> kClasses{"sign_A", "sign_B", "slow", "parking", "pedestrian", "bump"};

Box box(const std::string & name, float score, float x1, float y1, float x2, float y2)
{
  return Box{0, name, score, x1, y1, x2, y2};
}
}  // namespace

// 같은 숫자를 LimoPro_FOSCAR_Vision scripts/test_fork_crop_rule.py 도 확인한다 (파이썬 크롭과 C++ 크롭이 같아야 한다)
TEST(CropRect, ScalesCenterAndMargin)
{
  // 640x360 → 1280x720: 중심 (310,110)→(620,220), 한 변 20·2·1.6 = 64
  EXPECT_EQ(crop_rect(box("sign_A", .5f, 300, 100, 320, 120), 640, 360, 1280, 720, kCrop), (Rect{588, 188, 64, 64}));
}

TEST(CropRect, MinSize)
{
  // 한 변 5·2·1.6 = 16 → 최소 64
  EXPECT_EQ(crop_rect(box("", .5f, 300, 100, 305, 105), 640, 360, 1280, 720, kCrop), (Rect{573, 173, 64, 64}));
}

TEST(CropRect, ShiftsInsideAtCorner)
{
  // 중심 (1270,10): 오른쪽·위로 넘친 만큼 안으로, 크기 유지
  EXPECT_EQ(crop_rect(box("", .5f, 630, 0, 640, 10), 640, 360, 1280, 720, kCrop), (Rect{1216, 0, 64, 64}));
}

TEST(CropRect, SameSizeImageScaleOne)
{
  // 영상이 640x360 이면 배율 1: 중심 (320,120), 한 변 40·1.6 = 64
  EXPECT_EQ(crop_rect(box("", .5f, 300, 100, 340, 140), 640, 360, 640, 360, CropParams{0.3, 32}), (Rect{288, 88, 64, 64}));
}

TEST(CropRect, LargerThanImageShrinks)
{
  // 한 변 400·2·1.6 = 1280 > 720 → 720, 영상 안으로
  EXPECT_EQ(crop_rect(box("", .5f, 100, 0, 500, 300), 640, 360, 1280, 720, kCrop), (Rect{240, 0, 720, 720}));
}

TEST(SelectCandidates, ClassesScoreOrderAndDegenerate)
{
  const std::vector<Box> dets{
    box("slow", .4f, 0, 0, 10, 10),            // 0: 후보
    box("parking", .2f, 0, 0, 10, 10),         // 1: 문턱 미만
    box("sign_B", .6f, 0, 0, 10, 10),          // 2: 후보, 점수 최고
    box("sign_A", .9f, 10, 0, 10, 10),         // 3: 뒤집힌(폭 0) 박스
    box("traffic_light", .9f, 0, 0, 10, 10),   // 4: 표지판류 아님
  };
  EXPECT_EQ(select_candidates(dets, kClasses, .25f, 5), (std::vector<int>{2, 0}));
}

TEST(SelectCandidates, MaxN)
{
  const std::vector<Box> dets{box("slow", .3f, 0, 0, 1, 1), box("sign_A", .5f, 0, 0, 1, 1), box("bump", .4f, 0, 0, 1, 1)};
  EXPECT_EQ(select_candidates(dets, kClasses, .05f, 2), (std::vector<int>{1, 2}));
}

TEST(PickSign, ConfidentA)
{
  const auto p = pick_sign({{.7f, .2f, .1f}}, .6f, .2f);
  EXPECT_EQ(p.index, 0);
  EXPECT_EQ(p.class_id, 1);
  EXPECT_FLOAT_EQ(p.prob, .7f);
}

TEST(PickSign, NoneWins) {EXPECT_EQ(pick_sign({{.2f, .1f, .7f}}, .6f, .2f).index, -1);}

TEST(PickSign, SmallMargin) {EXPECT_EQ(pick_sign({{.62f, .30f, .08f}}, .6f, .4f).index, -1);}

TEST(PickSign, BestOfTwo)
{
  // 같은 쪽(B) 두 후보 중 더 확신하는 것. (A 0.65 + B 0.9 처럼 엇갈리면 ConflictingCandidatesAbstain)
  const auto p = pick_sign({{.10f, .65f, .25f}, {.05f, .9f, .05f}}, .6f, .2f);
  EXPECT_EQ(p.index, 1);
  EXPECT_EQ(p.class_id, 2);
}

TEST(PickSign, Empty)
{
  const auto p = pick_sign({}, .6f, .2f);
  EXPECT_EQ(p.index, -1);
  EXPECT_EQ(p.class_id, 0);
}

TEST(Passthrough, KeepsOnlyAB)
{
  const auto out = passthrough({box("sign_A", .3f, 0, 0, 1, 1), box("slow", .9f, 0, 0, 1, 1), box("sign_B", .4f, 0, 0, 1, 1)});
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].class_name, "sign_A");
  EXPECT_EQ(out[1].class_name, "sign_B");
}

TEST(StampBuffer, ExactToleranceEvictClear)
{
  StampBuffer<int> b(2);
  b.push(100, 1);
  b.push(200, 2);
  b.push(300, 3);
  EXPECT_FALSE(b.find(100, 0).has_value());   // 밀려남
  EXPECT_EQ(b.find(203, 5).value(), 2);
  EXPECT_FALSE(b.find(250, 5).has_value());   // 허용 밖
  b.clear();
  EXPECT_FALSE(b.find(300, 0).has_value());   // 미션을 나갔다 오면 예전 영상과 짝짓지 않는다
}

// ForkVote: ar_static_obstacle on_detections 와 같은 규칙 (재생 시험에서 분류기 방식과 예전 방식을 같은 규칙으로 비교)
using ar_fork_sign::ForkVote;

TEST(ForkVote, CountsFramesNotBoxes)
{
  ForkVote v(3, 0.3f);
  v.feed({box("sign_B", .5f, 0, 0, 1, 1), box("sign_B", .6f, 2, 2, 3, 3)}, 1.0);   // 한 프레임에 B 두 개 → 1
  EXPECT_EQ(v.count_b(), 1);
  EXPECT_FALSE(v.decided().has_value());
}

TEST(ForkVote, FirstToFramesWinsAndLatches)
{
  ForkVote v(2, 0.3f);
  v.feed({box("sign_B", .5f, 0, 0, 1, 1)}, 1.0);
  v.feed({box("sign_A", .5f, 0, 0, 1, 1)}, 1.1);
  v.feed({box("sign_B", .5f, 0, 0, 1, 1)}, 1.2);   // B 2 → 확정
  ASSERT_TRUE(v.decided().has_value());
  EXPECT_EQ(v.decided()->class_id, 2);
  EXPECT_DOUBLE_EQ(v.decided()->t, 1.2);
  v.feed({box("sign_A", .9f, 0, 0, 1, 1)}, 1.3);
  v.feed({box("sign_A", .9f, 0, 0, 1, 1)}, 1.4);
  EXPECT_EQ(v.decided()->class_id, 2);   // 확정 뒤에는 안 바뀐다
  EXPECT_EQ(v.decided()->n_a, 1);
}

TEST(ForkVote, IgnoresLowScoreAndOtherClasses)
{
  ForkVote v(1, 0.3f);
  v.feed({box("sign_A", .29f, 0, 0, 1, 1), box("slow", .9f, 0, 0, 1, 1)}, 1.0);
  EXPECT_FALSE(v.decided().has_value());
  EXPECT_EQ(v.count_a() + v.count_b(), 0);
}

TEST(ForkVote, BothInOneFrameCountsBoth)
{
  ForkVote v(5, 0.3f);
  v.feed({box("sign_A", .4f, 0, 0, 1, 1), box("sign_B", .4f, 2, 2, 3, 3)}, 1.0);
  EXPECT_EQ(v.count_a(), 1);
  EXPECT_EQ(v.count_b(), 1);
}

// 리뷰 #7: 확신 있는 A 후보와 B 후보가 한 프레임에 같이 있으면 (예: 서행 표지판을 A 로 잘못 봄) 어느 쪽도 내지 않는다
TEST(PickSign, ConflictingCandidatesAbstain)
{
  const auto p = pick_sign({{.90f, .05f, .05f}, {.05f, .85f, .10f}}, .6f, .2f);
  EXPECT_EQ(p.index, -1);
  EXPECT_EQ(p.class_id, 0);
}

TEST(PickSign, WeakOppositeDoesNotBlock)
{
  // 반대쪽 후보가 문턱을 못 넘으면 엇갈림이 아니다
  const auto p = pick_sign({{.90f, .05f, .05f}, {.10f, .45f, .45f}}, .6f, .2f);
  EXPECT_EQ(p.index, 0);
  EXPECT_EQ(p.class_id, 1);
}
