#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "ar_traffic_light/traffic_light_judge.hpp"

using ar_traffic_light::Color;
using ar_traffic_light::Det;
using ar_traffic_light::GoReason;
using ar_traffic_light::JudgeParams;
using ar_traffic_light::TrafficLightJudge;
using ar_traffic_light::judge_frame;

namespace
{

constexpr int BODY = 6;
constexpr int RED = 7;
constexpr int YELLOW = 8;
constexpr int GREEN = 9;

// config/traffic_light.yaml 과 같은 값
JudgeParams params()
{
  JudgeParams p;
  p.ids = {BODY, RED, YELLOW, GREEN};
  p.body_score = 0.3;
  p.lamp_score = 0.3;
  p.window = 0.5;
  p.go_ratio = 0.7;
  p.stop_ratio = 0.7;
  p.min_frames = 8;
  p.release_frames = 3;
  p.blind_timeout = 0.0;
  p.cap_timeout = 0.0;
  return p;
}

Det box(int cls, float x1, float y1, float x2, float y2, float score)
{
  Det d;
  d.class_id = cls;
  d.score = score;
  d.x1 = x1;
  d.y1 = y1;
  d.x2 = x2;
  d.y2 = y2;
  return d;
}

// 신호등 몸체 (100,50)-(140,150) 와 그 안(기본) 불빛
Det body(float score = 0.9F) {return box(BODY, 100, 50, 140, 150, score);}
Det lamp(int cls, float score = 0.8F, float cx = 120, float cy = 100)
{
  return box(cls, cx - 8, cy - 8, cx + 8, cy + 8, score);
}
std::vector<Det> light(int cls) {return {body(), lamp(cls)};}
const std::vector<Det> kNothing{};

// hz 로 [t, t+dur) 동안 같은 검출을 넣고, 다음 프레임 시각을 돌려준다
double feed(TrafficLightJudge & j, double t, double dur, const std::vector<Det> & dets, double hz = 25.0)
{
  const int n = static_cast<int>(std::lround(dur * hz));
  for (int i = 0; i < n; ++i) {
    j.on_frame(t, dets);
    t += 1.0 / hz;
  }
  return t;
}

}  // namespace

// ───────────── 한 프레임 ─────────────

TEST(JudgeFrame, NoBodyIsUnknown)
{
  const auto r = judge_frame({lamp(GREEN)}, params(), nullptr);
  EXPECT_FALSE(r.body_found);
  EXPECT_EQ(r.color, Color::UNKNOWN);
}

TEST(JudgeFrame, LampInsideBodyGivesColor)
{
  const auto r = judge_frame(light(GREEN), params(), nullptr);
  EXPECT_TRUE(r.body_found);
  EXPECT_EQ(r.color, Color::GREEN);
  EXPECT_FLOAT_EQ(r.lamp_score, 0.8F);
}

// 방해 모니터의 원처럼 몸체 밖 불빛은 안 친다
TEST(JudgeFrame, LampOutsideBodyIgnored)
{
  const auto r = judge_frame({body(), lamp(GREEN, 0.95F, 300, 100)}, params(), nullptr);
  EXPECT_TRUE(r.body_found);
  EXPECT_EQ(r.color, Color::UNKNOWN);
}

TEST(JudgeFrame, ScoreThresholdIsInclusive)
{
  EXPECT_FALSE(judge_frame({body(0.29F), lamp(GREEN)}, params(), nullptr).body_found);
  EXPECT_EQ(judge_frame({body(0.30F), lamp(GREEN)}, params(), nullptr).color, Color::GREEN);
  EXPECT_EQ(judge_frame({body(), lamp(GREEN, 0.29F)}, params(), nullptr).color, Color::UNKNOWN);
  EXPECT_EQ(judge_frame({body(), lamp(GREEN, 0.30F)}, params(), nullptr).color, Color::GREEN);
}

// 실물 빨강은 주황빛이라 같은 불이 빨강·노랑 둘로 잡힐 수 있다: 점수 높은 쪽
TEST(JudgeFrame, HighestLampWins)
{
  const auto r = judge_frame({body(), lamp(RED, 0.6F), lamp(YELLOW, 0.8F)}, params(), nullptr);
  EXPECT_EQ(r.color, Color::YELLOW);
  EXPECT_FLOAT_EQ(r.lamp_score, 0.8F);
}

TEST(JudgeFrame, PrefersBodyOverlappingPrevious)
{
  const Det a = box(BODY, 100, 50, 140, 150, 0.6F);
  const Det b = box(BODY, 400, 50, 440, 150, 0.9F);
  const std::vector<Det> dets{a, lamp(GREEN, 0.8F, 120, 100), b, lamp(RED, 0.8F, 420, 100)};

  EXPECT_EQ(judge_frame(dets, params(), nullptr).color, Color::RED);   // 직전 없음: 점수 최고 b

  const Det prev = box(BODY, 102, 52, 142, 152, 0.7F);                 // a 자리
  const auto r = judge_frame(dets, params(), &prev);
  EXPECT_EQ(r.color, Color::GREEN);
  EXPECT_FLOAT_EQ(r.body.x1, 100.0F);
}

// ───────────── 여러 프레임 ─────────────

TEST(Judge, GreenConfirmedGivesGo)
{
  TrafficLightJudge j(params());
  feed(j, 0.0, 0.5, light(GREEN));
  EXPECT_TRUE(j.status().go);
  EXPECT_EQ(j.status().reason, GoReason::GREEN);
  EXPECT_EQ(j.status().color, Color::GREEN);
}

TEST(Judge, StartsWithoutGo)
{
  TrafficLightJudge j(params());
  feed(j, 0.0, 0.2, light(GREEN));   // 5장 < min_frames
  EXPECT_FALSE(j.status().go);
  EXPECT_EQ(j.status().color, Color::UNKNOWN);
  EXPECT_EQ(j.status().n, 5);
}

// 인지가 밀려 창에 프레임이 적으면 전부 초록이어도 GO 안 함
TEST(Judge, NeedsMinFrames)
{
  TrafficLightJudge j(params());
  feed(j, 0.0, 2.0, light(GREEN), 10.0);   // 창 0.5 s 에 5장
  EXPECT_FALSE(j.status().go);
}

// 분모는 몸체를 못 본 프레임까지 포함: 초록 60 % 면 GO 아님
// (초록·없음·초록·없음·초록 반복: 연속 8~13장 어디를 잘라도 초록 70 % 미만)
TEST(Judge, UnseenFramesCountInDenominator)
{
  TrafficLightJudge j(params());
  double t = 0.0;
  for (int i = 0; i < 50; ++i) {
    j.on_frame(t, (i % 5) % 2 == 0 ? light(GREEN) : kNothing);
    t += 0.04;
  }
  EXPECT_FALSE(j.status().go);
  EXPECT_GT(j.status().green_ratio, 0.5);
}

TEST(Judge, RedReleasesGoAndGreenGivesItBack)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  ASSERT_TRUE(j.status().go);
  t = feed(j, t, 0.5, light(RED));
  EXPECT_FALSE(j.status().go);
  EXPECT_EQ(j.status().reason, GoReason::NONE);
  EXPECT_EQ(j.status().color, Color::RED);
  feed(j, t, 0.5, light(GREEN));
  EXPECT_TRUE(j.status().go);
}

// 빨강·노랑은 합쳐서 센다 (각각 50 % 여도 해제)
TEST(Judge, RedAndYellowCountTogether)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  ASSERT_TRUE(j.status().go);
  for (int i = 0; i < 13; ++i) {
    j.on_frame(t, light(i % 2 ? YELLOW : RED));
    t += 0.04;
  }
  EXPECT_FALSE(j.status().go);
  EXPECT_DOUBLE_EQ(j.status().stop_ratio, 1.0);
}

TEST(Judge, ConfirmedYellow)
{
  TrafficLightJudge j(params());
  feed(j, 0.0, 0.5, light(YELLOW));
  EXPECT_EQ(j.status().color, Color::YELLOW);
  EXPECT_FALSE(j.status().go);
}

// 출발해서 신호등이 화면에서 사라져도(모름) GO 유지
TEST(Judge, LosingLightKeepsGo)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  feed(j, t, 2.0, kNothing);
  EXPECT_TRUE(j.status().go);
  EXPECT_EQ(j.status().color, Color::UNKNOWN);
}

TEST(Judge, StaysOnPreviousBody)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 0.2, light(GREEN));
  const std::vector<Det> two{body(0.5F), lamp(GREEN), box(BODY, 400, 50, 440, 150, 0.9F),
    lamp(RED, 0.9F, 420, 100)};
  j.on_frame(t, two);
  EXPECT_EQ(j.status().last.color, Color::GREEN);
}

// 재출발 뒤 앞선 시도의 GO 가 남으면 안 된다
TEST(Judge, ResetClearsEverything)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  ASSERT_TRUE(j.status().go);
  j.reset();
  EXPECT_FALSE(j.status().go);
  EXPECT_FALSE(j.status().seen);
  EXPECT_EQ(j.status().n, 0);
  feed(j, t, 0.2, light(GREEN));   // 5장: 리셋 전 프레임은 창에 없다
  EXPECT_FALSE(j.status().go);
  EXPECT_NEAR(j.status().elapsed, 0.16, 1e-9);
}

TEST(Judge, BlindTimeoutGoesWhenNeverSeen)
{
  auto p = params();
  p.blind_timeout = 10.0;
  TrafficLightJudge j(p);
  double t = feed(j, 0.0, 9.9, kNothing);
  EXPECT_FALSE(j.status().go);
  feed(j, t, 0.2, kNothing);
  EXPECT_TRUE(j.status().go);
  EXPECT_EQ(j.status().reason, GoReason::BLIND);
}

TEST(Judge, TimeoutsOffAtZero)
{
  TrafficLightJudge j(params());
  feed(j, 0.0, 60.0, kNothing);
  EXPECT_FALSE(j.status().go);
  TrafficLightJudge k(params());
  feed(k, 0.0, 60.0, light(RED));
  EXPECT_FALSE(k.status().go);
}

TEST(Judge, BlindNotAfterLightSeen)
{
  auto p = params();
  p.blind_timeout = 10.0;
  TrafficLightJudge j(p);
  double t = feed(j, 0.0, 0.04, light(RED));
  feed(j, t, 15.0, kNothing);
  EXPECT_TRUE(j.status().seen);
  EXPECT_FALSE(j.status().go);
}

// 빨강이 계속 보이면 cap 뒤 GO. 비상 GO 는 빨강으로 해제하지 않는다
TEST(Judge, CapTimeoutGoesAndStays)
{
  auto p = params();
  p.cap_timeout = 30.0;
  TrafficLightJudge j(p);
  double t = feed(j, 0.0, 29.9, light(RED));
  EXPECT_FALSE(j.status().go);
  t = feed(j, t, 0.2, light(RED));
  EXPECT_TRUE(j.status().go);
  EXPECT_EQ(j.status().reason, GoReason::CAP);
  feed(j, t, 2.0, light(RED));
  EXPECT_TRUE(j.status().go);
  EXPECT_EQ(j.status().reason, GoReason::CAP);
}

TEST(Judge, InputLostClearsWindowKeepsGo)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  j.on_input_lost();
  EXPECT_TRUE(j.status().go);
  EXPECT_EQ(j.status().color, Color::UNKNOWN);
  EXPECT_EQ(j.status().n, 0);

  TrafficLightJudge k(params());
  t = feed(k, 0.0, 1.0, light(RED));
  k.on_input_lost();
  feed(k, t + 1.0, 0.12, light(GREEN));   // 3장: 끊기기 전 빨강과 섞지 않는다
  EXPECT_EQ(k.status().n, 3);
  EXPECT_FALSE(k.status().go);
}

// bag 반복 재생 등으로 시각이 거꾸로 가면 창을 비운다
TEST(Judge, TimeGoingBackwardsClearsWindow)
{
  TrafficLightJudge j(params());
  feed(j, 100.0, 0.5, light(RED));
  feed(j, 0.0, 0.2, light(GREEN));
  EXPECT_EQ(j.status().n, 5);
  EXPECT_DOUBLE_EQ(j.status().green_ratio, 1.0);
}

TEST(Judge, InvalidParamsRejected)
{
  auto bad = [](auto edit) {
      auto p = params();
      edit(p);
      return p;
    };
  EXPECT_NO_THROW(TrafficLightJudge{params()});
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.window = 0.0;})}, std::invalid_argument);
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.go_ratio = 1.5;})}, std::invalid_argument);
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.stop_ratio = 0.0;})}, std::invalid_argument);
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.min_frames = 0;})}, std::invalid_argument);
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.blind_timeout = -1.0;})}, std::invalid_argument);
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.cap_timeout = -1.0;})}, std::invalid_argument);
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.body_score = 1.2;})}, std::invalid_argument);
  EXPECT_THROW(TrafficLightJudge{bad([](JudgeParams & p) {p.ids.green = -1;})}, std::invalid_argument);
}

TEST(Names, ToString)
{
  EXPECT_STREQ(ar_traffic_light::to_string(Color::GREEN), "GREEN");
  EXPECT_STREQ(ar_traffic_light::to_string(Color::UNKNOWN), "UNKNOWN");
  EXPECT_STREQ(ar_traffic_light::to_string(GoReason::CAP), "cap");
  EXPECT_STREQ(ar_traffic_light::to_string(GoReason::NONE), "-");
}

// 초록 → 빨강: 가까이서 신호등 몸체가 반쯤만 잡혀도(못 본 프레임이 많아도) 빨강이면 GO 해제
TEST(Judge, PartlyVisibleRedReleasesGo)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  ASSERT_TRUE(j.status().go);
  for (int i = 0; i < 13; ++i) {   // 4장에 1장만 빨강, 나머지는 몸체 못 봄
    j.on_frame(t, i % 4 == 0 ? light(RED) : kNothing);
    t += 0.04;
  }
  EXPECT_FALSE(j.status().go);
  EXPECT_EQ(j.status().color, Color::RED);
}

// 빨강 한두 장(오검출)으로는 해제하지 않는다
TEST(Judge, FewRedFramesDoNotRelease)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  ASSERT_TRUE(j.status().go);
  j.on_frame(t, light(RED));
  j.on_frame(t + 0.04, light(RED));
  feed(j, t + 0.08, 0.4, kNothing);
  EXPECT_TRUE(j.status().go);
}

// 초록이 대부분이고 빨강이 섞여 보이면 해제하지 않는다
TEST(Judge, MostlyGreenWithSomeRedKeepsGo)
{
  TrafficLightJudge j(params());
  double t = feed(j, 0.0, 1.0, light(GREEN));
  for (int i = 0; i < 13; ++i) {
    j.on_frame(t, light(i % 3 == 0 ? RED : GREEN));
    t += 0.04;
  }
  EXPECT_TRUE(j.status().go);
}

TEST(Judge, RejectsZeroReleaseFrames)
{
  auto p = params();
  p.release_frames = 0;
  EXPECT_THROW(TrafficLightJudge j(p), std::invalid_argument);
}
