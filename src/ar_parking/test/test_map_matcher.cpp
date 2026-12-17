#include <gtest/gtest.h>

#include <cmath>

#include "ar_parking/map_matcher.hpp"
#include "sim_world.hpp"

using ar_parking::MapMatcher;
using ar_parking::MatchParams;
using ar_parking::ParkingMap;
using ar_parking::Pose2D;
using ar_parking::Segment;
using ar_parking_test::SynthVision;

namespace
{
std::vector<ar_parking::Point2> view(const Pose2D & truth, bool start_only = false)
{
  SynthVision v;
  v.start_line = false;
  if (start_only) {
    v.stride = 1;   // 시작선 두께 4 cm → 실제 BEV(2 cm 간격)에서는 두 줄로 잡힘
  }
  auto o = v.make(truth, 0.0);
  if (start_only) {   // 시작선 점만 (x < 0.1)
    std::vector<ar_parking::Point2> keep;
    const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
    for (const auto & q : o.white) {
      const double wx = truth.x + c * q.x - s * q.y;
      if (std::abs(wx) < 0.05) {keep.push_back(q);}
    }
    return keep;
  }
  return o.white;
}
}  // namespace

// 회전 중(칸 세로선·위쪽 선이 보임): 작은 오차를 고친다
TEST(MapMatcher, RecoversSmallOffsetInTurn)
{
  const ParkingMap map;
  MapMatcher m(map.white_lines(), MatchParams{});
  const Pose2D truth{0.80, 0.03, -0.6};
  const auto pts = view(truth);
  ASSERT_GT(pts.size(), 60u);
  const Pose2D guess{truth.x + 0.04, truth.y - 0.03, truth.yaw + 0.03};
  const auto r = m.match(guess, pts);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(guess.x + r.delta.x, truth.x, 0.01);
  EXPECT_NEAR(guess.y + r.delta.y, truth.y, 0.01);
  EXPECT_NEAR(guess.yaw + r.delta.yaw, truth.yaw, 0.01);
}

// 시작선만 보이면 x·방향만 고치고 y 는 건드리지 않음 (안 보이는 방향).
// 노란 회랑선이 지도에 있으면 시작선 끝점이 거기 맞아 y 정보가 생기므로, 이 테스트는 추가 선 없는 지도로 본다.
TEST(MapMatcher, StartLineOnlyFixesXNotY)
{
  ar_parking::ParkingMapConfig mc;
  mc.extra_lines = false;
  const ParkingMap map(mc);
  MapMatcher m(map.white_lines(), MatchParams{});
  const Pose2D truth{-0.85, 0.0, 0.0};
  const auto pts = view(truth, true);
  ASSERT_GT(pts.size(), 40u);
  const Pose2D guess{truth.x + 0.04, truth.y + 0.05, truth.yaw};
  const auto r = m.match(guess, pts);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(guess.x + r.delta.x, truth.x, 0.01);
  EXPECT_NEAR(r.delta.y, 0.0, 0.01);
  EXPECT_GT(r.info[0], 20.0);
  EXPECT_LT(r.info[1], 5.0);
}

// 노란 회랑선이 보이면 옆(y)도 고친다 (색 무관 테이프 정합으로 회랑에서 y 정보를 얻음).
// 회랑 직진 중(차가 북쪽 노란선 P y=+0.25 를 봄) 작은 y 오차를 복구한다.
TEST(MapMatcher, CorridorLaneFixesY)
{
  const ParkingMap map;   // 추가 선 포함 (북쪽 노란선)
  MapMatcher m(map.white_lines(), MatchParams{});
  // 회랑 직진: 시작선 뒤, 북쪽 노란선이 보이는 자세. SynthVision 이 노란선 점을 만든다.
  const Pose2D truth{-0.40, 0.0, 0.0};
  ar_parking_test::SynthVision v;
  v.start_line = true;
  const auto pts = v.make(truth, 0.0).white;
  ASSERT_GT(pts.size(), 40u);
  const Pose2D guess{truth.x, truth.y + 0.05, truth.yaw};   // y 만 5 cm 틀림
  const auto r = m.match(guess, pts);
  ASSERT_TRUE(r.ok);
  // ICP 정규화(reg)로 한 번에 절반쯤 좁혀짐: 방향이 맞고 정보량이 있으면 됨
  EXPECT_LT(std::abs(guess.y + r.delta.y), std::abs(0.05)) << "y 오차가 줄어야 함";
  EXPECT_NEAR(guess.y + r.delta.y, truth.y, 0.03);
  EXPECT_GT(r.info[1], 10.0);                          // y 방향 정보량 있음
}

TEST(MapMatcher, TooFewPointsNotOk)
{
  const ParkingMap map;
  MapMatcher m(map.white_lines(), MatchParams{});
  std::vector<ar_parking::Point2> pts{{1.0, 0.0}, {1.1, 0.1}};
  EXPECT_FALSE(m.match(Pose2D{}, pts).ok);
}

// 위치를 모를 때 x 를 훑어서 찾음 (세로선 간격 0.52 의 절반 안)
TEST(MapMatcher, SearchXFindsShift)
{
  const ParkingMap map;
  MapMatcher m(map.white_lines(), MatchParams{});
  const Pose2D truth{0.30, 0.0, 0.0};
  const auto pts = view(truth);
  const Pose2D guess{truth.x - 0.18, 0.0, 0.0};
  const auto r = m.search_x(guess, pts);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(guess.x + r.delta.x, truth.x, 0.01);
}
