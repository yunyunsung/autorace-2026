#include <gtest/gtest.h>

#include <cmath>

#include "ar_parking/goal_shift.hpp"

using ar_parking::Box;
using ar_parking::GoalShiftParams;
using ar_parking::ParkingMap;
using ar_parking::ParkingMapConfig;
using ar_parking::ReferencePath;

namespace
{
const double kR = 0.50, kFront = 0.26, kRear = 0.06, kHalf = 0.11, kOff = 0.06, kShift = 0.30;

// k열 칸 중앙에 세로로 선 LIMO (0.22 × 0.32), 칸 중심에서 dx 만큼 옆으로
Box limo(int col, double dx = 0.0)
{
  const double cx = 0.73 + 0.52 * (col - 1) + dx;
  return Box{cx - 0.11, cx + 0.11, -0.575 - 0.16, -0.575 + 0.16};
}

ReferencePath path_col2(double goal_dx = 0.0)
{
  return ReferencePath::parking(ParkingMap(ParkingMapConfig{}), kR, kFront, kRear, kOff, kShift, -1.5, 0.01,
           goal_dx);
}

double shift_for(const std::vector<Box> & nb)
{
  return ar_parking::pick_goal_shift(ParkingMapConfig{}, nb, kR, kFront, kRear, kHalf, kOff, kShift, 0.0,
           GoalShiftParams{});
}
}  // namespace

TEST(GoalShift, ClearanceIsInfiniteWithoutBoxes)
{
  EXPECT_TRUE(std::isinf(ar_parking::path_clearance(path_col2(), {}, kFront, kRear, kHalf)));
}

TEST(GoalShift, ClearanceIsZeroWhenBoxIsOnThePath)
{
  EXPECT_DOUBLE_EQ(ar_parking::path_clearance(path_col2(), {limo(2)}, kFront, kRear, kHalf), 0.0);
}

// 칸 안 정지 자세: 차 옆면(x 1.25 ± 0.11)과 옆 칸 가운데 LIMO(x 1.66) 사이 = 0.30. 회전 중에는 더 가깝다
TEST(GoalShift, ClearanceToCentredNeighboursIsPositiveAndBelowStopGap)
{
  const double c = ar_parking::path_clearance(path_col2(), {limo(1), limo(3)}, kFront, kRear, kHalf);
  EXPECT_GT(c, 0.05);
  EXPECT_LT(c, 0.30);
}

TEST(GoalShift, GrowToLimoWidensAndExtendsSouth)
{
  const Box g = ar_parking::grow_to_limo(Box{0.70, 0.76, -0.42, -0.415}, GoalShiftParams{});
  EXPECT_NEAR(g.x_min, 0.62, 1e-9);
  EXPECT_NEAR(g.x_max, 0.84, 1e-9);
  EXPECT_NEAR(g.y_max, -0.415, 1e-9);
  EXPECT_NEAR(g.y_min, -0.735, 1e-9);
  const Box same = ar_parking::grow_to_limo(Box{0.5, 0.9, -0.9, -0.4}, GoalShiftParams{});   // 이미 큰 상자는 그대로
  EXPECT_NEAR(same.x_min, 0.5, 1e-9);
  EXPECT_NEAR(same.y_min, -0.9, 1e-9);
}

TEST(GoalShift, NoShiftWithoutNeighbours)
{
  EXPECT_DOUBLE_EQ(shift_for({}), 0.0);
}

// 옆 칸 LIMO 가 칸 가운데면 옮기지 않는다 (튜닝된 2열 동작 그대로)
TEST(GoalShift, NoShiftWhenNeighboursAreCentred)
{
  EXPECT_DOUBLE_EQ(shift_for({limo(1), limo(3)}), 0.0);
}

// 옆 LIMO 가 선에 2 cm 까지 붙어도 자기 칸 안이면 여유가 충분하다 (약 17 cm) → 옮기지 않는다
TEST(GoalShift, NoShiftWhenNeighbourIsInsideItsOwnCell)
{
  const std::vector<Box> nb = {limo(1, 0.26 - 0.11 - 0.02), limo(3)};
  EXPECT_GT(ar_parking::path_clearance(path_col2(), nb, kFront, kRear, kHalf), 0.05);
  EXPECT_DOUBLE_EQ(shift_for(nb), 0.0);
}

// 1열 LIMO 가 선을 10 cm 넘어 2열로 들어와 있으면 동쪽으로 옮기고, 여유가 늘어난다
TEST(GoalShift, ShiftsAwayFromNeighbourOverTheLine)
{
  const std::vector<Box> nb = {limo(1, 0.26 - 0.11 + 0.10), limo(3)};
  const double c0 = ar_parking::path_clearance(path_col2(0.0), nb, kFront, kRear, kHalf);
  ASSERT_LT(c0, 0.05);
  const double sh = shift_for(nb);
  EXPECT_GT(sh, 0.0);
  EXPECT_LE(sh, 0.10 + 1e-9);
  EXPECT_GT(ar_parking::path_clearance(path_col2(sh), nb, kFront, kRear, kHalf), c0);
}

TEST(GoalShift, ShiftsWestWhenEastNeighbourIsOverTheLine)
{
  const double sh = shift_for({limo(1), limo(3, -(0.26 - 0.11 + 0.10))});
  EXPECT_LT(sh, 0.0);
  EXPECT_GE(sh, -0.10 - 1e-9);
}
