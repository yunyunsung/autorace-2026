#include <gtest/gtest.h>

#include "ar_motion_calib/parking_plan.hpp"

using ar_motion_calib::ParkingGeometry;
using ar_motion_calib::plan_front_right;

// 값은 docs/parking/T자주차_설계자료.md 5절 표 (Python 계산)와 같아야 한다
TEST(ParkingPlan, RadiusPoint37MatchesDesignTable)
{
  const auto p = plan_front_right(ParkingGeometry{}, 0.37);
  EXPECT_NEAR(p.turn_start_from_line, 0.88, 1e-6);
  EXPECT_NEAR(p.post_straight, 0.105, 1e-6);
  EXPECT_NEAR(p.north_clearance, 0.126, 0.002);
  EXPECT_NEAR(p.side_clearance, 0.074, 0.003);
  EXPECT_NEAR(p.cell_margin_x, 0.14, 1e-9);
  EXPECT_NEAR(p.cell_margin_y, 0.135, 1e-9);
  EXPECT_TRUE(p.feasible);
}

TEST(ParkingPlan, LargerRadiusStartsEarlierAndMayOvershoot)
{
  const auto p = plan_front_right(ParkingGeometry{}, 0.50);
  EXPECT_NEAR(p.turn_start_from_line, 0.75, 1e-6);
  EXPECT_NEAR(p.post_straight, -0.025, 1e-6);
  // R 이 크면 안쪽 뒤 모서리가 1열 선에 더 가까워짐: 1열 쪽 7.8 cm < 3열 쪽 8.7 cm
  EXPECT_NEAR(p.side_clearance, 0.078, 0.003);
  EXPECT_TRUE(p.feasible);
}

TEST(ParkingPlan, LateralOffsetChangesNorthClearance)
{
  const auto c = plan_front_right(ParkingGeometry{}, 0.37, 0.0);
  const auto s = plan_front_right(ParkingGeometry{}, 0.37, 0.05);
  const auto n = plan_front_right(ParkingGeometry{}, 0.37, -0.05);
  EXPECT_NEAR(s.north_clearance - c.north_clearance, 0.05, 1e-3);
  EXPECT_NEAR(c.north_clearance - n.north_clearance, 0.05, 1e-3);
}

TEST(ParkingPlan, TooFarNorthIsInfeasible)
{
  const auto p = plan_front_right(ParkingGeometry{}, 0.37, -0.15);
  EXPECT_LT(p.north_clearance, 0.0);
  EXPECT_FALSE(p.feasible);
}

TEST(ParkingPlan, MaxRadiusErrorIsSmallerCellMargin)
{
  const auto p = plan_front_right(ParkingGeometry{}, 0.37);
  EXPECT_NEAR(ar_motion_calib::max_radius_error(p), 0.135, 1e-9);
}
