#include <gtest/gtest.h>

#include "ar_parking/cell_occupancy.hpp"
#include "sim_world.hpp"

using namespace ar_parking_test;   // NOLINT
using ar_parking::Box;
using ar_parking::CellOccupancy;
using ar_parking::CellScanParams;
using ar_parking::CellState;

namespace
{
// 회랑 중앙을 x0 → x1 로 곧게 가며 n 번 스캔
CellOccupancy drive(const SimScan & sim, double x0, double x1, int n, CellScanParams p = CellScanParams{})
{
  CellOccupancy occ(ar_parking::ParkingMapConfig{}, p);
  for (int i = 0; i < n; ++i) {
    const Pose2D pose{x0 + (x1 - x0) * i / std::max(1, n - 1), 0.0, 0.0};
    occ.add_scan(pose, sim.make(pose), sim.angle_min(), sim.angle_increment());
  }
  return occ;
}
}  // namespace

TEST(CellOccupancy, LimoInCellIsBlockedAndEmptyCellIsFree)
{
  SimScan sim;
  sim.boxes = {limo_in_col(1), limo_in_col(3)};
  const CellOccupancy occ = drive(sim, -0.6, 0.1, 36);
  EXPECT_EQ(occ.state(1), CellState::kBlocked);
  EXPECT_EQ(occ.state(2), CellState::kFree);
}

TEST(CellOccupancy, EmptyCellNeedsEnoughScans)
{
  SimScan sim;
  sim.boxes = {limo_in_col(1), limo_in_col(3)};
  const CellOccupancy occ = drive(sim, -0.2, 0.0, 5);
  EXPECT_EQ(occ.state(2), CellState::kUnsure);
  EXPECT_EQ(occ.scans(), 5);
}

// 2행에 아무것도 없어 빔이 안 돌아와도(inf·0·nan) 관통으로 센다 → 빈 칸
TEST(CellOccupancy, NoReturnCountsAsThrough)
{
  for (float nr : {std::numeric_limits<float>::infinity(), 0.0f, std::numeric_limits<float>::quiet_NaN()}) {
    SimScan sim;
    sim.no_return = nr;
    sim.boxes = {limo_in_col(1), limo_in_col(3)};
    const CellOccupancy occ = drive(sim, -0.6, 0.1, 36);
    EXPECT_GT(occ.stats(2).through_beams, 0);
    EXPECT_EQ(occ.state(2), CellState::kFree);
  }
}

// 2행 LIMO 가 빈 칸 뒤에 있어도(뒤에서 돌아오는 빔) 빈 칸
TEST(CellOccupancy, ReturnFromBehindCellIsStillFree)
{
  SimScan sim;
  sim.boxes = {limo_in_col(1), limo_in_col(3), {1.25, -1.185, 0.22, 0.32}};
  const CellOccupancy occ = drive(sim, -0.6, 0.1, 36);
  EXPECT_EQ(occ.state(2), CellState::kFree);
}

// 1열 LIMO 가 1·2열 사이 선에 3 cm 까지 붙어 있어도 2열을 막힘으로 보지 않는다
TEST(CellOccupancy, LimoOnBorderStaysInItsCell)
{
  SimScan sim;
  sim.boxes = {limo_in_col(1, 0.26 - 0.11 - 0.03), limo_in_col(3)};
  const CellOccupancy occ = drive(sim, -0.6, 0.1, 36);
  EXPECT_EQ(occ.state(1), CellState::kBlocked);
  EXPECT_NE(occ.state(2), CellState::kBlocked);
}

TEST(CellOccupancy, FarCellIsNotJudged)
{
  SimScan sim;
  sim.boxes = {limo_in_col(3)};
  const CellOccupancy occ = drive(sim, -0.8, -0.6, 10);   // 라이다 → 3열 중심 2.2 m 이상
  EXPECT_EQ(occ.stats(3).seen_scans, 0);
  EXPECT_EQ(occ.state(3), CellState::kUnsure);
}

TEST(CellOccupancy, BoxMatchesLimoFace)
{
  SimScan sim;
  sim.boxes = {limo_in_col(1), limo_in_col(3)};
  const CellOccupancy occ = drive(sim, -0.6, 0.1, 36);
  Box b{};
  ASSERT_TRUE(occ.box(1, b));
  EXPECT_NEAR(b.x_min, 0.73 - 0.11, 0.03);
  EXPECT_NEAR(b.y_max, -0.575 + 0.16, 0.03);
  EXPECT_FALSE(occ.box(2, b));
}

TEST(CellOccupancy, ResetForgetsEverything)
{
  SimScan sim;
  sim.boxes = {limo_in_col(1), limo_in_col(3)};
  CellOccupancy occ = drive(sim, -0.6, 0.1, 36);
  occ.reset();
  EXPECT_EQ(occ.scans(), 0);
  EXPECT_EQ(occ.state(1), CellState::kUnsure);
}
