#include <gtest/gtest.h>

#include "ar_parking/column_choice.hpp"
#include "sim_world.hpp"

using namespace ar_parking_test;   // NOLINT
using ar_parking::CellOccupancy;
using ar_parking::CellState;
using ar_parking::ColumnAction;
using ar_parking::decide_at_deadline;
using ar_parking::early_choice;

namespace
{
// LIMO 가 있는 열 목록으로, 회랑 중앙을 x0 → x1 로 2 cm 마다 스캔하며 감
CellOccupancy occ_for(std::vector<int> blocked, double x0, double x1)
{
  SimScan sim;
  for (int c : blocked) {sim.boxes.push_back(limo_in_col(c));}
  CellOccupancy occ(ar_parking::ParkingMapConfig{}, ar_parking::CellScanParams{});
  for (double x = x0; x <= x1 + 1e-9; x += 0.02) {
    const Pose2D pose{x, 0.0, 0.0};
    occ.add_scan(pose, sim.make(pose), sim.angle_min(), sim.angle_increment());
  }
  return occ;
}
}  // namespace

TEST(ColumnChoice, FreeColumnIsEntered)
{
  const CellOccupancy occ = occ_for({2, 3}, -0.6, 0.1);
  ASSERT_EQ(occ.state(1), CellState::kFree);
  EXPECT_EQ(decide_at_deadline(occ, 1), ColumnAction::kEnter);
}

TEST(ColumnChoice, BlockedColumnIsPassed)
{
  const CellOccupancy occ = occ_for({1, 3}, -0.6, 0.1);
  EXPECT_EQ(decide_at_deadline(occ, 1), ColumnAction::kPass);
}

// 애매(본 횟수 부족)해도 다음 열보다 덜 막혀 보이면 들어간다
TEST(ColumnChoice, UnsureButLessHitThanNextIsEntered)
{
  const CellOccupancy occ = occ_for({2, 3}, 0.0, 0.1);
  ASSERT_EQ(occ.state(1), CellState::kUnsure);
  EXPECT_EQ(decide_at_deadline(occ, 1), ColumnAction::kEnter);
}

// 애매하고 다음 열보다 더 막혀 보이면 지나간다 (1열에 덩어리가 찍힌 스캔이 절반 미만이라 막힘은 아님)
TEST(ColumnChoice, UnsureAndMoreHitThanNextIsPassed)
{
  SimScan with, without;
  with.boxes = {limo_in_col(1), limo_in_col(3)};
  without.boxes = {limo_in_col(3)};
  CellOccupancy occ(ar_parking::ParkingMapConfig{}, ar_parking::CellScanParams{});
  int i = 0;
  for (double x = -0.6; x <= 0.1 + 1e-9; x += 0.02, ++i) {
    const Pose2D pose{x, 0.0, 0.0};
    const SimScan & s = (i % 3 == 0) ? with : without;   // 세 번에 한 번만 1열 LIMO 가 찍힘
    occ.add_scan(pose, s.make(pose), s.angle_min(), s.angle_increment());
  }
  ASSERT_EQ(occ.state(1), CellState::kUnsure);
  EXPECT_EQ(decide_at_deadline(occ, 1), ColumnAction::kPass);
}

// 스캔이 하나도 없으면(비율·관통 모두 같음) 지나간다
TEST(ColumnChoice, TieWithoutEvidenceIsPassed)
{
  const CellOccupancy occ(ar_parking::ParkingMapConfig{}, ar_parking::CellScanParams{});
  EXPECT_EQ(decide_at_deadline(occ, 1), ColumnAction::kPass);
  EXPECT_EQ(decide_at_deadline(occ, 2), ColumnAction::kPass);
}

// 비율이 같으면 관통 빔이 많은 쪽
TEST(ColumnChoice, TieGoesToMoreThroughBeams)
{
  const CellOccupancy occ = occ_for({}, 0.0, 0.1);   // 아무것도 없음, 본 횟수 부족 → 1·2열 모두 애매, 비율 0
  ASSERT_EQ(occ.state(1), CellState::kUnsure);
  ASSERT_GT(occ.stats(1).through_beams, occ.stats(2).through_beams);
  EXPECT_EQ(decide_at_deadline(occ, 1), ColumnAction::kEnter);
}

TEST(ColumnChoice, LastColumnEntersUnlessBlocked)
{
  EXPECT_EQ(decide_at_deadline(CellOccupancy(ar_parking::ParkingMapConfig{}, ar_parking::CellScanParams{}), 3),
    ColumnAction::kEnter);
  EXPECT_EQ(decide_at_deadline(occ_for({1, 2}, -0.6, 1.1), 3), ColumnAction::kEnter);
  EXPECT_EQ(decide_at_deadline(occ_for({1, 2, 3}, -0.6, 1.1), 3), ColumnAction::kStop);
}

TEST(ColumnChoice, EarlyChoiceNeedsFreeColumnBehindBlockedOnes)
{
  EXPECT_EQ(early_choice(occ_for({2, 3}, -0.6, 0.0), 1), 1);
  EXPECT_EQ(early_choice(occ_for({1, 3}, -0.6, 0.0), 1), 2);
  EXPECT_EQ(early_choice(occ_for({1, 2}, -0.6, 0.6), 1), 3);
  EXPECT_EQ(early_choice(occ_for({1, 3}, -0.6, -0.5), 1), 0);   // 아직 2열을 충분히 못 봄
  EXPECT_EQ(early_choice(occ_for({1, 3}, -0.6, 0.6), 3), 0);    // 2열은 이미 지나침, 3열은 막힘
}

// 막힌 칸을 하나도 못 봤으면 미리 정하지 않는다: 라이다가 LIMO 를 실제로 잡는다는 증거가 없다
// (전부 0 만 내보내는 고장 스캔도 "빈 칸"으로 보이기 때문). 기한 규칙으로 넘긴다
TEST(ColumnChoice, EarlyChoiceNeedsAtLeastOneBlockedColumn)
{
  const CellOccupancy nothing = occ_for({}, -0.6, 0.0);
  ASSERT_EQ(nothing.state(1), CellState::kFree);
  EXPECT_EQ(early_choice(nothing, 1), 0);

  CellOccupancy dead(ar_parking::ParkingMapConfig{}, ar_parking::CellScanParams{});
  const std::vector<float> zeros(720, 0.0f);
  for (double x = -0.6; x <= 0.0; x += 0.02) {
    dead.add_scan(Pose2D{x, 0.0, 0.0}, zeros, -M_PI, 2.0 * M_PI / 720);
  }
  ASSERT_EQ(dead.state(1), CellState::kFree);
  EXPECT_EQ(early_choice(dead, 1), 0);
}
