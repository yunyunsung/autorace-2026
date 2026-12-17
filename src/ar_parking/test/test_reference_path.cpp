#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "ar_parking/reference_path.hpp"

using ar_parking::ParkingMap;
using ar_parking::Pose2D;
using ar_parking::ReferencePath;

TEST(ParkingMap, TargetCellMatchesDesignDoc)
{
  const ParkingMap map;
  EXPECT_NEAR(map.cell_x_min(), 1.00, 1e-9);
  EXPECT_NEAR(map.cell_x_max(), 1.50, 1e-9);
  EXPECT_NEAR(map.cell_y_max(), -0.28, 1e-9);
  EXPECT_NEAR(map.cell_y_min(), -0.87, 1e-9);
  EXPECT_NEAR(map.cell_center().x, 1.25, 1e-9);
  EXPECT_NEAR(map.cell_center().y, -0.575, 1e-9);
  EXPECT_EQ(map.white_lines().size(), 9u);   // 흰 5 + 노란 1(북) + 주황 3 (색 무관 테이프 정합용)
}

TEST(ParkingMap, CellFitCenteredMargins)
{
  const ParkingMap map;
  // 남쪽을 보고 차체 중심이 칸 중심: 뒷축 y = −0.575 + 0.10
  const auto f = ar_parking::cell_fit(map, Pose2D{1.25, -0.475, -M_PI / 2}, 0.26, 0.06, 0.11);
  EXPECT_EQ(f.corners_out, 0);
  EXPECT_NEAR(f.min_margin, 0.135, 1e-6);
}

TEST(ReferencePath, EndsAtGoalFacingSouth)
{
  const ParkingMap map;
  const auto p = ReferencePath::parking(map, 0.46, 0.26, 0.06, 0.06, 0.5);
  const auto & e = p.points().back();
  EXPECT_NEAR(e.x, 1.25, 1e-6);
  EXPECT_NEAR(e.y, -0.475, 1e-6);
  EXPECT_NEAR(e.th, -M_PI / 2, 1e-9);
  EXPECT_NEAR(p.turn_start_x(), 1.25 - 0.46, 1e-9);
  EXPECT_NEAR(p.points().front().x, -1.5, 1e-9);
}

TEST(ReferencePath, ShiftsLeftThenTurnsRight)
{
  const ParkingMap map;
  const auto p = ReferencePath::parking(map, 0.46, 0.26, 0.06, 0.06, 0.5);
  double y_before_turn = 0, k_arc = 0, k_shift_max = 0;
  for (const auto & q : p.points()) {
    if (q.x > 0.55 && q.x < p.turn_start_x() - 0.01 && std::abs(q.th) < 1e-9) {y_before_turn = q.y;}
    if (q.th < -0.3 && q.th > -1.2) {k_arc = q.k;}
    if (q.x >= 0.0 && q.x <= 0.5) {k_shift_max = std::max(k_shift_max, std::abs(q.k));}
  }
  EXPECT_NEAR(y_before_turn, 0.06, 1e-9);
  EXPECT_NEAR(k_arc, -1.0 / 0.46, 1e-9);
  EXPECT_NEAR(k_shift_max, 0.5 * 0.06 * std::pow(M_PI / 0.5, 2), 0.05);
}

TEST(ReferencePath, TooLargeRadiusThrows)
{
  const ParkingMap map;
  EXPECT_THROW(ReferencePath::parking(map, 0.60, 0.26, 0.06, 0.0, 0.5), std::invalid_argument);
}

TEST(ReferencePath, ProjectGivesSignedLateral)
{
  const ParkingMap map;
  const auto p = ReferencePath::parking(map, 0.46, 0.26, 0.06, 0.0, 0.5);
  size_t hint = 0;
  const auto pr = p.project(Pose2D{-1.0, 0.05, 0.1}, hint, 10.0);
  EXPECT_NEAR(pr.lat, 0.05, 1e-6);         // 경로보다 왼쪽
  EXPECT_NEAR(pr.dth, 0.1, 1e-9);
  EXPECT_NEAR(pr.s, 0.5, 0.011);
  EXPECT_GT(hint, 40u);
}

namespace
{
double y_at(const ar_parking::ReferencePath & rp, double x)
{
  for (const auto & q : rp.points()) {
    if (q.x >= x) {return q.y;}
  }
  return rp.points().back().y;
}
}  // namespace

// 1열은 회전이 시작선 뒤 0.15 m 에서 시작해 붙기(0.30 m)가 안 들어간다 → 붙기를 시작선 앞에서 시작
TEST(ReferencePath, ShiftCanStartBeforeTheStartLine)
{
  ar_parking::ParkingMapConfig mc;
  mc.target_col = 1;
  const ar_parking::ParkingMap map(mc);
  EXPECT_THROW(ar_parking::ReferencePath::parking(map, 0.50, 0.26, 0.06, 0.06, 0.30, -1.5, 0.01, -0.08),
    std::invalid_argument);
  const auto rp = ar_parking::ReferencePath::parking(map, 0.50, 0.26, 0.06, 0.06, 0.30, -1.5, 0.01, -0.08, -0.15);
  EXPECT_NEAR(rp.turn_start_x(), 0.15, 1e-9);
  EXPECT_NEAR(y_at(rp, -0.15), 0.0, 1e-3);
  EXPECT_NEAR(y_at(rp, 0.0), 0.03, 2e-3);
  EXPECT_NEAR(y_at(rp, 0.15), 0.06, 1e-3);
}

TEST(ReferencePath, ShiftStartsAtTheStartLineByDefault)
{
  const ar_parking::ParkingMap map{ar_parking::ParkingMapConfig{}};
  const auto rp = ar_parking::ReferencePath::parking(map, 0.50, 0.26, 0.06, 0.06, 0.30, -1.5, 0.01, -0.08);
  EXPECT_NEAR(y_at(rp, 0.0), 0.0, 1e-3);
  EXPECT_NEAR(y_at(rp, 0.15), 0.03, 2e-3);
  EXPECT_NEAR(y_at(rp, 0.30), 0.06, 1e-3);
}
