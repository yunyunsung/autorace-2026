#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "ar_parking/front_guard.hpp"

using ar_parking::front_guard;
using ar_parking::GuardParams;

namespace
{
// 1° 간격 360개 스캔, 기본은 아무것도 없음(inf). 라이다 좌표에서 (x, y) 점을 넣는다
struct Scan
{
  std::vector<float> r = std::vector<float>(360, std::numeric_limits<float>::infinity());
  double amin = -M_PI, inc = M_PI / 180.0;
  void put(const GuardParams & p, double bx, double by)   // base_link 점 → 라이다 거리·각
  {
    const double yaw = p.lidar_yaw_deg * M_PI / 180.0;
    const double dx = bx - p.lidar_x, dy = by - p.lidar_y;
    const double lx = std::cos(-yaw) * dx - std::sin(-yaw) * dy;
    const double ly = std::sin(-yaw) * dx + std::cos(-yaw) * dy;
    const int i = static_cast<int>(std::lround((std::atan2(ly, lx) - amin) / inc)) % 360;
    r[i] = static_cast<float>(std::hypot(lx, ly));
  }
};
}  // namespace

TEST(FrontGuard, EmptyScanNotBlocked)
{
  const GuardParams p;
  Scan s;
  const auto g = front_guard(s.r, s.amin, s.inc, p);
  EXPECT_FALSE(g.blocked);
  EXPECT_EQ(g.points, 0);
  EXPECT_LT(g.min_gap, 0.0);
}

// 앞범퍼(0.26) 앞 8 cm 에 물체 (2행 LIMO 뒷면) → 막힘
TEST(FrontGuard, ObjectJustAheadBlocks)
{
  const GuardParams p;
  Scan s;
  for (double y = -0.08; y <= 0.08; y += 0.02) {s.put(p, 0.34, y);}
  const auto g = front_guard(s.r, s.amin, s.inc, p);
  EXPECT_TRUE(g.blocked);
  EXPECT_GE(g.points, 2);
  EXPECT_NEAR(g.min_gap, 0.08, 0.01);
}

// 앞 20 cm (정상 주차 끝에서 2행 LIMO 까지 약 29 cm) → 막힘 아님, 거리만 알려 줌
TEST(FrontGuard, ObjectFartherNotBlocked)
{
  const GuardParams p;
  Scan s;
  for (double y = -0.08; y <= 0.08; y += 0.02) {s.put(p, 0.46, y);}
  const auto g = front_guard(s.r, s.amin, s.inc, p);
  EXPECT_FALSE(g.blocked);
  EXPECT_NEAR(g.min_gap, 0.20, 0.01);
}

// 옆 칸 LIMO (차 폭 밖) 는 가까워도 막힘 아님
TEST(FrontGuard, SideObjectIgnored)
{
  const GuardParams p;
  Scan s;
  for (double x = 0.28; x <= 0.36; x += 0.02) {s.put(p, x, -0.30);}
  EXPECT_FALSE(front_guard(s.r, s.amin, s.inc, p).blocked);
}

// 점 하나(잡음)는 무시, 잘못된 값(NaN)도 무시
TEST(FrontGuard, SinglePointAndNanIgnored)
{
  const GuardParams p;
  Scan s;
  s.put(p, 0.32, 0.0);
  s.r[10] = std::numeric_limits<float>::quiet_NaN();
  const auto g = front_guard(s.r, s.amin, s.inc, p);
  EXPECT_FALSE(g.blocked);
  EXPECT_EQ(g.points, 1);
}
