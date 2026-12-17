#include <gtest/gtest.h>

#include <vector>

#include "ar_ground_vision/stopline_tracker.hpp"

using ar_ground_vision::Band;
using ar_ground_vision::StopLineTracker;
using ar_ground_vision::StopTarget;
using ar_ground_vision::TrackerParams;

namespace
{
Band band(double x, bool clipped = false)
{
  Band b;
  b.x_near = x;
  b.x_far = x + 0.04;
  b.fill = 0.9;
  b.clipped = clipped;
  return b;
}

// 선 위치 lines (odom 경로 길이) 를 차가 s0 → s1 로 가며 본다. 보이는 거리 [x_lo, x_hi] 의 선만 잡힌다
void drive(StopLineTracker & t, const std::vector<double> & lines, double s0, double s1,
  double x_lo = 0.60, double x_hi = 1.10, double step = 0.01)
{
  for (double s = s0; s <= s1 + 1e-9; s += step) {
    std::vector<Band> bs;
    for (double L : lines) {
      const double x = L - s;
      if (x >= x_lo && x <= x_hi) {bs.push_back(band(x));}
    }
    t.add(s, bs);
  }
}
}  // namespace

// 같은 선을 여러 번 보면 한 묶음, 위치는 가중 평균
TEST(StopLineTracker, ClustersRepeatedSightings)
{
  StopLineTracker t{TrackerParams{}};
  t.add(0.0, {band(1.00)});
  t.add(0.10, {band(0.92)});
  t.add(0.20, {band(0.81)});
  ASSERT_EQ(t.clusters().size(), 1u);
  EXPECT_NEAR(t.clusters()[0].pos, 1.01, 0.006);
  EXPECT_EQ(t.clusters()[0].hits, 3);
  const StopTarget g = t.target(0.0);
  EXPECT_TRUE(g.has);
  EXPECT_FALSE(g.confirmed);   // 짝 선이 아직 없음
}

// 정지선 뒤 0.57 m 에 맞은편 선이 잡히면 정지선 확정. 맞은편 선은 정지선 후보가 아님
TEST(StopLineTracker, ConfirmsByPartnerLine)
{
  StopLineTracker t{TrackerParams{}};
  // 정지선은 0.6 m 에서 화면 아래로 사라지고(s=1.40), 그 뒤 맞은편 선이 1.1 m 안으로 들어온다(s=1.47). bag 과 같은 순서
  drive(t, {2.00, 2.57}, 0.80, 1.43);
  EXPECT_FALSE(t.target(1.43 + 0.10).confirmed);
  drive(t, {2.00, 2.57}, 1.44, 1.50);
  ASSERT_EQ(t.clusters().size(), 2u);
  const StopTarget g = t.target(1.50 + 0.20 - 0.10);   // 앞바퀴(뒷축 + 0.2)가 정지선 0.3 m 앞
  ASSERT_TRUE(g.has);
  EXPECT_NEAR(g.pos, 2.00, 0.005);
  EXPECT_TRUE(g.confirmed);
}

// 11/09 bag lap 2 재현: 1.03~1.10 m 측정 6프레임이 −0.12 m 치우쳐도(먼 측정), 가까운 측정이 들어오면 한 묶음으로
// 합쳐지고 위치는 가까운 측정으로. 치우친 묶음이 맞은편 선과 짝이 돼 정지선으로 뽑히면 안 된다 (12 cm 일찍 섬)
TEST(StopLineTracker, BiasedFarSightingsDoNotSplitStopLine)
{
  StopLineTracker t{TrackerParams{}};
  const double L = 11.21, far = 11.74;
  double s = 10.0;
  for (int k = 0; k < 6; ++k, s += 0.035) {t.add(s, {band(L - 0.12 - s)});}   // x 1.09 → 0.92, 위치 11.09
  for (; s <= L - 0.60; s += 0.035) {t.add(s, {band(L - s)});}                  // x 0.89 → 0.60, 위치 11.21
  for (; s <= L - 0.50; s += 0.035) {
    std::vector<Band> bs;
    if (far - s <= 1.10) {bs.push_back(band(far - s));}
    t.add(s, bs);
  }
  const StopTarget g = t.target(s + 0.20 - 0.10);
  ASSERT_TRUE(g.has);
  EXPECT_TRUE(g.confirmed);
  EXPECT_NEAR(g.pos, L, 0.005);
}

// M1: 시작선(정지선 0.88 앞)은 짝이 없어 확정되지 않는다
TEST(StopLineTracker, StartLineBeforeStopLineIsNotConfirmed)
{
  StopLineTracker t{TrackerParams{}};
  drive(t, {1.12, 2.00, 2.51}, 0.20, 0.55);   // 시작선이 0.6 m 까지
  const StopTarget g = t.target(0.55);
  ASSERT_TRUE(g.has);
  EXPECT_NEAR(g.pos, 1.12, 0.005);
  EXPECT_FALSE(g.confirmed);
  drive(t, {1.12, 2.00, 2.51}, 0.56, 1.42);   // 지나서 정지선까지
  const StopTarget g2 = t.target(1.42 + 0.20 - 0.10);
  ASSERT_TRUE(g2.has);
  EXPECT_NEAR(g2.pos, 2.00, 0.005);
  EXPECT_TRUE(g2.confirmed);
}

// 먼 띠(> meas_x_max)와 화면 아래끝에 걸친 띠는 쓰지 않는다
TEST(StopLineTracker, IgnoresFarAndClippedBands)
{
  StopLineTracker t{TrackerParams{}};
  t.add(0.0, {band(1.30), band(0.58, true)});
  EXPECT_TRUE(t.clusters().empty());
}

// 뒤로 지나간 선은 잊는다
TEST(StopLineTracker, ForgetsLinesFarBehind)
{
  StopLineTracker t{TrackerParams{}};
  drive(t, {1.0}, 0.0, 0.40);
  ASSERT_EQ(t.clusters().size(), 1u);
  t.add(2.5, {});
  EXPECT_TRUE(t.clusters().empty());
}

// 지나친 선(s_min 보다 뒤)은 후보가 아니다
TEST(StopLineTracker, TargetSkipsLinesBehindSMin)
{
  StopLineTracker t{TrackerParams{}};
  drive(t, {1.0, 1.9}, 0.0, 0.85);
  const StopTarget g = t.target(1.1);
  ASSERT_TRUE(g.has);
  EXPECT_NEAR(g.pos, 1.9, 0.005);
}
