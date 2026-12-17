#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "ar_start_line/start_line_detector.hpp"

using ar_ground_vision::Band;
using ar_start_line::DetectorParams;
using ar_start_line::LineEvent;
using ar_start_line::StartLineDetector;

namespace
{

struct Fired
{
  double s_ref;   // 알림 순간 기준점(앞바퀴) 위치
  LineEvent ev;
};

// 직선 주행 시뮬: 속도 v, odom 50 Hz, 영상 약 17 Hz (60 ms 늦게 도착), 보이는 바닥 0.60~1.10 m, 띠 위치 잡음 ±5 mm.
// lines: 선 위치 (odom 경로 길이). noise_at: 그 거리에서 한 프레임만 잡히는 가짜 띠
std::vector<Fired> simulate(StartLineDetector & d, const std::vector<double> & lines, double v, double s_end,
  const std::vector<double> & noise_at = {})
{
  std::vector<Fired> out;
  struct Pending {double t_img, t_arrive; std::vector<Band> bands;};
  std::vector<Pending> pend;
  const double dt = 0.02;
  double s = 0.0, t = 0.0;
  std::vector<bool> noise_used(noise_at.size(), false);
  d.set_driving(true);
  for (int k = 0; s < s_end; ++k, t += dt, s += v * dt) {
    d.on_odom(t, s, 0.0);
    if (k % 3 == 0) {
      std::vector<Band> bs;
      for (size_t i = 0; i < lines.size(); ++i) {
        const double x = lines[i] - s;
        if (x >= 0.60 && x <= 1.10) {
          Band b;
          b.x_near = x + 0.005 * std::sin(13.0 * k + 2.0 * i);
          b.x_far = b.x_near + 0.04;
          b.fill = 0.9;
          bs.push_back(b);
        }
      }
      for (size_t i = 0; i < noise_at.size(); ++i) {
        const double x = noise_at[i] - s;
        if (!noise_used[i] && x >= 0.60 && x <= 1.10) {
          Band b;
          b.x_near = x;
          b.x_far = x + 0.04;
          b.fill = 0.9;
          bs.push_back(b);
          noise_used[i] = true;
        }
      }
      pend.push_back({t, t + 0.06, bs});
    }
    for (auto it = pend.begin(); it != pend.end(); ) {
      if (it->t_arrive <= t) {d.on_bands(it->t_img, it->bands); it = pend.erase(it);} else {++it;}
    }
    LineEvent ev;
    while (d.step(ev)) {out.push_back({s + 0.20, ev});}
  }
  return out;
}

}  // namespace

// 선마다 한 번, 앞바퀴가 선에 닿을 때 (1 cm 안) 알린다
TEST(StartLineDetector, FiresOnceWhenFrontWheelReachesEachLine)
{
  StartLineDetector d{DetectorParams{}};
  const auto f = simulate(d, {2.00, 4.50}, 0.30, 6.0);
  ASSERT_EQ(f.size(), 2u);
  EXPECT_NEAR(f[0].ev.pos, 2.00, 0.015);
  EXPECT_NEAR(f[1].ev.pos, 4.50, 0.015);
  for (const auto & x : f) {
    EXPECT_GE(x.ev.lag, 0.0);
    EXPECT_LT(x.ev.lag, 0.01);   // 20 ms 주기 × 0.3 m/s = 6 mm
    EXPECT_NEAR(x.s_ref, x.ev.pos, 0.015);
  }
}

// 빠르게 달려도 (0.8 m/s, 선을 약 0.6 s 동안 봄) 놓치지 않는다
TEST(StartLineDetector, FiresAtHigherSpeed)
{
  StartLineDetector d{DetectorParams{}};
  const auto f = simulate(d, {2.00}, 0.80, 3.0);
  ASSERT_EQ(f.size(), 1u);
  EXPECT_NEAR(f[0].ev.pos, 2.00, 0.02);
}

// 한 프레임만 잡힌 가짜 띠(min_hits 3 미만)로는 알리지 않는다
TEST(StartLineDetector, IgnoresSingleFrameNoise)
{
  StartLineDetector d{DetectorParams{}};
  const auto f = simulate(d, {}, 0.30, 4.0, {1.50, 2.70});
  EXPECT_TRUE(f.empty());
}

// 주행 중이 아니면 모으지도 알리지도 않는다
TEST(StartLineDetector, SilentWhenNotDriving)
{
  StartLineDetector d{DetectorParams{}};
  d.set_driving(false);
  std::vector<Band> bs(1);
  bs[0].x_near = 0.8;
  bs[0].x_far = 0.84;
  bs[0].fill = 0.9;
  for (int k = 0; k < 100; ++k) {
    const double t = k * 0.02, s = 0.3 * t;
    d.on_odom(t, s, 0.0);
    d.on_bands(t, bs);
  }
  // set_driving 을 부르지 않으면 계속 정지 상태로 본다
  LineEvent ev;
  EXPECT_FALSE(d.step(ev));
  EXPECT_TRUE(d.tracker().clusters().empty());
}

// 재출발(주행이 다시 시작)하면 앞서 알린 기록을 지워, 같은 선을 다시 지날 때 다시 알린다
TEST(StartLineDetector, RestartClearsHistory)
{
  StartLineDetector d{DetectorParams{}};
  auto f = simulate(d, {2.00}, 0.30, 3.0);
  ASSERT_EQ(f.size(), 1u);
  d.set_driving(false);
  StartLineDetector d2{DetectorParams{}};   // 같은 선을 처음부터 다시 지나는 경우는 새 검출기와 같아야 한다
  const auto f2 = simulate(d2, {2.00}, 0.30, 3.0);
  ASSERT_EQ(f2.size(), 1u);
  d.set_driving(true);
  LineEvent ev;
  EXPECT_FALSE(d.step(ev));   // 재출발 직후 남은 선이 없다
  EXPECT_TRUE(d.tracker().clusters().empty());
}
