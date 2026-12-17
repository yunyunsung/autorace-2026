#include <gtest/gtest.h>

#include <vector>

#include "ar_slow_zone/slow_zone.hpp"

using ar_slow_zone::SlowZone;

namespace
{
constexpr uint8_t kWaiting = 0, kDriving = 1, kFinished = 2;   // MissionState.RUN_*
}

// 서행 미션(5 방지턱·6 서행 유도선)에서 주행 중일 때만 서행
TEST(SlowZone, OnlyInSlowMissionsWhileDriving)
{
  SlowZone z({5, 6});
  EXPECT_TRUE(z.update(5, kDriving).slow);
  EXPECT_TRUE(z.update(6, kDriving).slow);
  EXPECT_FALSE(z.update(3, kDriving).slow);
  EXPECT_FALSE(z.update(0, kDriving).slow);
  EXPECT_FALSE(z.update(5, kWaiting).slow);
  EXPECT_FALSE(z.update(6, kFinished).slow);
}

// 서행 구간을 벗어나는 순간 false 를 한 번 보내 바로 풀고, 그 뒤엔 보내지 않는다
TEST(SlowZone, SendsFalseOnceWhenLeaving)
{
  SlowZone z({5, 6});
  auto d = z.update(0, kDriving);
  EXPECT_FALSE(d.publish);                  // 처음부터 밖: 보낼 것 없음
  d = z.update(5, kDriving);
  EXPECT_TRUE(d.publish && d.slow);
  d = z.update(5, kDriving);
  EXPECT_TRUE(d.publish && d.slow);         // 안에 있는 동안 계속 (control timeout 0.3 s 안에)
  d = z.update(3, kDriving);
  EXPECT_TRUE(d.publish);
  EXPECT_FALSE(d.slow);                     // 나가는 순간 false 한 번
  d = z.update(3, kDriving);
  EXPECT_FALSE(d.publish);
}

TEST(SlowZone, EmptyListNeverSlow)
{
  SlowZone z({});
  EXPECT_FALSE(z.update(5, kDriving).slow);
}
