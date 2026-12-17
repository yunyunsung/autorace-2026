#include <gtest/gtest.h>

#include <cmath>

#include "ar_mission_manager/odom_distance.hpp"

using ar_mission_manager::OdomDistance;

TEST(OdomDistance, FirstSampleIsZero)
{
  OdomDistance d;
  EXPECT_DOUBLE_EQ(d.update(3.0, 4.0), 0.0);
}

TEST(OdomDistance, ReturnsStepLength)
{
  OdomDistance d;
  d.update(0.0, 0.0);
  EXPECT_NEAR(d.update(0.3, 0.4), 0.5, 1e-9);
}

TEST(OdomDistance, JumpIgnoredAndRebased)
{
  OdomDistance d(1.0);
  d.update(0.0, 0.0);
  EXPECT_DOUBLE_EQ(d.update(5.0, 0.0), 0.0);
  EXPECT_NEAR(d.update(5.1, 0.0), 0.1, 1e-9);
}

TEST(OdomDistance, ResetMakesNextFirst)
{
  OdomDistance d;
  d.update(0.0, 0.0);
  d.reset();
  EXPECT_DOUBLE_EQ(d.update(0.5, 0.0), 0.0);
}

// NaN/inf 샘플은 무시한다 (기준점을 망가뜨리지 않고 거리로도 치지 않음)
TEST(OdomDistance, NonFiniteSampleIgnored)
{
  OdomDistance d;
  d.update(0.0, 0.0);
  EXPECT_DOUBLE_EQ(d.update(std::nan(""), 0.0), 0.0);
  EXPECT_DOUBLE_EQ(d.update(0.0, INFINITY), 0.0);
  EXPECT_NEAR(d.update(0.2, 0.0), 0.2, 1e-9);
}
