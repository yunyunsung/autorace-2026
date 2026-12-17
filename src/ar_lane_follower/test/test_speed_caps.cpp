// 미션별 차선 주행 속도 상한 (11-15): 다음 미션 속도로 미리 맞춤 + 지금 미션 속도 (M2 갈림길: 섬 꼬리를 밟아서)
#include <gtest/gtest.h>

#include <vector>

#include "ar_lane_follower/speed_caps.hpp"

using ar_lane_follower::mission_speed_cap;

namespace
{
const std::vector<double> kNext{7.0, 0.3};   // 다음 미션이 M7 이면 0.3
const std::vector<double> kCur{2.0, 0.5};    // 지금 미션이 M2 면 0.5
}

TEST(SpeedCaps, NoneWhenNoMatch)
{
  EXPECT_DOUBLE_EQ(mission_speed_cap(kNext, kCur, 0, 8, true), 0.0);
}

TEST(SpeedCaps, NextMissionCapDuringPreviousMission)
{
  EXPECT_DOUBLE_EQ(mission_speed_cap(kNext, kCur, 3, 7, true), 0.3);   // 보행자 중, 다음 3차선
  EXPECT_DOUBLE_EQ(mission_speed_cap(kNext, kCur, 0, 7, true), 0.3);   // 미션 사이
}

TEST(SpeedCaps, NextCapNotInsideThatMission)
{
  EXPECT_DOUBLE_EQ(mission_speed_cap(kNext, kCur, 7, 2, true), 0.0);
}

TEST(SpeedCaps, CurrentMissionCap)
{
  EXPECT_DOUBLE_EQ(mission_speed_cap(kNext, kCur, 2, 8, true), 0.5);   // 갈림길 중
}

TEST(SpeedCaps, BothTakeLower)
{
  EXPECT_DOUBLE_EQ(mission_speed_cap({8.0, 0.4}, kCur, 2, 8, true), 0.4);
}

TEST(SpeedCaps, NoneWhenNotDriving)
{
  EXPECT_DOUBLE_EQ(mission_speed_cap(kNext, kCur, 2, 8, false), 0.0);
}
