// 직접 운전 미션(M4 주차·M7 3차선·M8 라바콘) → 차선 주행 전환 (11-15).
// 미션이 끝날 때 차선 추종기의 엉뚱한 상태가 그대로 넘어가 조향·속도가 튀었다 (22:12·22:17 bag).
// 전환 구간: 출발점(실제 속도·마지막으로 움직이던 조향)에서 차선 출력으로 서서히 옮긴다.
#include <gtest/gtest.h>

#include "ar_lane_follower/mission_handoff.hpp"

using ar_lane_follower::HandoffConfig;
using ar_lane_follower::MissionHandoff;

namespace
{
HandoffConfig cfg()
{
  HandoffConfig c;
  c.direct_missions = {4, 7, 8};
  c.accel = 0.4;
  c.t_min = 0.5;
  c.t_max = 2.0;
  c.cmd_max_age = 0.5;
  c.moving_speed = 0.05;
  return c;
}

// 3차선(7) 주행 중 0.3 m/s·조향 +0.5 로 가다가 t=10 에 갈림길(2)로 넘어간다
MissionHandoff leave_three_lane(double v_goal = 0.81)
{
  MissionHandoff h(cfg());
  h.on_mission(9.0, 7, true, v_goal);
  h.on_speed(0.3);
  h.on_final_cmd(9.9, 0.3, 0.5);
  h.on_mission(10.0, 2, true, v_goal);
  return h;
}
}  // namespace

TEST(MissionHandoff, PassesThroughWhenIdle)
{
  MissionHandoff h(cfg());
  double v = 0.81, st = -0.2;
  h.apply(1.0, v, st);
  EXPECT_DOUBLE_EQ(v, 0.81);
  EXPECT_DOUBLE_EQ(st, -0.2);
  EXPECT_FALSE(h.active(1.0));
}

TEST(MissionHandoff, StartsWhenLeavingDirectMission)
{
  MissionHandoff h(cfg());
  EXPECT_FALSE(h.on_mission(9.0, 7, true, 0.81));
  h.on_speed(0.3);
  h.on_final_cmd(9.9, 0.3, 0.5);
  EXPECT_TRUE(h.on_mission(10.0, 2, true, 0.81));
  EXPECT_TRUE(h.active(10.0));
  EXPECT_DOUBLE_EQ(h.start().v, 0.3);
  EXPECT_DOUBLE_EQ(h.start().steer, 0.5);
}

TEST(MissionHandoff, NoStartWhenNotDriving)
{
  MissionHandoff h(cfg());
  h.on_mission(9.0, 7, true, 0.81);
  EXPECT_FALSE(h.on_mission(10.0, 2, false, 0.81));
  EXPECT_FALSE(h.active(10.0));
}

TEST(MissionHandoff, NoStartBetweenLaneMissions)
{
  MissionHandoff h(cfg());
  h.on_mission(9.0, 3, true, 0.3);   // 보행자는 차선 주행이 계속 몬다
  EXPECT_FALSE(h.on_mission(10.0, 0, true, 0.3));
  EXPECT_FALSE(h.active(10.0));
}

// 3차선 노드는 끝날 때 정지(0) 를 먼저 보낸다: 그 0 이 아니라 움직이던 명령·실제 속도에서 출발
TEST(MissionHandoff, IgnoresStopCommandSentAtMissionEnd)
{
  MissionHandoff h(cfg());
  h.on_mission(9.0, 7, true, 0.81);
  h.on_final_cmd(9.8, 0.3, 0.5);
  h.on_final_cmd(9.95, 0.0, 0.0);
  h.on_speed(0.28);
  ASSERT_TRUE(h.on_mission(10.0, 2, true, 0.81));
  EXPECT_DOUBLE_EQ(h.start().v, 0.28);
  EXPECT_DOUBLE_EQ(h.start().steer, 0.5);
}

TEST(MissionHandoff, StaleCommandStartsSteerFromZero)
{
  MissionHandoff h(cfg());
  h.on_mission(9.0, 7, true, 0.81);
  h.on_final_cmd(9.0, 0.3, 0.5);
  h.on_speed(0.3);
  ASSERT_TRUE(h.on_mission(10.0, 2, true, 0.81));   // 마지막으로 움직이던 명령이 1 초 전
  EXPECT_DOUBLE_EQ(h.start().steer, 0.0);
}

TEST(MissionHandoff, ReversingEndStartsFromZeroSpeed)
{
  MissionHandoff h(cfg());
  h.on_mission(9.0, 4, true, 0.81);   // 주차는 후진으로 끝날 수 있다
  h.on_final_cmd(9.9, -0.2, 0.3);
  h.on_speed(-0.2);
  ASSERT_TRUE(h.on_mission(10.0, 0, true, 0.81));
  EXPECT_DOUBLE_EQ(h.start().v, 0.0);
}

TEST(MissionHandoff, SpeedRisesAtHandoffAccel)
{
  MissionHandoff h = leave_three_lane();
  double v = 0.81, st = 0.0;
  h.apply(10.5, v, st);   // 0.3 + 0.4 × 0.5
  EXPECT_NEAR(v, 0.5, 1e-9);
  v = 0.81;
  h.apply(12.0, v, st);   // 차선 출력보다 크게는 안 낸다
  EXPECT_NEAR(v, 0.81, 1e-9);
}

// 정지·차선 잃음 등으로 차선 쪽이 속도를 줄이면 늦추지 않고 바로 따른다 (천천히 맞추는 건 올릴 때만)
TEST(MissionHandoff, SpeedDecreasePassesImmediately)
{
  MissionHandoff h = leave_three_lane();
  double v = 0.0, st = 0.0;
  h.apply(10.1, v, st);
  EXPECT_DOUBLE_EQ(v, 0.0);
}

TEST(MissionHandoff, SteerBlendsOverDuration)
{
  MissionHandoff h = leave_three_lane(0.81);   // (0.81 − 0.3) / 0.4 = 1.275 s
  EXPECT_NEAR(h.duration(), 1.275, 1e-9);
  double v = 0.81, st = -0.3;
  h.apply(10.0, v, st);
  EXPECT_NEAR(st, 0.5, 1e-9);
  v = 0.81; st = -0.3;
  h.apply(10.0 + 1.275 / 2, v, st);
  EXPECT_NEAR(st, 0.1, 1e-9);
  v = 0.81; st = -0.3;
  h.apply(10.0 + 1.3, v, st);
  EXPECT_NEAR(st, -0.3, 1e-9);
}

TEST(MissionHandoff, DurationIsClamped)
{
  EXPECT_NEAR(leave_three_lane(0.31).duration(), 0.5, 1e-9);   // 속도 차이 작음 → 최소
  EXPECT_NEAR(leave_three_lane(1.5).duration(), 2.0, 1e-9);    // 속도 차이 큼 → 최대
}

TEST(MissionHandoff, EnteringDirectMissionCancels)
{
  MissionHandoff h = leave_three_lane();
  EXPECT_FALSE(h.on_mission(10.3, 8, true, 0.81));   // 갈림길 → 라바콘 (라바콘이 몬다)
  EXPECT_FALSE(h.active(10.3));
  double v = 0.81, st = -0.3;
  h.apply(10.4, v, st);
  EXPECT_DOUBLE_EQ(v, 0.81);
  EXPECT_DOUBLE_EQ(st, -0.3);
}

TEST(MissionHandoff, StopDrivingCancels)
{
  MissionHandoff h = leave_three_lane();
  h.on_mission(10.2, 2, false, 0.81);   // stop·정지 버튼
  EXPECT_FALSE(h.active(10.2));
}

TEST(MissionHandoff, EndsAfterDurationAndSpeedReached)
{
  MissionHandoff h = leave_three_lane(0.81);
  double v = 0.81, st = 0.0;
  h.apply(11.0, v, st);
  EXPECT_TRUE(h.active(11.0));
  v = 0.81; st = 0.0;
  h.apply(11.4, v, st);   // 1.275 s 지남, 속도도 0.3 + 0.4 × 1.4 ≥ 0.81
  EXPECT_FALSE(h.active(11.4));
}
