#include <gtest/gtest.h>

#include "ar_mission_template/template_mission.hpp"

using ar_mission_template::TemplateMission;

TEST(TemplateMission, InactiveForOtherMission)
{
  TemplateMission m(5, 0.1, 0.0);
  EXPECT_FALSE(m.update(3, true, 0.05).active);
}

TEST(TemplateMission, ActivePublishesLimit)
{
  TemplateMission m(5, 0.1, 0.0);
  const auto out = m.update(5, true, 0.05);
  EXPECT_TRUE(out.active);
  EXPECT_DOUBLE_EQ(out.speed_limit, 0.1);
  EXPECT_FALSE(out.done);
}

TEST(TemplateMission, DoneAfterTime)
{
  TemplateMission m(5, 0.1, 1.0);
  for (int i = 0; i < 19; ++i) {
    EXPECT_FALSE(m.update(5, true, 0.05).done) << i;
  }
  m.update(5, true, 0.05);
  EXPECT_TRUE(m.update(5, true, 0.05).done);
}

TEST(TemplateMission, TimerResetsWhenReentered)
{
  TemplateMission m(5, 0.1, 1.0);
  for (int i = 0; i < 10; ++i) {m.update(5, true, 0.05);}
  m.update(0, true, 0.05);
  bool done = false;
  for (int i = 0; i < 12; ++i) {done = m.update(5, true, 0.05).done;}
  EXPECT_FALSE(done);
}

// 재출발(WAITING, 미션 구간 안)은 주행 중이 아님: 쉬고, 다시 주행하면 타이머가 처음부터
TEST(TemplateMission, InactiveWhileNotDriving)
{
  TemplateMission m(5, 0.1, 1.0);
  for (int i = 0; i < 10; ++i) {m.update(5, true, 0.05);}
  EXPECT_FALSE(m.update(5, false, 0.05).active);
  bool done = false;
  for (int i = 0; i < 12; ++i) {done = m.update(5, true, 0.05).done;}
  EXPECT_FALSE(done);
}
