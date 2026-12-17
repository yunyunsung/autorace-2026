#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "ar_msgs/msg/lane_path.hpp"
#include "ar_msgs/msg/plan_path.hpp"
#include "ar_plan_switch/lane_to_plan.hpp"
#include "ar_plan_switch/plan_selector.hpp"

using ar_plan_switch::PlanSelector;
using ar_plan_switch::SelectorConfig;

namespace
{
// 미션 번호 0~8 의 출처. 8(라바콘)만 미션 경로
SelectorConfig cfg_cones()
{
  SelectorConfig c;
  c.sources = {"lane", "lane", "lane", "lane", "lane", "lane", "lane", "lane", "cones"};
  c.grace = 0.3;
  return c;
}
}  // namespace

TEST(PlanSelector, RejectsTableNotNineEntries)
{
  SelectorConfig c = cfg_cones();
  c.sources.pop_back();
  EXPECT_THROW(PlanSelector s(c), std::invalid_argument);
  c = cfg_cones();
  c.sources[3] = "";
  EXPECT_THROW(PlanSelector s(c), std::invalid_argument);
}

// 출처가 lane 인 미션: 차선 경로만 넘기고 미션 경로는 버린다
TEST(PlanSelector, LaneSourceForwardsOnlyLane)
{
  PlanSelector s(cfg_cones());
  s.on_mission(0, 0.0);
  EXPECT_EQ(s.selected(), "lane");
  EXPECT_TRUE(s.forward_lane(0.1));
  EXPECT_FALSE(s.forward_mission("cones", 0.1));
}

// 미션 경로가 출처인 미션: 들어간 뒤 그 미션 경로만 넘기고, 다른 이름은 버린다
TEST(PlanSelector, MissionSourceForwardsThatMission)
{
  PlanSelector s(cfg_cones());
  s.on_mission(8, 0.0);
  EXPECT_EQ(s.selected(), "cones");
  EXPECT_TRUE(s.forward_mission("cones", 0.05));
  EXPECT_FALSE(s.forward_mission("three_lane", 0.06));
  EXPECT_FALSE(s.forward_lane(0.07));   // 미션 경로가 이미 왔으면 차선 경로는 안 넘김 (유예 중이어도)
}

// 진입 유예: 미션 경로가 아직 없으면 grace 동안 차선 경로를 계속 넘기고, 그 뒤엔 넘기지 않는다
TEST(PlanSelector, GraceKeepsLaneUntilMissionPathArrives)
{
  PlanSelector s(cfg_cones());
  s.on_mission(0, 0.0);
  s.on_mission(8, 1.0);
  EXPECT_TRUE(s.forward_lane(1.1));
  EXPECT_TRUE(s.forward_lane(1.29));
  EXPECT_FALSE(s.forward_lane(1.31));
}

// 같은 미션 번호가 계속 와도(20 Hz) 유예가 다시 시작되지 않는다
TEST(PlanSelector, RepeatedStateDoesNotRestartGrace)
{
  PlanSelector s(cfg_cones());
  s.on_mission(8, 1.0);
  s.on_mission(8, 1.25);
  EXPECT_FALSE(s.forward_lane(1.35));
}

// 미션이 끝나 출처가 lane 으로 돌아오면 바로 차선 경로를 넘긴다
TEST(PlanSelector, BackToLaneImmediately)
{
  PlanSelector s(cfg_cones());
  s.on_mission(8, 0.0);
  EXPECT_TRUE(s.forward_mission("cones", 0.5));
  s.on_mission(0, 1.0);
  EXPECT_TRUE(s.forward_lane(1.0));
  EXPECT_FALSE(s.forward_mission("cones", 1.01));
}

// 표에 범위 밖 미션 번호가 오면 lane 으로 본다
TEST(PlanSelector, OutOfRangeMissionIsLane)
{
  PlanSelector s(cfg_cones());
  s.on_mission(200, 0.0);
  EXPECT_EQ(s.selected(), "lane");
}

// 미션 경로 이름 목록 (노드가 /ar/plan/<이름> 을 구독할 것들, 중복 없이)
TEST(PlanSelector, MissionSourceNames)
{
  SelectorConfig c = cfg_cones();
  c.sources[7] = "three_lane";
  c.sources[2] = "cones";
  PlanSelector s(c);
  EXPECT_EQ(s.mission_sources(), (std::vector<std::string>{"cones", "three_lane"}));
}

// LanePath → PlanPath(PROFILE_LANE): 시각·프레임·점·신뢰도·출처·폭을 그대로
TEST(LaneToPlan, PreservesFields)
{
  ar_msgs::msg::LanePath l;
  l.header.stamp.sec = 12;
  l.header.stamp.nanosec = 345;
  l.header.frame_id = "base_link";
  l.x = {0.3f, 0.4f};
  l.y = {0.0f, -0.01f};
  l.conf = 0.7f;
  l.source = ar_msgs::msg::LanePath::SOURCE_DA_EDGE;
  l.width = 0.48f;
  const ar_msgs::msg::PlanPath p = ar_plan_switch::lane_to_plan(l);
  EXPECT_EQ(p.header.stamp.sec, 12);
  EXPECT_EQ(p.header.stamp.nanosec, 345u);
  EXPECT_EQ(p.header.frame_id, "base_link");
  EXPECT_EQ(p.profile, ar_msgs::msg::PlanPath::PROFILE_LANE);
  EXPECT_EQ(p.mission_id, 0);
  EXPECT_EQ(p.x, l.x);
  EXPECT_EQ(p.y, l.y);
  EXPECT_FLOAT_EQ(p.conf, 0.7f);
  EXPECT_EQ(p.source, ar_msgs::msg::LanePath::SOURCE_DA_EDGE);
  EXPECT_FLOAT_EQ(p.width, 0.48f);
  EXPECT_FALSE(p.stop_at_end);
  EXPECT_FLOAT_EQ(p.speed, 0.0f);
}
