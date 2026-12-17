#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "ar_cmd_switch/cmd_selector.hpp"

using namespace ar_cmd_switch;  // NOLINT

namespace
{
std::array<ModeConfig, 9> modes()
{
  std::array<ModeConfig, 9> m;
  m[0] = {Mode::kLane, 0.0, OnStale::kStop};
  m[1] = {Mode::kLaneMissionSpeed, 0.0, OnStale::kStop};
  m[2] = {Mode::kMission, 0.0, OnStale::kStop};
  m[3] = {Mode::kLaneMissionSpeed, 0.0, OnStale::kStop};
  m[4] = {Mode::kMission, 0.0, OnStale::kStop};
  m[5] = {Mode::kLaneSpeedCap, 0.2, OnStale::kStop};
  m[6] = {Mode::kLaneSpeedCap, 0.2, OnStale::kStop};
  m[7] = {Mode::kMission, 0.0, OnStale::kStop};
  m[8] = {Mode::kMission, 0.0, OnStale::kStop};
  return m;
}

// 주행 중, 모든 입력이 `now`에 도착
SelectorInputs fresh(uint8_t mission_id, double now)
{
  SelectorInputs in;
  in.run_state = 1;
  in.mission_id = mission_id;
  in.state_stamp = in.lane_stamp = in.mission_stamp = in.speed_limit_stamp = now;
  in.lane = {0.4, 0.1};
  return in;
}

SelectorInputs at(SelectorInputs in, double now)
{
  in.state_stamp = in.lane_stamp = in.mission_stamp = in.speed_limit_stamp = now;
  return in;
}

// t-1에 같은 입력으로 한 번 select해 t에는 handoff가 끝나 있게
Cmd settled(CmdSelector & sel, const SelectorInputs & in, double t)
{
  sel.select(at(in, t - 1.0), t - 1.0);
  return sel.select(at(in, t), t);
}

CmdSelector make() {return CmdSelector(SelectorParams{}, modes());}
}  // namespace

TEST(CmdSelector, NothingReceivedStops)
{
  auto sel = make();
  const Cmd c = sel.select(SelectorInputs{}, 0.0);
  EXPECT_DOUBLE_EQ(c.speed, 0.0);
  EXPECT_DOUBLE_EQ(c.steer, 0.0);
}

TEST(CmdSelector, StopsWhenNotDriving)
{
  auto sel = make();
  auto in = fresh(0, 10.0);
  in.run_state = 0;
  EXPECT_DOUBLE_EQ(settled(sel, in, 10.0).speed, 0.0);
  in.run_state = 2;
  EXPECT_DOUBLE_EQ(settled(sel, in, 20.0).speed, 0.0);
}

TEST(CmdSelector, StopsOnEstop)
{
  auto sel = make();
  auto in = fresh(0, 10.0);
  in.estop = true;
  EXPECT_DOUBLE_EQ(settled(sel, in, 10.0).speed, 0.0);
}

TEST(CmdSelector, StopsWhenStateStale)
{
  auto sel = make();
  settled(sel, fresh(0, 10.0), 10.0);
  auto in = fresh(0, 11.0);
  in.state_stamp = 11.0 - 0.6;
  EXPECT_DOUBLE_EQ(sel.select(in, 11.0).speed, 0.0);
}

TEST(CmdSelector, LanePassThrough)
{
  auto sel = make();
  const Cmd c = settled(sel, fresh(0, 10.0), 10.0);
  EXPECT_DOUBLE_EQ(c.speed, 0.4);
  EXPECT_DOUBLE_EQ(c.steer, 0.1);
}

TEST(CmdSelector, SpeedCapKeepsSteer)
{
  auto sel = make();
  const Cmd c = settled(sel, fresh(5, 10.0), 10.0);
  EXPECT_DOUBLE_EQ(c.speed, 0.2);
  EXPECT_DOUBLE_EQ(c.steer, 0.1);
}

TEST(CmdSelector, MissionSpeedUsesMin)
{
  auto sel = make();
  auto in = fresh(3, 10.0);
  in.speed_limit = 0.15;
  EXPECT_DOUBLE_EQ(settled(sel, in, 10.0).speed, 0.15);
  in.speed_limit = 0.9;
  EXPECT_DOUBLE_EQ(settled(sel, in, 20.0).speed, 0.4);
}

TEST(CmdSelector, NegativeLimitIsZeroNanStops)
{
  auto sel = make();
  auto in = fresh(3, 10.0);
  in.speed_limit = -1.0;
  EXPECT_DOUBLE_EQ(settled(sel, in, 10.0).speed, 0.0);
  in.speed_limit = std::numeric_limits<double>::quiet_NaN();
  const Cmd c = settled(sel, in, 20.0);
  EXPECT_DOUBLE_EQ(c.speed, 0.0);
  EXPECT_DOUBLE_EQ(c.steer, 0.0);
}

TEST(CmdSelector, MissionModeAllowsReverse)
{
  auto sel = make();
  auto in = fresh(4, 10.0);
  in.mission = {-0.2, 0.3};
  const Cmd c = settled(sel, in, 10.0);
  EXPECT_DOUBLE_EQ(c.speed, -0.2);
  EXPECT_DOUBLE_EQ(c.steer, 0.3);
}

TEST(CmdSelector, LaneStaleStops)
{
  auto sel = make();
  settled(sel, fresh(0, 10.0), 10.0);
  auto in = fresh(0, 11.0);
  in.lane_stamp = 11.0 - 0.31;
  EXPECT_DOUBLE_EQ(sel.select(in, 11.0).speed, 0.0);
}

TEST(CmdSelector, MissionStaleStopsByDefault)
{
  auto sel = make();
  auto in = fresh(7, 10.0);
  in.mission = {0.3, 0.2};
  settled(sel, in, 10.0);
  in = at(in, 11.0);
  in.mission_stamp = 11.0 - 0.31;
  EXPECT_DOUBLE_EQ(sel.select(in, 11.0).speed, 0.0);
}

TEST(CmdSelector, MissionStaleFallsBackToLane)
{
  auto m = modes();
  m[8] = {Mode::kMission, 0.2, OnStale::kLane};
  CmdSelector sel(SelectorParams{}, m);
  auto in = fresh(8, 8.0);
  in.mission_stamp = -1e9;
  sel.select(in, 8.0);   // entry (grace)
  in.state_stamp = in.lane_stamp = 9.0;
  sel.select(in, 9.0);   // 유예 끝 → 대체 시작
  in.state_stamp = in.lane_stamp = 10.0;
  const Cmd c = sel.select(in, 10.0);
  EXPECT_DOUBLE_EQ(c.speed, 0.2);
  EXPECT_DOUBLE_EQ(c.steer, 0.1);
}

TEST(CmdSelector, HandoffBlendsSteer)
{
  auto sel = make();
  auto lane = fresh(0, -1.0);
  lane.lane = {0.4, 0.0};
  settled(sel, lane, -0.01);
  auto mis = fresh(7, 0.0);
  mis.lane = {0.4, 0.0};
  mis.mission = {0.4, 0.4};
  EXPECT_NEAR(sel.select(at(mis, 0.0), 0.0).steer, 0.0, 1e-6);
  EXPECT_NEAR(sel.select(at(mis, 0.15), 0.15).steer, 0.2, 1e-6);
  EXPECT_NEAR(sel.select(at(mis, 0.3), 0.3).steer, 0.4, 1e-6);
}

TEST(CmdSelector, HandoffNeverDelaysDecrease)
{
  auto sel = make();
  settled(sel, fresh(0, -0.01), -0.01);  // lane 0.4
  auto mis = fresh(7, 0.0);
  mis.mission = {0.1, 0.1};
  EXPECT_NEAR(sel.select(mis, 0.0).speed, 0.1, 1e-9);
}

TEST(CmdSelector, HandoffLimitsIncrease)
{
  auto sel = make();
  auto mis = fresh(7, -0.01);
  mis.mission = {0.1, 0.1};
  settled(sel, mis, -0.01);
  auto lane = fresh(0, 0.0);
  sel.select(at(lane, 0.0), 0.0);
  EXPECT_NEAR(sel.select(at(lane, 0.15), 0.15).speed, 0.25, 1e-6);
}

TEST(CmdSelector, HandoffLimitsReverseStart)
{
  auto sel = make();
  auto in = fresh(4, -0.01);
  in.run_state = 0;
  in.mission = {-0.2, 0.0};
  settled(sel, in, -0.01);
  in.run_state = 1;
  sel.select(at(in, 0.0), 0.0);
  EXPECT_NEAR(sel.select(at(in, 0.15), 0.15).speed, -0.1, 1e-6);
}

TEST(CmdSelector, ParseModeAndOnStale)
{
  EXPECT_EQ(parse_mode("LANE"), Mode::kLane);
  EXPECT_EQ(parse_mode("LANE_SPEED_CAP"), Mode::kLaneSpeedCap);
  EXPECT_EQ(parse_mode("LANE_MISSION_SPEED"), Mode::kLaneMissionSpeed);
  EXPECT_EQ(parse_mode("MISSION"), Mode::kMission);
  EXPECT_THROW(parse_mode("lane_x"), std::invalid_argument);
  EXPECT_EQ(parse_on_stale("stop"), OnStale::kStop);
  EXPECT_EQ(parse_on_stale("lane"), OnStale::kLane);
  EXPECT_THROW(parse_on_stale("x"), std::invalid_argument);
}

// handoff 중 전진 → 후진: 먼저 즉시 멈추고, 그다음 후진으로 가속
TEST(CmdSelector, HandoffForwardToReverseStopsFirst)
{
  auto sel = make();
  auto lane = fresh(0, -0.01);
  lane.lane = {0.3, 0.0};
  settled(sel, lane, -0.01);
  auto park = fresh(4, 0.0);
  park.lane = {0.3, 0.0};
  park.mission = {-0.2, 0.0};
  EXPECT_NEAR(sel.select(at(park, 0.0), 0.0).speed, 0.0, 1e-9);
  EXPECT_NEAR(sel.select(at(park, 0.27), 0.27).speed, -0.15, 1e-6);
}

// MISSION 모드는 차선 명령을 안 쓰므로 차선이 끊겨도 멈추면 안 된다 (미션 단독 시험, 3차선 구간 차선 인식 흔들림)
TEST(CmdSelector, MissionModeIgnoresStaleLane)
{
  auto sel = make();
  auto in = fresh(7, 10.0);
  in.mission = {0.3, -0.2};
  in.lane_stamp = -1e9;
  sel.select(in, 9.0);
  in.state_stamp = in.mission_stamp = 10.0;
  const Cmd c = sel.select(in, 10.0);
  EXPECT_NEAR(c.speed, 0.3, 1e-9);
  EXPECT_NEAR(c.steer, -0.2, 1e-9);
}

// 미션 입력이 끊겼을 때 차선도 끊겼으면 차선으로 대체할 수 없으니 정지
TEST(CmdSelector, FallbackToStaleLaneStops)
{
  auto m = modes();
  m[8] = {Mode::kMission, 0.2, OnStale::kLane};
  CmdSelector sel(SelectorParams{}, m);
  auto in = fresh(8, 10.0);
  in.mission_stamp = -1e9;
  in.lane_stamp = -1e9;
  EXPECT_DOUBLE_EQ(sel.select(in, 10.0).speed, 0.0);
}

// ---- 최종 리뷰 수정 ----

// NaN/inf 명령은 절대 모터로 가면 안 된다
TEST(CmdSelector, NonFiniteLaneStops)
{
  auto sel = make();
  auto in = fresh(0, 10.0);
  in.lane = {std::numeric_limits<double>::quiet_NaN(), 0.1};
  const Cmd c = settled(sel, in, 10.0);
  EXPECT_DOUBLE_EQ(c.speed, 0.0);
  EXPECT_DOUBLE_EQ(c.steer, 0.0);
}

TEST(CmdSelector, NonFiniteMissionStops)
{
  auto sel = make();
  auto in = fresh(7, 10.0);
  in.mission = {0.3, std::numeric_limits<double>::infinity()};
  const Cmd c = settled(sel, in, 10.0);
  EXPECT_DOUBLE_EQ(c.speed, 0.0);
  EXPECT_DOUBLE_EQ(c.steer, 0.0);
}

// handoff 중에 NaN이 와도 다음 정상 입력에서는 유한한 출력이 나와야 한다 (NaN이 남지 않게)
TEST(CmdSelector, NanAtHandoffDoesNotStick)
{
  auto sel = make();
  settled(sel, fresh(0, -0.01), -0.01);
  auto in = fresh(0, 0.0);
  in.lane = {std::numeric_limits<double>::quiet_NaN(), 0.1};  // 출처가 바뀌기 직전에 NaN 한 번
  sel.select(in, 0.0);
  in = fresh(5, 0.02);  // 다음 틱: 방지턱 진입
  const Cmd c = sel.select(in, 0.02);
  EXPECT_TRUE(std::isfinite(c.speed));
  EXPECT_TRUE(std::isfinite(c.steer));
  const Cmd later = sel.select(at(in, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(later.speed, 0.2);
  EXPECT_DOUBLE_EQ(later.steer, 0.1);
}

// 구간 진입 직후 미션 노드가 아직 안 보냄: stale_timeout 안에서는 멈추지 않고 차선 명령 유지
TEST(CmdSelector, MissionEntryGraceHoldsLane)
{
  auto sel = make();
  auto lane = fresh(0, -0.01);
  lane.lane = {0.4, 0.3};
  settled(sel, lane, -0.01);
  auto in = fresh(7, 0.0);
  in.lane = {0.4, 0.3};
  in.mission_stamp = -1e9;
  Cmd c = sel.select(in, 0.0);
  EXPECT_NEAR(c.speed, 0.4, 1e-9);
  EXPECT_NEAR(c.steer, 0.3, 1e-9);
  in.state_stamp = in.lane_stamp = 0.1;
  c = sel.select(in, 0.1);
  EXPECT_NEAR(c.steer, 0.3, 1e-9);
  in.state_stamp = in.lane_stamp = 0.31;
  EXPECT_DOUBLE_EQ(sel.select(in, 0.31).speed, 0.0);  // 유예 끝 → on_stale stop
}

// 유예 중 미션 입력이 오면 조향은 차선 값에서부터 섞인다
TEST(CmdSelector, MissionEntryGraceBlendsIntoMission)
{
  auto sel = make();
  auto lane = fresh(0, -0.01);
  lane.lane = {0.4, 0.3};
  settled(sel, lane, -0.01);
  auto in = fresh(7, 0.0);
  in.lane = {0.4, 0.3};
  in.mission_stamp = -1e9;
  sel.select(in, 0.0);
  in = fresh(7, 0.15);
  in.lane = {0.4, 0.3};
  in.mission = {0.4, -0.1};
  EXPECT_NEAR(sel.select(in, 0.15).steer, 0.1, 1e-6);  // 0.3과 -0.1의 중간
}

// LANE_MISSION_SPEED 진입: 제한이 올 때까지 차선 속도, 오면 즉시 적용 (0 = 정지)
TEST(CmdSelector, MissionSpeedEntryGrace)
{
  auto sel = make();
  settled(sel, fresh(0, -0.01), -0.01);
  auto in = fresh(3, 0.0);
  in.speed_limit_stamp = -1e9;
  EXPECT_NEAR(sel.select(in, 0.0).speed, 0.4, 1e-9);
  in = fresh(3, 0.05);
  in.speed_limit = 0.0;
  EXPECT_DOUBLE_EQ(sel.select(in, 0.05).speed, 0.0);
}
