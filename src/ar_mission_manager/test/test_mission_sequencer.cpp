#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include "ar_mission_manager/mission_sequencer.hpp"

using namespace ar_mission_manager;  // NOLINT

namespace
{
// A~D: 거리 종료 / done 종료 / done + s_on_exit / 마지막(done)
std::vector<MissionSpec> table()
{
  return {
    {5, "bump", 1.0, 0.3, 0.3, 0.5, ExitType::kDistance, 1.0, 0.0, std::nullopt},
    {3, "pedestrian", 4.0, 0.3, 0.3, 0.5, ExitType::kDone, 0.0, 20.0, std::nullopt},
    {2, "fork", 6.0, 0.3, 0.3, 0.5, ExitType::kDone, 0.0, 30.0, 9.0},
    {4, "parking", 10.0, 0.3, 0.3, 0.5, ExitType::kDone, 0.0, 60.0, std::nullopt},
  };
}

// start, A 진입, A 종료, B 진입 (모두 manual)
void enter_b(MissionSequencer & s)
{
  s.start();
  s.on_manual_next();
  s.on_manual_next();
  s.on_manual_next();
}

// n번째 미션(0부터)까지 manual로 진입
void enter_nth(MissionSequencer & s, int n)
{
  s.start();
  s.on_manual_next();
  for (int i = 0; i < n; ++i) {
    s.on_manual_next();
    s.on_manual_next();
  }
}
}  // namespace

TEST(Sequencer, WaitsUntilStart)
{
  MissionSequencer s(table());
  EXPECT_FALSE(s.add_distance(5.0));
  EXPECT_EQ(s.state().run, RunState::kWaiting);
  EXPECT_DOUBLE_EQ(s.state().s, 0.0);
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().next_mission_id, 5);
}

TEST(Sequencer, StartBeginsDriving)
{
  MissionSequencer s(table());
  EXPECT_TRUE(s.start());
  EXPECT_EQ(s.state().run, RunState::kDriving);
  EXPECT_DOUBLE_EQ(s.state().s, 0.0);
  EXPECT_EQ(s.state().next_mission_id, 5);
  EXPECT_EQ(s.state().seq_index, 0);
  EXPECT_EQ(s.state().last_transition, "start");
  EXPECT_EQ(s.state().mission_name, "none");
  EXPECT_FALSE(s.start());
}

TEST(Sequencer, StartLineInWindowEntersAndResnaps)
{
  MissionSequencer s(table());
  s.start();
  s.add_distance(0.8);
  EXPECT_TRUE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 5);
  EXPECT_DOUBLE_EQ(s.state().s, 1.0);
  EXPECT_EQ(s.state().last_transition, "start_line");
  EXPECT_EQ(s.state().next_mission_id, 3);
  EXPECT_EQ(s.state().mission_name, "bump");
}

TEST(Sequencer, StartLineOutsideWindowIgnored)
{
  MissionSequencer s(table());
  s.start();
  s.add_distance(0.5);
  EXPECT_FALSE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 0);
}

TEST(Sequencer, ForceEntryByDistance)
{
  MissionSequencer s(table());
  s.start();
  EXPECT_TRUE(s.add_distance(1.6));
  EXPECT_EQ(s.state().mission_id, 5);
  EXPECT_EQ(s.state().last_transition, "distance");
  EXPECT_DOUBLE_EQ(s.state().s, 1.6);
  EXPECT_DOUBLE_EQ(s.state().s_in_mission, 0.0);
}

TEST(Sequencer, NegativeDistanceCountsAsAbsolute)
{
  MissionSequencer s(table());
  s.start();
  s.add_distance(-0.4);
  EXPECT_DOUBLE_EQ(s.state().s, 0.4);
}

TEST(Sequencer, DistanceExit)
{
  MissionSequencer s(table());
  s.start();
  s.add_distance(0.8);
  s.on_start_line();
  EXPECT_FALSE(s.add_distance(0.99));
  EXPECT_EQ(s.state().mission_id, 5);
  EXPECT_TRUE(s.add_distance(0.02));
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().last_transition, "distance");
  EXPECT_EQ(s.state().next_mission_id, 3);
  EXPECT_EQ(s.state().seq_index, 1);
}

TEST(Sequencer, InsideIgnoresStartLineAndForceEntry)
{
  MissionSequencer s(table());
  enter_b(s);
  ASSERT_EQ(s.state().mission_id, 3);
  EXPECT_FALSE(s.add_distance(100.0));
  EXPECT_EQ(s.state().mission_id, 3);
  EXPECT_FALSE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 3);
}

TEST(Sequencer, DoneOnlyForCurrentMission)
{
  MissionSequencer s(table());
  enter_b(s);
  EXPECT_FALSE(s.on_done(5));
  EXPECT_EQ(s.state().mission_id, 3);
  EXPECT_TRUE(s.on_done(3));
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().last_transition, "done");
}

TEST(Sequencer, DoneOutsideMissionIgnored)
{
  MissionSequencer s(table());
  s.start();
  EXPECT_FALSE(s.on_done(5));
  EXPECT_EQ(s.state().seq_index, 0);
}

TEST(Sequencer, TimeoutExit)
{
  MissionSequencer s(table());
  enter_b(s);
  EXPECT_FALSE(s.tick(19.9));
  EXPECT_EQ(s.state().mission_id, 3);
  EXPECT_TRUE(s.tick(0.2));
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().last_transition, "timeout");
}

TEST(Sequencer, SOnExitResnaps)
{
  MissionSequencer s(table());
  enter_nth(s, 2);
  ASSERT_EQ(s.state().mission_id, 2);
  EXPECT_TRUE(s.on_done(2));
  EXPECT_DOUBLE_EQ(s.state().s, 9.0);
}

TEST(Sequencer, LastMissionFinishes)
{
  MissionSequencer s(table());
  enter_nth(s, 3);
  ASSERT_EQ(s.state().mission_id, 4);
  EXPECT_TRUE(s.on_done(4));
  EXPECT_EQ(s.state().run, RunState::kFinished);
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().next_mission_id, 0);
  EXPECT_EQ(s.state().seq_index, 4);
  EXPECT_FALSE(s.start());
  EXPECT_FALSE(s.add_distance(1.0));
}

TEST(Sequencer, ManualInsideExits)
{
  MissionSequencer s(table());
  s.start();
  s.on_manual_next();
  ASSERT_EQ(s.state().mission_id, 5);
  EXPECT_TRUE(s.on_manual_next());
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().last_transition, "manual");
  EXPECT_EQ(s.state().next_mission_id, 3);
}

TEST(Sequencer, TickBeforeStartIgnored)
{
  MissionSequencer s(table());
  EXPECT_FALSE(s.tick(100.0));
  EXPECT_DOUBLE_EQ(s.state().t_in_mission, 0.0);
}

TEST(Sequencer, RejectsBadTables)
{
  auto with = [](auto mutate) {
      auto t = table();
      mutate(t);
      return t;
    };
  EXPECT_THROW(MissionSequencer(std::vector<MissionSpec>{}), std::invalid_argument);
  EXPECT_THROW(MissionSequencer(with([](auto & t) {t[0].id = 0;})), std::invalid_argument);
  EXPECT_THROW(MissionSequencer(with([](auto & t) {t[0].id = 9;})), std::invalid_argument);
  EXPECT_THROW(MissionSequencer(with([](auto & t) {t[1].id = 5;})), std::invalid_argument);
  EXPECT_THROW(MissionSequencer(with([](auto & t) {t[1].max_duration = 0.0;})), std::invalid_argument);
  EXPECT_THROW(MissionSequencer(with([](auto & t) {t[0].length = 0.0;})), std::invalid_argument);
  EXPECT_THROW(MissionSequencer(with([](auto & t) {t[0].window_before = -0.1;})), std::invalid_argument);
}

TEST(SequencerSet, ArmsAndWaitsWhileDriving)
{
  MissionSequencer s(table());
  s.start();
  s.on_manual_next();
  ASSERT_EQ(s.state().mission_id, 5);
  EXPECT_TRUE(s.set_mission(3));
  EXPECT_EQ(s.state().run, RunState::kWaiting);
  EXPECT_EQ(s.state().mission_id, 3);
  EXPECT_EQ(s.state().seq_index, 1);
  EXPECT_DOUBLE_EQ(s.state().s, 4.0);
  EXPECT_EQ(s.state().last_transition, "set");
  EXPECT_FALSE(s.add_distance(1.0));
  EXPECT_DOUBLE_EQ(s.state().s, 4.0);
}

TEST(SequencerSet, StartResumesInsideArmedMission)
{
  MissionSequencer s(table());
  s.start();
  s.add_distance(2.0);
  s.set_mission(3);
  EXPECT_TRUE(s.start());
  EXPECT_EQ(s.state().run, RunState::kDriving);
  EXPECT_EQ(s.state().mission_id, 3);
  EXPECT_DOUBLE_EQ(s.state().s, 4.0);
  EXPECT_DOUBLE_EQ(s.state().s_in_mission, 0.0);
  EXPECT_EQ(s.state().last_transition, "start");
}

TEST(SequencerSet, WorksAfterFinished)
{
  MissionSequencer s(table());
  enter_nth(s, 3);
  s.on_done(4);
  ASSERT_EQ(s.state().run, RunState::kFinished);
  EXPECT_TRUE(s.set_mission(4));
  EXPECT_EQ(s.state().run, RunState::kWaiting);
  EXPECT_EQ(s.state().mission_id, 4);
}

TEST(SequencerSet, UnknownIdIgnored)
{
  MissionSequencer s(table());
  s.start();
  s.add_distance(0.2);
  const SequencerState before = s.state();
  EXPECT_FALSE(s.set_mission(7));
  EXPECT_EQ(s.state().run, before.run);
  EXPECT_EQ(s.state().mission_id, before.mission_id);
  EXPECT_DOUBLE_EQ(s.state().s, before.s);
}

TEST(SequencerSet, WorksBeforeFirstStart)
{
  MissionSequencer s(table());
  EXPECT_TRUE(s.set_mission(2));
  EXPECT_EQ(s.state().mission_id, 2);
  EXPECT_DOUBLE_EQ(s.state().s, 6.0);
  s.start();
  EXPECT_TRUE(s.on_done(2));
  EXPECT_DOUBLE_EQ(s.state().s, 9.0);
}

TEST(SequencerSet, WaitsLineWhenFlagged)
{
  auto t = table();
  t[0].set_waits_line = true;   // id 5, s_start 1.0, window [0.3, 0.3], force 0.5
  MissionSequencer s(t);
  EXPECT_TRUE(s.set_mission(5));
  EXPECT_EQ(s.state().run, RunState::kWaiting);
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().next_mission_id, 5);
  EXPECT_DOUBLE_EQ(s.state().s, 0.7);
  s.start();
  EXPECT_FALSE(s.add_distance(0.2));
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_TRUE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 5);
  EXPECT_EQ(s.state().last_transition, "start_line");
  EXPECT_DOUBLE_EQ(s.state().s, 1.0);
}

TEST(SequencerSet, WaitsLineForcedWithoutLine)
{
  auto t = table();
  t[0].set_waits_line = true;
  MissionSequencer s(t);
  s.set_mission(5);
  s.start();
  EXPECT_FALSE(s.add_distance(0.7));
  EXPECT_TRUE(s.add_distance(0.2));   // 0.7 + 0.9 > 1.0 + 0.5
  EXPECT_EQ(s.state().mission_id, 5);
  EXPECT_EQ(s.state().last_transition, "distance");
}

TEST(SequencerChain, EntersRightAfterPrevDone)
{
  auto t = table();             // 5 → 3 → 2 → 4
  t[2].enter_on_prev_exit = true;   // id 2, s_start 6.0
  MissionSequencer s(t);
  s.start();
  s.on_manual_next();           // M5 진입
  s.on_manual_next();           // M5 끝
  s.on_manual_next();           // M3 진입 (s 는 0)
  ASSERT_EQ(s.state().mission_id, 3);
  EXPECT_TRUE(s.on_done(3));    // s 가 M2 s_start 6.0 한참 전이어도
  EXPECT_EQ(s.state().mission_id, 2);
  EXPECT_EQ(s.state().last_transition, "prev_exit");
}

// ── 라바콘 끝 선 → 신호등 시작선 (11-15: odom 거리 대신 흰 선으로) ──
namespace
{
// M8 라바콘(끝 선에서 종료, s → 23.03) → M1 신호등(라바콘 뒤 첫 선으로 진입)
std::vector<MissionSpec> cones_light()
{
  MissionSpec m8{8, "cones", 20.86, 0.5, 1.2, 1.2, ExitType::kDistance, 2.5, 0.0, 23.03};
  m8.exit_on_line = true;
  m8.exit_line_min = 1.0;
  MissionSpec m1{1, "traffic_light", 24.84, 0.6, 0.2, 0.2, ExitType::kDone, 0.0, 60.0, std::nullopt};
  m1.enter_on_first_line = true;
  m1.approach_speed = 0.2;
  return {m8, m1};
}
}  // namespace

TEST(SequencerLines, ExitOnLineIgnoresLineRightAfterEntry)
{
  MissionSequencer s(cones_light());
  s.start();
  s.on_manual_next();             // M8 진입
  s.add_distance(0.3);
  EXPECT_FALSE(s.on_start_line());   // 라바콘 시작선 (진입 직후): 끝 선이 아니다
  EXPECT_EQ(s.state().mission_id, 8);
}

TEST(SequencerLines, ExitOnLineEndsAtLineAndResnaps)
{
  MissionSequencer s(cones_light());
  s.start();
  s.on_manual_next();
  s.add_distance(2.0);            // 끝 선은 거리 종료(2.5) 전에 온다
  EXPECT_TRUE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 0);
  EXPECT_EQ(s.state().next_mission_id, 1);
  EXPECT_DOUBLE_EQ(s.state().s, 23.03);
}

// 갈림길 뒤 거리가 어긋나 선이 창 밖이어도, 라바콘 뒤 첫 선이면 신호등 시작선으로 들어간다
TEST(SequencerLines, EnterOnFirstLineIgnoresWindowAhead)
{
  MissionSequencer s(cones_light());
  s.start();
  s.on_manual_next();
  s.add_distance(2.0);
  ASSERT_TRUE(s.on_start_line());   // 라바콘 끝 선, s = 23.03
  s.add_distance(0.3);              // s = 23.33: 선 위치 23.53 은 창 [24.24, 25.04] 밖
  s.set_speed(0.81);                // 계산 거리 = 0.08 + 0.81·0.1 + (0.81² − 0.2²)/(2·2.4) ≈ 0.29
  EXPECT_TRUE(s.on_line_ahead(0.2));
  EXPECT_EQ(s.state().mission_id, 1);
  EXPECT_DOUBLE_EQ(s.state().s, 24.84 - 0.2);
  EXPECT_DOUBLE_EQ(s.state().s_in_mission, -0.2);
}

TEST(SequencerLines, EnterOnFirstLineIgnoresWindowAtLine)
{
  MissionSequencer s(cones_light());
  s.start();
  s.on_manual_next();
  s.add_distance(2.0);
  ASSERT_TRUE(s.on_start_line());
  s.add_distance(0.5);              // s = 23.53, 창 밖
  EXPECT_TRUE(s.on_start_line());   // 앞바퀴가 선에 닿음
  EXPECT_EQ(s.state().mission_id, 1);
  EXPECT_DOUBLE_EQ(s.state().s, 24.84);
}

// 첫 선 규칙이 없는 미션은 예전처럼 창 밖 선을 버린다
TEST(SequencerLines, WithoutFlagWindowStillApplies)
{
  auto t = cones_light();
  t[1].enter_on_first_line = false;
  MissionSequencer s(t);
  s.start();
  s.on_manual_next();
  s.add_distance(2.0);
  ASSERT_TRUE(s.on_start_line());
  s.add_distance(0.5);
  EXPECT_FALSE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 0);
}

// 라바콘이 끝 선을 못 보고 거리(대비)로 끝났으면, 다음 선이 라바콘 끝 선일 수 있다: 이때는 창을 지킨다
TEST(SequencerLines, FirstLineRuleOnlyAfterLineExit)
{
  MissionSequencer s(cones_light());
  s.start();
  s.on_manual_next();
  s.add_distance(2.6);              // 거리 종료 (끝 선 못 봄) → s = 23.03 (s_on_exit)
  ASSERT_EQ(s.state().mission_id, 0);
  s.add_distance(0.1);              // 지나치는 라바콘 끝 선 (창 밖)
  EXPECT_FALSE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 0);
}

// ── 신호등 → 주차 구간선 (11-15: odom 대신 흰 선) ──
namespace
{
// M1 신호등(정지선에서 done) → M4 주차 (신호등 끝난 곳에서 1.2 m 지난 뒤 첫 선 = 주차 구간선)
std::vector<MissionSpec> light_parking()
{
  MissionSpec m1{1, "traffic_light", 24.84, 0.6, 0.2, 0.2, ExitType::kDone, 0.0, 60.0, std::nullopt};
  MissionSpec m4{4, "parking", 28.05, 0.5, 1.0, 1.0, ExitType::kDone, 0.0, 90.0, std::nullopt};
  m4.enter_on_first_line = true;
  m4.first_line_gap = 1.2;
  return {m1, m4};
}
// M1 진입 → 정지선(25.74) 까지 가서 done
MissionSequencer done_at_stop_line()
{
  MissionSequencer s(light_parking());
  s.start();
  s.on_manual_next();          // M1 진입 (s = 0)
  s.add_distance(25.74);
  s.on_done(1);
  return s;
}
}  // namespace

// odom 이 1.36 m 더 세어 맞은편 선(정지선 + 0.51)이 주차 창 [27.55, 29.05] 안에 걸려도 건너뛴다
TEST(SequencerLines, FirstLineGapSkipsNearLineEvenInWindow)
{
  MissionSequencer s(light_parking());
  s.start();
  s.on_manual_next();
  s.add_distance(27.10);             // 실제 정지선(25.74)인데 s 는 27.10
  s.on_done(1);
  s.add_distance(0.51);              // 맞은편 선: s = 27.61 (창 안)
  EXPECT_FALSE(s.on_start_line());
  EXPECT_EQ(s.state().mission_id, 0);
}

// odom 이 덜 세어 주차 구간선이 창 밖(s 27.25 < 27.55)이어도 신호등 뒤 1.2 m 지난 첫 선이면 들어간다
TEST(SequencerLines, FirstLineAfterDoneEntersOutsideWindow)
{
  MissionSequencer s(light_parking());
  s.start();
  s.on_manual_next();
  s.add_distance(25.74);
  s.on_done(1);
  s.add_distance(0.51);
  s.on_start_line();                 // 맞은편 선 (건너뜀)
  s.add_distance(1.0);               // s = 27.25
  EXPECT_TRUE(s.on_start_line());    // 주차 구간선
  EXPECT_EQ(s.state().mission_id, 4);
  EXPECT_DOUBLE_EQ(s.state().s, 28.05);
}
