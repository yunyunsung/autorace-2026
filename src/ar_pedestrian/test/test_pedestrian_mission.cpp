#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "ar_pedestrian/pedestrian_mission.hpp"

using ar_ground_vision::Band;
using ar_pedestrian::PedestrianMission;
using ar_pedestrian::PedestrianParams;
using ar_pedestrian::PedOutput;
using ar_pedestrian::PedPhase;

namespace
{
double sim_tau = 0.15;   // 차 속도 1차 지연 [s] (motion_calib 정지거리 0.0295 m @ 0.2 m/s)

struct Line
{
  double pos;            // odom 경로 길이 위 위치 (뒷축 기준 s 와 같은 축) [m]
  double detect_max_x;   // 이 거리 안에서만 잡힘 (bag: 맞은편 선은 정지선이 사라진 뒤 ~1.1 m 안에서야 잡힘)
};

struct SimResult
{
  bool held = false;
  double stop_err = 1e9;      // 앞바퀴 정지 위치 − 목표 (+ 넘어감) [m]
  double t_stop = -1.0;       // 완전정지 시각
  double t_done = -1.0;
  int done_count = 0;
  double min_limit_before_hold = 1e9;
  double s_final = 0.0;
};

// 직선 주행 시뮬. 차선 노드 속도 0.30, 스위치 = min(차선, 상한), 실제 속도는 1차 지연 sim_tau.
// odom 50 Hz, 영상 20 Hz (header 는 촬영 시각, 결과는 60 ms 뒤 도착), 보이는 바닥 0.60~1.60 m, 띠 위치 잡음 ±5 mm.
SimResult simulate(PedestrianMission & m, const std::vector<Line> & lines, double target_line,
  double course_offset = 0.0, double t_end = 20.0, uint8_t mission_id = 3)
{
  SimResult r;
  const double dt = 0.02, tau = sim_tau, front_x = 0.20, stop_offset = 0.02;
  double s = 0.0, v = 0.0, t = 0.0;
  struct Pending {double t_img, t_arrive; std::vector<Band> bands;};
  std::vector<Pending> pend;
  int k = 0;
  bool done_seen = false;
  for (; t < t_end; t += dt, ++k) {
    m.on_state(mission_id, 0, true, s + front_x + course_offset);
    m.on_odom(t, s, 0.0, v);
    if (k % 3 == 0) {   // ~17 Hz 촬영
      std::vector<Band> bs;
      for (size_t i = 0; i < lines.size(); ++i) {
        const double x = lines[i].pos - s;
        if (x >= 0.60 && x <= std::min(1.60, lines[i].detect_max_x)) {
          Band b;
          b.x_near = x + 0.005 * std::sin(17.0 * k + 3.0 * i);
          b.x_far = b.x_near + 0.04;
          b.fill = 0.9;
          bs.push_back(b);
        }
      }
      pend.push_back({t, t + 0.06, bs});
    }
    for (auto it = pend.begin(); it != pend.end(); ) {
      if (it->t_arrive <= t) {m.on_bands(it->t_img, it->bands); it = pend.erase(it);} else {++it;}
    }
    const PedOutput o = m.step();
    const double limit = o.active ? o.speed_limit : 1e9;
    if (o.phase == PedPhase::kApproach) {r.min_limit_before_hold = std::min(r.min_limit_before_hold, limit);}
    if (o.phase == PedPhase::kHold) {r.held = true;}
    if (o.phase == PedPhase::kWait && r.t_stop < 0.0) {
      r.t_stop = t;
      r.stop_err = s + front_x + stop_offset - target_line;
    }
    if (o.done && !done_seen) {done_seen = true; r.t_done = t; ++r.done_count;}
    const double v_cmd = std::min(0.30, limit);
    v += (v_cmd - v) * std::min(1.0, dt / tau);
    if (v_cmd == 0.0 && v < 0.005) {v = 0.0;}
    s += v * dt;
  }
  r.s_final = s;
  return r;
}

PedestrianParams params()
{
  return PedestrianParams{};
}
}  // namespace

// M3: 정지선 2.00, 맞은편 선 2.57 (1.15 m 안에서만 잡힘) → 앞바퀴 ±2 cm, 3.5 s 대기 뒤 done 한 번
TEST(PedestrianMission, StopsAtCrosswalkStopLine)
{
  PedestrianMission m(params());
  const auto r = simulate(m, {{2.00, 9.0}, {2.57, 1.15}}, 2.00);
  std::printf("[sim M3] stop_err=%+.4f m, t_stop=%.2f s, wait=%.2f s\n", r.stop_err, r.t_stop, r.t_done - r.t_stop);
  ASSERT_TRUE(r.held);
  ASSERT_GE(r.t_stop, 0.0);
  EXPECT_NEAR(r.stop_err, 0.0, 0.02);
  ASSERT_GE(r.t_done, 0.0);
  EXPECT_GE(r.t_done - r.t_stop, 3.5 - 1e-6);
  EXPECT_LT(r.t_done - r.t_stop, 5.0);
  EXPECT_EQ(r.done_count, 1);
  EXPECT_GE(r.min_limit_before_hold, 0.08 - 1e-9);   // 정지 명령 전에는 기어가는 속도 아래로 안 내림
  EXPECT_GT(r.s_final, 2.0);                          // 출발했다
}

// 실제 지연이 설정(tau_v 0.15)과 달라도(0.10~0.30 s) ±3 cm
TEST(PedestrianMission, StopsWithinToleranceForSpeedLagMismatch)
{
  for (double tau : {0.10, 0.15, 0.20, 0.30}) {
    sim_tau = tau;
    PedestrianMission m(params());
    const auto r = simulate(m, {{2.00, 9.0}, {2.57, 1.15}}, 2.00);
    std::printf("[sim tau=%.2f] stop_err=%+.4f m\n", tau, r.stop_err);
    EXPECT_TRUE(r.held);
    EXPECT_NEAR(r.stop_err, 0.0, 0.03) << tau;
  }
  sim_tau = 0.15;
}

// M1: 시작선(정지선 0.88 앞)에서는 서지 않고 정지선에서 선다
TEST(PedestrianMission, PassesStartLineAndStopsAtStopLine)
{
  PedestrianParams p = params();
  p.mission_id = 1;
  PedestrianMission m(p);
  const auto r = simulate(m, {{1.12, 9.0}, {2.00, 9.0}, {2.51, 1.15}}, 2.00, 0.0, 20.0, 1);
  std::printf("[sim M1] stop_err=%+.4f m\n", r.stop_err);
  ASSERT_TRUE(r.held);
  EXPECT_NEAR(r.stop_err, 0.0, 0.02);
}

// 맞은편 선을 못 봐도 순서표 사전값(오차 0.1 m)과 맞으면 선다
TEST(PedestrianMission, StopsByPriorWhenPartnerMissing)
{
  PedestrianParams p = params();
  p.stop_line_s = 2.00 + 0.10;   // 앞바퀴 기준 순서표 위치 (s 오차 0.1 m)
  PedestrianMission m(p);
  const auto r = simulate(m, {{2.00, 9.0}}, 2.00);
  ASSERT_TRUE(r.held);
  EXPECT_NEAR(r.stop_err, 0.0, 0.02);
}

// 짝도 사전값도 없으면 홑선에서는 서지 않고, give_up_dist 뒤 done (다음 미션을 살림)
TEST(PedestrianMission, GivesUpWithoutConfirmation)
{
  PedestrianMission m(params());
  const auto r = simulate(m, {{2.00, 9.0}}, 2.00);
  EXPECT_FALSE(r.held);
  ASSERT_GE(r.t_done, 0.0);
  EXPECT_EQ(r.done_count, 1);
  EXPECT_GE(r.s_final, 3.0);
}

// 사전값과 0.57 m 어긋난 홑선(맞은편 선만 보인 경우)은 정지선으로 인정하지 않는다
TEST(PedestrianMission, PriorRejectsFarLineAlone)
{
  PedestrianParams p = params();
  p.stop_line_s = 2.00;
  PedestrianMission m(p);
  const auto r = simulate(m, {{2.57, 9.0}}, 2.00);
  EXPECT_FALSE(r.held);
}

// 다음 미션일 때 미리 추적하지만 명령은 내지 않는다. 내 미션이 되면 바로 낸다
TEST(PedestrianMission, TracksAheadWhenNextButStaysInactive)
{
  PedestrianMission m(params());
  for (int i = 0; i < 50; ++i) {
    const double t = i * 0.02, s = i * 0.004;
    m.on_state(6, 3, true, s);
    m.on_odom(t, s, 0.0, 0.2);
    Band b;
    b.x_near = 1.00 - s;
    b.x_far = b.x_near + 0.04;
    m.on_bands(t, {b});
    EXPECT_FALSE(m.step().active);
  }
  EXPECT_EQ(m.tracker().clusters().size(), 1u);
  m.on_state(3, 7, true, 0.2);
  const PedOutput o = m.step();
  EXPECT_TRUE(o.active);
  EXPECT_TRUE(o.has_target);
}

// 주행 중이 아니면(재출발 대기 등) 쉬고 추적도 비운다
TEST(PedestrianMission, IdleWhenNotDriving)
{
  PedestrianMission m(params());
  m.on_odom(0.0, 0.0, 0.0, 0.0);
  m.on_state(3, 7, false, 0.0);
  EXPECT_FALSE(m.step().active);
  m.on_state(3, 7, true, 0.0);
  EXPECT_TRUE(m.step().active);
  m.on_state(3, 7, false, 0.0);
  EXPECT_FALSE(m.step().active);
  EXPECT_EQ(m.step().phase, PedPhase::kIdle);
}

// 출발 허가 대기 (M1 신호등): 허가가 없으면 정지선에 계속 서 있고 done 도 없다
TEST(PedestrianMission, WaitForGoHoldsWithoutPermission)
{
  PedestrianParams p = params();
  p.wait_for_go = true;
  p.wait_time = 0.0;
  PedestrianMission m(p);
  const auto r = simulate(m, {{2.00, 9.0}, {2.57, 1.15}}, 2.00);
  ASSERT_GE(r.t_stop, 0.0);
  EXPECT_NEAR(r.stop_err, 0.0, 0.02);
  EXPECT_EQ(r.done_count, 0);
  EXPECT_LT(r.s_final, 2.0);   // 출발 안 함
}

// 허가가 미리 와 있어도(다가가는 중 초록) 정지선에 완전히 선 뒤에 출발한다
TEST(PedestrianMission, WaitForGoStopsFirstThenGoes)
{
  PedestrianParams p = params();
  p.wait_for_go = true;
  p.wait_time = 0.0;
  PedestrianMission m(p);
  m.set_go(true);
  const auto r = simulate(m, {{2.00, 9.0}, {2.57, 1.15}}, 2.00);
  ASSERT_TRUE(r.held);
  ASSERT_GE(r.t_stop, 0.0);
  EXPECT_NEAR(r.stop_err, 0.0, 0.02);
  EXPECT_EQ(r.done_count, 1);
  EXPECT_GT(r.s_final, 2.0);
}

// 출발 허가 대기(M1)에서 정지선을 못 찾으면 지나가지 않고 give_up_dist 에서 서서 기다린다
TEST(PedestrianMission, WaitForGoStopsInPlaceWhenLineNotFound)
{
  PedestrianParams p = params();
  p.wait_for_go = true;
  PedestrianMission m(p);
  const auto r = simulate(m, {{2.00, 9.0}}, 2.00);   // 짝 없는 홑선만
  EXPECT_TRUE(r.held);
  EXPECT_EQ(r.done_count, 0);
  EXPECT_GT(r.s_final, 3.0);
  EXPECT_LT(r.s_final, 3.1);   // 3 m 지점에서 섬
}
