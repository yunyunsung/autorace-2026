#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

#include "misdetect_frame_00140.hpp"
#include "sim_world.hpp"

using namespace ar_parking_test;   // NOLINT
using ar_parking::cell_fit;

namespace
{
SimCar car_at(double x, double y, double yaw, double wheelbase = 0.206)
{
  SimCar c;
  c.pose = Pose2D{x, y, yaw};
  c.wheelbase = wheelbase;
  return c;
}

// 비교용: 사용자가 말한 "최대 조향으로 그냥 넣기" (시작선에서 초기화한 odom 만으로 시점 결정, 칸은 안 봄)
ar_parking::CellFit full_lock_open_loop(
  const ParkingConfig & cfg, SimCar car, double odom_scale, double gyro_err, double r_assumed)
{
  const ParkingMap map(cfg.map);
  const double x_turn = map.cell_center().x - r_assumed;           // 계획 반경으로 계산한 시작점
  const double y_goal = map.cell_center().y + 0.5 * (cfg.front - cfg.rear);
  double est_x = car.pose.x, est_y = car.pose.y, est_yaw = car.pose.yaw;   // 시작선에서 완벽히 초기화했다고 봄
  int phase = 0;
  const double dt = 0.01;
  for (double t = 0.0; t < 30.0; t += dt) {
    double sp = 0.2, st = 0.0;
    if (phase == 0 && est_x >= x_turn) {phase = 1;}
    if (phase == 1) {
      st = -cfg.steer_max;
      if (est_yaw <= -M_PI / 2) {phase = 2;}
    }
    if (phase == 2 && est_y <= y_goal) {phase = 3;}
    if (phase == 3) {sp = 0.0;}
    car.step(t, sp, st, dt);
    const double v = car.v * odom_scale, w = car.w + gyro_err;
    est_x += v * std::cos(est_yaw) * dt;
    est_y += v * std::sin(est_yaw) * dt;
    est_yaw += w * dt;
    if (phase == 3 && car.v < 1e-3) {break;}
  }
  return cell_fit(map, car.pose, cfg.front, cfg.rear, cfg.half_width);
}

void print(const char * name, const RunResult & r)
{
  std::printf("[%s] phase=%s true=(%.3f, %.3f, %.1fdeg) min_margin=%.3f out=%d\n", name,
    ar_parking::to_string(r.phase).c_str(), r.true_pose.x, r.true_pose.y,
    r.true_pose.yaw * 180 / M_PI, r.fit.min_margin, r.fit.corners_out);
}
}  // namespace

// yaml 없이 띄워도 실측 유효 축거로 달린다 (#28: 기본값이 옛 0.206 이었다)
TEST(ParkingMission, DefaultEffectiveWheelbaseIsMeasured)
{
  EXPECT_DOUBLE_EQ(ar_parking::ParkingConfig{}.l_eff, 0.247);
}

TEST(ParkingMission, IdleUntilMissionActive)
{
  ParkingMission m{ParkingConfig{}};
  m.on_motion(0.0, 0.2, 0.0);
  m.on_state(1, 4, true);
  EXPECT_EQ(m.phase(), ParkPhase::kWatch);
  EXPECT_FALSE(m.step(0.02).active);
  m.on_state(3, 7, true);
  EXPECT_EQ(m.phase(), ParkPhase::kIdle);
  m.on_state(4, 0, true);
  EXPECT_EQ(m.phase(), ParkPhase::kApproach);
  EXPECT_TRUE(m.step(0.04).active);
}

// 실제 노드: odom 이 오기 전에 미션 상태가 먼저 오고, step 시각은 시스템 시각(큰 값). 바로 시간 초과되면 안 됨
TEST(ParkingMission, ActivationBeforeOdomDoesNotTimeOut)
{
  ParkingMission m{ParkingConfig{}};
  m.on_state(4, 0, true);
  const double t0 = 1.7e9;
  for (int i = 0; i < 50; ++i) {
    const auto out = m.step(t0 + 0.02 * i);
    EXPECT_TRUE(out.active);
  }
  EXPECT_EQ(m.phase(), ParkPhase::kApproach);
}

// 계획과 같은 차, 정확한 odom: 칸 중앙
TEST(ParkingMission, NominalParksCentered)
{
  const ParkingConfig cfg;
  const RunResult r = run_parking(cfg, car_at(-1.0, 0.0, 0.0), SynthVision{});
  print("nominal", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.done_count, 1);
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.11);
  EXPECT_NEAR(r.true_pose.yaw, -M_PI / 2, 0.05);
}

// 실제 차가 계획보다 크게 돌고(축거 0.23), odom 3% 짧고, 자이로가 틀리고, 시작 자세도 어긋남
TEST(ParkingMission, ClosedLoopHandlesModelMismatch)
{
  const ParkingConfig cfg;
  const RunResult r = run_parking(cfg, car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.97, 0.004);
  print("mismatch closed", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.08);
}

// 칸을 안 보고(odom 만) 경로를 따라가면 같은 조건에서 더 나쁨
TEST(ParkingMission, VisionCorrectionBeatsOdomOnly)
{
  ParkingConfig cfg;
  const RunResult with = run_parking(cfg, car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.95, 0.006);
  cfg.use_map_match = false;
  const RunResult without = run_parking(cfg, car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.95, 0.006);
  print("vision", with);
  print("odom only", without);
  ASSERT_EQ(with.phase, ParkPhase::kDone);
  EXPECT_GT(with.fit.min_margin, without.fit.min_margin + 0.01);
}

// "최대 조향으로 그냥 넣기"(칸 안 봄)보다 칸을 보며 조향을 고치는 쪽이 여유가 큼
TEST(ParkingMission, ClosedLoopBeatsFullLockOpenLoop)
{
  const ParkingConfig cfg;
  const double r_min_assumed = cfg.l_eff / std::tan(cfg.steer_max);   // 0.377 로 계산했는데
  const auto open = full_lock_open_loop(cfg, car_at(-0.6, 0.0, 0.0, 0.23), 0.97, 0.004, r_min_assumed);
  const RunResult closed = run_parking(cfg, car_at(-1.0, 0.0, 0.0, 0.23), SynthVision{}, 0.97, 0.004);
  std::printf("[full lock open loop] min_margin=%.3f out=%d | [closed] min_margin=%.3f\n",
    open.min_margin, open.corners_out, closed.fit.min_margin);
  EXPECT_GT(closed.fit.min_margin, open.min_margin + 0.02);
}

// 2행 칸에 정차 LIMO Pro (주최 측): 2행 바닥이 가려지고, LIMO 아랫부분이 흰 점으로 잘못 잡혀도 칸 안
TEST(ParkingMission, RowTwoLimosHideFloorStillParks)
{
  SynthVision vis;
  vis.row2_hidden = true;
  vis.limo_clutter = 40;
  const RunResult r = run_parking(ParkingConfig{}, car_at(-1.0, 0.03, 0.04, 0.23), vis, 0.97, 0.004);
  print("row2 limos", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.08);
}

// 라이다: 2행 2열 LIMO 가 칸 쪽으로 붙어 있어(뒷면 y −0.78) 목표 근처에서 앞이 막힘 → 그 자리에 정지, done, 안 부딪힘
TEST(ParkingMission, LidarStopsNearGoalWhenRowTwoLimoTooClose)
{
  SimLidar lidar;
  lidar.obstacles.push_back({{1.14, -0.78}, {1.36, -0.78}});   // LIMO 뒷면 (폭 0.22)
  const RunResult r = run_parking(ParkingConfig{}, car_at(-1.0, 0.0, 0.0), SynthVision{}, 1.0, 0.0, 45.0, lidar);
  print("lidar near goal", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_NE(r.events.find("lidar"), std::string::npos) << r.events;
  const double bumper_y = r.true_pose.y + 0.26 * std::sin(r.true_pose.yaw);
  EXPECT_GT(bumper_y, -0.78);   // LIMO 에 안 닿음
  EXPECT_EQ(r.fit.corners_out, 0);
}

// 라이다: 회랑에 예상 밖 물체 → 목표에서 멀리서 막힘 → 정지, 실패 (부딪히지 않음)
TEST(ParkingMission, LidarStopsAndFailsOnUnexpectedObstacle)
{
  SimLidar lidar;
  lidar.obstacles.push_back({{0.30, -0.12}, {0.30, 0.20}});   // 회랑 안 상자 앞면
  const RunResult r = run_parking(ParkingConfig{}, car_at(-1.0, 0.0, 0.0), SynthVision{}, 1.0, 0.0, 45.0, lidar);
  print("lidar obstacle", r);
  EXPECT_EQ(r.phase, ParkPhase::kFail);
  EXPECT_NE(r.events.find("lidar"), std::string::npos) << r.events;
  EXPECT_LT(r.true_pose.x + 0.26 * std::cos(r.true_pose.yaw), 0.30);   // 앞범퍼가 상자 앞
  EXPECT_EQ(r.done_count, 0);
}

// 라이다 정보가 오래되면(끊김) 무시하고 계속 주차
TEST(ParkingMission, StaleLidarIgnored)
{
  ParkingMission m{ParkingConfig{}};
  m.on_motion(0.0, 0.2, 0.0);
  m.on_front(0.0, true, 0.02);   // 아주 오래된 막힘
  m.on_state(4, 0, true);
  VisionObs o;
  o.stamp = 0.0;
  o.has_line = true;
  o.line_clear_before = true;
  o.line_x_near = 0.8;
  m.on_vision(o);
  for (int i = 1; i <= 10; ++i) {m.on_motion(0.1 * i, 0.2, 0.0);}
  const auto out = m.step(1.0);
  EXPECT_EQ(m.phase(), ParkPhase::kTrack);
  EXPECT_GT(out.speed, 0.0);
}

// 시작선을 못 봐도 칸 선(세로선)으로 위치를 잡는다 (진입 위치 가정 ±0.25 m 안)
TEST(ParkingMission, AnchorsOnCellLinesWithoutStartLine)
{
  SynthVision vis;
  vis.start_line = false;
  const RunResult r = run_parking(ParkingConfig{}, car_at(-0.45, 0.0, 0.0), vis);
  print("cell-line anchor", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.08);
}

// 기준을 하나도 못 찾으면 search_dist 뒤 정지 (실패)
TEST(ParkingMission, FailsSafelyWithoutReference)
{
  SynthVision vis;
  vis.start_line = false;
  vis.points = false;
  const RunResult r = run_parking(ParkingConfig{}, car_at(-1.0, 0.0, 0.0), vis);
  EXPECT_EQ(r.phase, ParkPhase::kFail);
  EXPECT_FALSE(r.anchored);
  EXPECT_LT(r.true_pose.x, 0.6);   // 칸까지 가지 않음
}

// 재출발 대기(미션 4, 주차 아님 → 주행 아님)면 위치를 버리고 기다림
TEST(ParkingMission, RestartResetsAnchor)
{
  ParkingMission m{ParkingConfig{}};
  m.on_motion(0.0, 0.2, 0.0);
  m.on_state(4, 0, true);
  VisionObs o;
  o.stamp = 0.0;
  o.has_line = true;
  o.line_clear_before = true;
  o.line_x_near = 0.8;
  m.on_vision(o);
  EXPECT_TRUE(m.anchored());
  m.on_state(4, 0, false);
  EXPECT_EQ(m.phase(), ParkPhase::kWatch);
  EXPECT_FALSE(m.anchored());
  EXPECT_FALSE(m.step(0.1).active);
}

// 너무 일찍 활성화돼 안쪽 횡단보도 뒷선(시작선 1.87 m 앞)이 먼저 보여도 시작선으로 잡지 않음
// (그 선 바로 앞에는 횡단보도 줄무늬가 있고, 주차 구역 시작선 앞은 빈 회랑)
TEST(ParkingMission, IgnoresCrosswalkLineBeforeStartLine)
{
  SynthVision vis;
  vis.extra_lines = {-1.887};   // DXF 안쪽 횡단보도 뒷선 X 3.743 − 5.630
  ParkingConfig cfg;
  cfg.search_dist = 3.0;        // 시작선 2.2 m 앞에서 진입해도 찾도록
  const RunResult r = run_parking(cfg, car_at(-3.1, 0.0, 0.0), vis);
  print("crosswalk first", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  // 시작선(x≈−0.9)에서 잡았어야 함: 횡단보도 뒷선(1.87 m 앞)에서 잡았으면 x≈−2.8
  const auto at = r.events.find("anchor start line x=");
  ASSERT_NE(at, std::string::npos) << r.events;
  EXPECT_NEAR(std::stod(r.events.substr(at + 20, 6)), -0.9, 0.15) << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.08);
}

// 대회 배치: 1행 1·3열, 2행 1·2·3열에 정차 LIMO Pro (0.22×0.32, 칸 중앙). 카메라 시선이 차체를 지나면 그 뒤 바닥은 안 보임.
// LIMO 차체의 밝은 부분은 바닥보다 높아 BEV 에서 앞면 너머로 찍힘. + 실제 회전이 계획과 다르고 odom·자이로 오차
namespace
{
SynthVision competition_limos(bool clutter_far)
{
  SynthVision vis;
  for (double cx : {0.73, 1.77}) {vis.limos.push_back({cx, -0.575, 0.22, 0.32});}
  for (double cx : {0.73, 1.25, 1.77}) {vis.limos.push_back({cx, -1.185, 0.22, 0.32});}
  vis.limo_clutter = 40;
  vis.clutter_far = clutter_far;
  return vis;
}
}  // namespace

TEST(ParkingMission, NeighborLimosOccludeLinesStillParks)
{
  const RunResult r = run_parking(ParkingConfig{}, car_at(-1.0, 0.03, 0.04, 0.23), competition_limos(true), 0.97, 0.004);
  print("neighbor limos", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.09);
}

// 나쁜 경우: 가짜 흰 점이 1·2행 사이 선 바로 근처에 찍힘 → 영상이 깊이를 잘못 고침.
// 보정 총량 상한(vision_budget_xy 0.10)으로 피해를 막음: 상한 없으면 24 cm 더 들어가 모서리 2곳 밖(0점)
TEST(ParkingMission, FakeWhiteNearLineDamageBounded)
{
  const RunResult r = run_parking(ParkingConfig{}, car_at(-1.0, 0.03, 0.04, 0.23), competition_limos(false), 0.97, 0.004);
  print("fake white near line", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_LE(r.fit.corners_out, 1);
  EXPECT_GT(r.fit.min_margin, -0.02);
}

// ── 작업 4: 구간별 속도 (v_corridor 0.35, 회전 전 감속) ──
namespace
{
// 오늘 올린 설정 (parking.yaml): 회랑 0.35 만 올림. v_approach 는 0.20 그대로 (작업 5 뒤 재평가),
// turn_slow_margin 0.12 (기본값). tau_v 0.3 s 지연에도 회전 시작 전 v_track 까지 감속.
ParkingConfig fast_cfg()
{
  ParkingConfig c;
  c.v_corridor = 0.35;
  // v_approach, a_dec, turn_slow_margin 은 기본값 (0.20, 0.4, 0.12)
  return c;
}
}  // namespace

// 회전 시작 때 차 속도 ≤ v_track + 0.02 (tau_v 0.3 s 로 늦게 반응해도 미리 감속됨).
// tau_v 0.3 s 는 보수적 값. 실측(11/9 분석)은 0→1.1 m/s 90% 도달 0.92 s, 1.1 m/s 정지 0.37 s 로
// 0.2 m/s 부근 등가 시간상수는 더 작다(≈0.15 s). 0.3 s 로 더 느리게 반응해도 기준을 지키는지 본다.
TEST(ParkingMission, SpeedAtTurnStartUnderVTrack)
{
  const ParkingConfig cfg = fast_cfg();
  SimCar car = car_at(-1.0, 0.0, 0.0);
  car.tau_v = 0.3;   // 명령에 느리게 반응 (보수적)
  const RunResult r = run_parking(cfg, car, SynthVision{});
  print("fast tau_v=0.3", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  ASSERT_GE(r.v_at_turn, 0.0) << "회전 시작을 못 지남";
  std::printf("[fast] v_at_turn=%.3f (v_track+0.02=%.3f)\n", r.v_at_turn, cfg.v_track + 0.02);
  EXPECT_LE(r.v_at_turn, cfg.v_track + 0.02);
}

// v_corridor = v_track 이면 기존과 똑같이 주차한다 (기본 설정)
TEST(ParkingMission, FastDisabledMatchesNominal)
{
  const ParkingConfig base;   // v_corridor = v_track = 0.2 (기본)
  const RunResult r = run_parking(base, car_at(-1.0, 0.0, 0.0), SynthVision{});
  print("v_corridor=v_track", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.11);   // NominalParksCentered 와 같은 기준
}

// 회귀 (대표 위상 1개, gtest 상시): v_corridor 0.35 로도 corners_out 이 늘지 않고 여유가 크게 안 준다.
// 위상 5개 평균·최소 비교는 아래 FastPhaseSweepRegression (무거워서 분리, --gtest_filter 로 따로 돌림).
TEST(ParkingMission, FastKeepsMarginRepresentativePhase)
{
  struct Case {const char * name; SimCar car; SynthVision vis; double odom_scale, gyro_err;};
  SynthVision row2;
  row2.row2_hidden = true;
  row2.limo_clutter = 40;
  SynthVision cell_only;
  cell_only.start_line = false;
  std::vector<Case> cases = {
    {"nominal", car_at(-1.0, 0.0, 0.0), SynthVision{}, 1.0, 0.0},
    {"mismatch", car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.97, 0.004},
    {"vision_mm5", car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.95, 0.006},
    {"row2_limos", car_at(-1.0, 0.03, 0.04, 0.23), row2, 0.97, 0.004},
    {"cell_anchor", car_at(-0.45, 0.0, 0.0), cell_only, 1.0, 0.0},
    {"neighbor_limos", car_at(-1.0, 0.03, 0.04, 0.23), competition_limos(true), 0.97, 0.004},
    {"fake_white", car_at(-1.0, 0.03, 0.04, 0.23), competition_limos(false), 0.97, 0.004},
  };
  const ParkingConfig base;
  const ParkingConfig fast = fast_cfg();
  for (auto & cs : cases) {
    const RunResult b = run_parking(base, cs.car, cs.vis, cs.odom_scale, cs.gyro_err);
    const RunResult f = run_parking(fast, cs.car, cs.vis, cs.odom_scale, cs.gyro_err);
    ASSERT_EQ(f.phase, ParkPhase::kDone) << cs.name << "\n" << f.events;
    EXPECT_LE(f.fit.corners_out, b.fit.corners_out) << cs.name;   // 모서리 밖 수가 새로 안 생김
    if (f.v_at_turn >= 0.0) {EXPECT_LE(f.v_at_turn, fast.v_track + 0.02) << cs.name;}
  }
}

// 프레임 위상 스윕 회귀: 각 케이스를 위상 5개(0, 13, 27, 40, 53 ms)로 base·new 모두 돌려
// 평균/최소 여유를 비교한다. 단일 실행의 ±2 cm 위상 잡음을 평균으로 걷어낸다 (코디네이터 결정).
//   통과: 평균 여유 감소 ≤ 1.0 cm, 최소 여유 감소 ≤ 1.5 cm, new 에서 corners_out>0 이 새로 안 생김.
TEST(ParkingMission, FastPhaseSweepRegression)
{
  struct Case {const char * name; SimCar car; SynthVision vis; double odom_scale, gyro_err;};
  SynthVision row2;
  row2.row2_hidden = true;
  row2.limo_clutter = 40;
  SynthVision cell_only;
  cell_only.start_line = false;
  std::vector<Case> cases = {
    {"nominal", car_at(-1.0, 0.0, 0.0), SynthVision{}, 1.0, 0.0},
    {"mismatch", car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.97, 0.004},
    {"vision_mm5", car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.95, 0.006},
    {"row2_limos", car_at(-1.0, 0.03, 0.04, 0.23), row2, 0.97, 0.004},
    {"cell_anchor", car_at(-0.45, 0.0, 0.0), cell_only, 1.0, 0.0},
    {"neighbor_limos", car_at(-1.0, 0.03, 0.04, 0.23), competition_limos(true), 0.97, 0.004},
    {"fake_white", car_at(-1.0, 0.03, 0.04, 0.23), competition_limos(false), 0.97, 0.004},
  };
  const double phases[5] = {0.0, 0.013, 0.027, 0.040, 0.053};
  const ParkingConfig base;
  const ParkingConfig fast = fast_cfg();   // v_corridor 0.35, turn_slow_margin 0.15 (기본)
  ParkingConfig both = fast_cfg();         // 참고: v_approach 0.30 까지 켠 설정 (작업 5 뒤 재평가)
  both.v_approach = 0.30;

  std::printf("[phase-sweep min_margin cm]  case: base(avg/min) -> new(avg/min)  [Δavg Δmin] corners_out | 참고 both avg\n");
  for (auto & cs : cases) {
    double b_sum = 0, f_sum = 0, o_sum = 0, b_min = 1e9, f_min = 1e9;
    int b_out = 0, f_out = 0;
    for (double ph : phases) {
      const RunResult b = run_parking(base, cs.car, cs.vis, cs.odom_scale, cs.gyro_err, 45.0, SimLidar{}, ph);
      const RunResult f = run_parking(fast, cs.car, cs.vis, cs.odom_scale, cs.gyro_err, 45.0, SimLidar{}, ph);
      const RunResult o = run_parking(both, cs.car, cs.vis, cs.odom_scale, cs.gyro_err, 45.0, SimLidar{}, ph);
      ASSERT_EQ(f.phase, ParkPhase::kDone) << cs.name << " phase=" << ph << "\n" << f.events;
      b_sum += b.fit.min_margin; f_sum += f.fit.min_margin; o_sum += o.fit.min_margin;
      b_min = std::min(b_min, b.fit.min_margin);
      f_min = std::min(f_min, f.fit.min_margin);
      b_out = std::max(b_out, b.fit.corners_out);
      f_out = std::max(f_out, f.fit.corners_out);
    }
    const double b_avg = b_sum / 5, f_avg = f_sum / 5, o_avg = o_sum / 5;
    std::printf("  %-16s %5.1f/%5.1f -> %5.1f/%5.1f  [Δavg %+.1f Δmin %+.1f] out %d->%d | %5.1f\n",
      cs.name, b_avg * 100, b_min * 100, f_avg * 100, f_min * 100,
      (f_avg - b_avg) * 100, (f_min - b_min) * 100, b_out, f_out, o_avg * 100);
    EXPECT_GE(f_avg, b_avg - 0.010) << cs.name << " 평균 여유 1.0 cm 넘게 줄음";
    EXPECT_GE(f_min, b_min - 0.015) << cs.name << " 최소 여유 1.5 cm 넘게 줄음";
    EXPECT_LE(f_out, b_out) << cs.name << " corners_out 새로 생김";
  }
}

// 활성화부터 완료까지 시간: 기존 설정 대 v_corridor 0.35 (표로 보고)
TEST(ParkingMission, FastReducesTime)
{
  const ParkingConfig base;
  const ParkingConfig fast = fast_cfg();
  const RunResult b = run_parking(base, car_at(-1.0, 0.0, 0.0), SynthVision{});
  const RunResult f = run_parking(fast, car_at(-1.0, 0.0, 0.0), SynthVision{});
  std::printf("[activate->done]  기존 %.2f s  v_corridor0.35 %.2f s  (단축 %.2f s)\n",
    b.activate_to_done(), f.activate_to_done(), b.activate_to_done() - f.activate_to_done());
  ASSERT_EQ(b.phase, ParkPhase::kDone) << b.events;
  ASSERT_EQ(f.phase, ParkPhase::kDone) << f.events;
  EXPECT_LT(f.activate_to_done(), b.activate_to_done());   // 빨라짐
}

// ── 작업 13: 칸 선 대체(fallback) 위치 확정 오검출 회귀 (작업 12 4-D) ──
// 실차 bag 200413(변형 D)에서, 시작선을 아직 has_line 으로 못 본 저각·원거리 프레임의 먼 흰 표식을
// 칸 세로선으로 오정합해 x=−0.05 에 잘못 초기화했다(진짜 −0.9). fixture = 그 프레임(00140)의 흰 점.
// 고치기 전: 한 프레임만으로 즉시 x≈−0.05 에 anchor (오검출). 고친 뒤: 연속 일치 + odom 모순없음 게이트로 거른다.

namespace
{
// 미션을 approach 로 띄우고 odom 으로 advance m 만큼 전진시킨다 (fallback 조건 raw>0.2 만족용)
void activate_and_advance(ParkingMission & m, double & t, double advance)
{
  m.on_state(4, 0, true);
  const int n = static_cast<int>(advance / (0.5 * 0.02));   // 0.5 m/s, dt 0.02
  for (int i = 0; i < n; ++i) {t += 0.02; m.on_motion(t, 0.5, 0.0);}
  m.step(t);
}
}  // namespace

// 오검출 프레임의 흰 점을 (odom 은 전진하는데) 그대로 여러 프레임 주면, 먼 표식이 P 에 고정이라
// anchor x 가 odom 과 같이 전진하지 않는다 → odom 모순 게이트가 거른다. 한 프레임만으로는 연속 미달로 안 잡는다.
// 고치기 전(게이트 없음)에는 첫 프레임에서 바로 x≈−0.05 로 anchor 해 실패했다.
TEST(ParkingMission, FallbackMisdetectFrameDoesNotAnchor)
{
  const auto pts = misdetect_frame_00140();
  ASSERT_GT(pts.size(), 200u) << "fixture 흰 점 수";

  ParkingConfig cfg;
  ParkingMission m{cfg};
  double t = 0.0;
  activate_and_advance(m, t, 0.35);

  // 한 프레임: 연속 fallback_consec(3) 미달 → anchor 안 함
  VisionObs o1;
  o1.stamp = t;
  o1.has_line = false;
  o1.white = pts;
  m.on_vision(o1);
  EXPECT_FALSE(m.anchored()) << "한 프레임만으로 anchor 하면 안 됨 (" << m.last_event() << ")";

  // 같은 점을 계속 줘도 (odom 전진) anchor 하지 않는다: 먼 표식은 고정이라 odom 과 모순
  for (int f = 0; f < 6; ++f) {
    for (int i = 0; i < 7; ++i) {t += 0.02; m.on_motion(t, 0.5, 0.0);}
    m.step(t);
    VisionObs o;
    o.stamp = t;
    o.has_line = false;
    o.white = pts;
    m.on_vision(o);
  }
  EXPECT_FALSE(m.anchored())
    << "오검출 프레임을 반복해도 anchor 하면 안 됨 — x=" << m.pose().x << " (" << m.last_event() << ")";
}

// 게이트를 꺼 둔(혹은 옛) 동작 확인용: 같은 fixture 로 search_x 를 직접 부르면 여전히 x≈−0.05 로 맞는다.
// (고친 코드의 게이트가 바로 이 잘못된 1프레임 확정을 막는다는 것을 고정한다.)
TEST(ParkingMission, FallbackMisdetectRawMatchStillHitsWrongX)
{
  const auto pts = misdetect_frame_00140();
  ar_parking::ParkingMapConfig mc;
  mc.target_col = 2;
  mc.extra_lines = true;
  ar_parking::ParkingMap map(mc);
  ar_parking::MapMatcher matcher(map.white_lines(), ar_parking::MatchParams{});
  const ar_parking::Pose2D guess{-0.30, 0.0, 0.0};   // fallback_x
  const ar_parking::MatchResult r = matcher.search_x(guess, pts);
  ASSERT_TRUE(r.ok);
  const double anchor_x = guess.x + r.delta.x;
  // 옛 fallback 은 r.ok && info[0]>=20 이면 바로 이 x 로 확정했다 (오검출)
  EXPECT_GT(r.info[0], 20.0) << "info[0]=" << r.info[0];
  EXPECT_NEAR(anchor_x, -0.05, 0.05) << "raw search_x 는 여전히 먼 표식에 끌려 x≈−0.05 (게이트가 이걸 막음)";
}

// 대체 위치 확정이 필요한 원래 경우(시작선을 놓침)는 계속 동작한다: 칸 선이 매 프레임 odom 과 같이
// 다가오므로 연속 일치 + odom 모순없음 게이트를 통과해 anchor 한다. (AnchorsOnCellLinesWithoutStartLine 보강)
TEST(ParkingMission, FallbackStillAnchorsWhenStartLineMissed)
{
  SynthVision vis;
  vis.start_line = false;
  const RunResult r = run_parking(ParkingConfig{}, car_at(-0.45, 0.0, 0.0), vis);
  print("fallback legit", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_NE(r.events.find("anchor cell lines"), std::string::npos) << "대체 위치 확정이 동작해야 함\n" << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.08);
}

// ── 작업 16: 가까운 거리 시작선 재확정 (pitch 과소 오차 영향 줄이기) ──
// SynthVision.pitch_err_deg 로 '노드가 선을 멀게 봄'(err≈pitch_err·0.095·d²)을 모의한다.
// 처음 확정은 멀리서(≤anchor_x_max) 되어 큰 오차가 들어가지만, 선이 near 창(≤anchor_near_max)으로
// 오면 다시 확정해 오차가 준다. near 를 끈 경우와 비교해 최종 추정 x 오차가 작아야 한다.
namespace
{
// 추정 뒷축 x − 실제 뒷축 x (정지 시). pitch 과소면 노드가 더 뒤(서쪽)라 믿어 est < true.
double est_x_error(const RunResult & r) {return r.est_pose.x - r.true_pose.x;}
}  // namespace

TEST(ParkingMission, NearReanchorReducesPitchError)
{
  SynthVision vis;
  vis.pitch_err_deg = 1.5;   // 공장 6.5 대신 5.0 쓴 정도의 과소
  // ICP per-frame 보정을 끄고(use_map_match=false) anchor+odom 만 남겨, 재확정의 효과를 직접 본다.
  // (켜 두면 추종 중 ICP 가 x 를 다시 맞춰 anchor 차이를 가린다 — 재생 열린 고리에서만 크게 보임.)
  ParkingConfig on;
  on.use_map_match = false;
  ParkingConfig off = on;
  off.anchor_near_max = 0.0;   // near 재확정 끔 (처음 먼 확정만)

  const RunResult r_on = run_parking(on, car_at(-1.0, 0.0, 0.0), vis);
  const RunResult r_off = run_parking(off, car_at(-1.0, 0.0, 0.0), vis);
  std::printf("[near reanchor] on est_x_err=%+.3f  off est_x_err=%+.3f (true x=%.3f)\n",
    est_x_error(r_on), est_x_error(r_off), r_on.true_pose.x);
  ASSERT_EQ(r_on.phase, ParkPhase::kDone) << r_on.events;
  EXPECT_NE(r_on.events.find("near re-anchor"), std::string::npos) << "near 재확정이 발동해야 함\n" << r_on.events;
  // near 재확정이 추정 x 오차 크기를 줄인다 (가까운 거리라 pitch 지렛대 작음)
  EXPECT_LT(std::abs(est_x_error(r_on)), std::abs(est_x_error(r_off)))
    << "on " << est_x_error(r_on) << " vs off " << est_x_error(r_off);
}

// 프레임이 드물면(처리율 낮음) near 재확정의 연속 조건을 못 채워 먼 확정을 유지한다 (깨지지 않음).
TEST(ParkingMission, NearReanchorKeepsFarAnchorWhenFramesRare)
{
  // vision_rate 를 흉내 내기 위해 run_parking 은 15 Hz 고정이므로, 여기선 연속 조건을 아주 크게 걸어
  // '프레임이 드물어 연속 일치가 안 되는' 상황을 모의한다 (near 확정이 안 되고 done 은 유지).
  SynthVision vis;
  vis.pitch_err_deg = 1.5;
  ParkingConfig cfg;
  cfg.anchor_near_consec = 99;   // 사실상 near 재확정 불가 (프레임 희박 극단)
  const RunResult r = run_parking(cfg, car_at(-1.0, 0.0, 0.0), vis);
  print("near rare", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;   // 먼 확정 유지로 정상 주차
  EXPECT_EQ(r.events.find("near re-anchor"), std::string::npos) << "드문 프레임엔 near 재확정 안 됨\n" << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
}

// ── issue #6: 연속 판정의 시점·창 ──
namespace
{
// 시작선 없이 칸 선만 보이는 직진 접근. 영상은 period 마다 찍히고 lags[k % n] 만큼 늦게 처리된다.
// 진입 순간 실제 뒷축 x = fallback_x 라 칸 선 대체 확정의 사전값이 맞다. anchor 하면 true.
bool fallback_anchors_with(const ParkingConfig & cfg, double v, double period, const std::vector<double> & lags,
  int frames)
{
  ParkingMission m{cfg};
  SynthVision vis;
  vis.start_line = false;
  const double dt = 0.01;
  double t = 0.0;
  m.on_state(4, 0, true);
  m.on_motion(t, v, 0.0);   // 첫 odom 은 시각만 잡는다 → 진행거리는 t 부터
  auto true_x = [&](double ts) {return cfg.fallback_x + v * ts;};
  auto advance_to = [&](double until) {
      while (t + dt <= until + 1e-9) {t += dt; m.on_motion(t, v, 0.0);}
      m.step(t);
    };
  const double t0 = 0.3 / v;   // raw 진행 0.3 m (fallback 조건 0.2 m 넘김) 뒤부터 영상
  for (int k = 0; k < frames && !m.anchored(); ++k) {
    const double stamp = t0 + period * k;
    advance_to(stamp + lags[k % lags.size()]);
    m.on_vision(vis.make(Pose2D{true_x(stamp), 0.0, 0.0}, stamp));
  }
  return m.anchored() && m.last_event().find("anchor cell lines") != std::string::npos;
}
}  // namespace

// 처리 지연이 프레임마다 달라도(0.02 / 0.24 s) 같은 칸 선은 같은 anchor 로 모여야 한다.
// 후보의 진행거리를 처리 시각 값으로 쓰면 지연 차 0.22 s × 0.35 m/s ≈ 7.7 cm 가 일치 허용(5 cm)을 넘어 확정 못 한다.
TEST(ParkingMission, FallbackGateUsesImageTimeProgress)
{
  const ParkingConfig cfg;
  EXPECT_TRUE(fallback_anchors_with(cfg, 0.35, 0.3, {0.02, 0.02}, 6)) << "지연 일정: 확정돼야 함 (대조)";
  EXPECT_TRUE(fallback_anchors_with(cfg, 0.35, 0.3, {0.02, 0.24}, 6)) << "지연 변동: 영상 시각 진행거리면 확정";
}

// 처리율이 낮아도(1.8 Hz: 3 프레임이 1.1 s 에 걸침) 연속 판정 창(consec_window) 안이면 확정한다.
TEST(ParkingMission, FallbackAnchorsAtLowVisionRate)
{
  const ParkingConfig cfg;
  EXPECT_TRUE(fallback_anchors_with(cfg, 0.20, 0.55, {0.05}, 6)) << "1.8 Hz 에서도 칸 선 대체 확정";
  ParkingConfig tight = cfg;
  tight.consec_window = 1.0;
  EXPECT_FALSE(fallback_anchors_with(tight, 0.20, 0.55, {0.05}, 6)) << "창 1.0 s 면 1.8 Hz 에서 3 프레임이 안 들어감";
}

// ── 작업 18: 방향별 정보량 게이팅 ──
using ar_parking::info_gate;

// 게이트 수식: 낮으면 0, 높으면 1, 중간 비례, 꺼짐(full<=zero)이면 1
TEST(ParkingMission, InfoGateMath)
{
  EXPECT_DOUBLE_EQ(info_gate(50, 40, 15), 1.0);   // info 높음
  EXPECT_DOUBLE_EQ(info_gate(40, 40, 15), 1.0);   // 경계
  EXPECT_DOUBLE_EQ(info_gate(10, 40, 15), 0.0);   // info 낮음
  EXPECT_DOUBLE_EQ(info_gate(15, 40, 15), 0.0);   // 경계
  EXPECT_NEAR(info_gate(27.5, 40, 15), 0.5, 1e-9);  // 중간 → 비례
  EXPECT_DOUBLE_EQ(info_gate(5, 0, 0), 1.0);      // 꺼짐(full=zero=0)
  EXPECT_DOUBLE_EQ(info_gate(100, 0, 0), 1.0);
}

namespace
{
// 초기화된 미션에 칸 선 정합이 생기는 vision 프레임을 주고, x 보정 적용 여부를 pose.x 변화로 본다.
// 세로선(x 정보)이 또렷한 합성 프레임: SynthVision 이 도면 세로선 점을 준다.
RunResult run_gate_case(double full_x, double zero_x)
{
  ParkingConfig cfg;
  cfg.vision_info_full_x = full_x;
  cfg.vision_info_zero_x = zero_x;
  // 모델 불일치를 줘 영상 x 보정이 실제로 일어나게 (odom 3% 짧음·시작자세 어긋남)
  return run_parking(cfg, car_at(-1.0, 0.03, 0.04, 0.23), SynthVision{}, 0.95, 0.006);
}
}  // namespace

// x 게이트를 완전히 끄게(문턱을 info 보다 크게) 만들면 x 보정이 0 → 켠(기본, info 충분) 경우보다
// 최종 x 가 다르게 수렴. 게이팅이 x 보정에 실제로 작용함을 확인.
TEST(ParkingMission, InfoGateSuppressesXWhenForcedLow)
{
  // zero_x·full_x 를 아주 크게 → 어떤 info_x 도 gate 0 (x 보정 꺼짐)
  const RunResult off = run_gate_case(1e9, 1e9 - 1);
  // 기본값(40/15): 세로선 또렷하면 gate≈1 (x 보정 켜짐)
  const RunResult on = run_gate_case(40.0, 15.0);
  std::printf("[info gate] x corr suppressed: true_x=%.3f  normal: true_x=%.3f\n",
    off.true_pose.x, on.true_pose.x);
  ASSERT_EQ(on.phase, ParkPhase::kDone) << on.events;
  ASSERT_EQ(off.phase, ParkPhase::kDone) << off.events;
  // 둘 다 주차는 하되, x 보정을 끈 쪽과 켠 쪽의 추정/실제가 유의미하게 다름 (게이트가 x 에 작용)
  EXPECT_GT(std::abs(off.est_pose.x - on.est_pose.x), 1e-3)
    << "off " << off.est_pose.x << " on " << on.est_pose.x;
}

// 기본 설정(y·yaw 게이팅 꺼짐 = full=zero=0)은 게이팅 추가 전과 동일하게 동작 (정합 보정 그대로).
// NominalParksCentered 와 같은 기준을 유지하는지로 확인.
TEST(ParkingMission, DefaultGatingKeepsNominal)
{
  ParkingConfig cfg;   // 기본: x 40/15, y·yaw 0/0(꺼짐)
  const RunResult r = run_parking(cfg, car_at(-1.0, 0.0, 0.0), SynthVision{});
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.fit.corners_out, 0);
  EXPECT_GT(r.fit.min_margin, 0.11);   // NominalParksCentered 와 같은 기준 (게이팅이 정상 정합을 안 깎음)
}

// ── 빈 칸 찾기 (auto_col): 라이다로 1행의 빈 열을 정해 그 열에 주차 ──
namespace
{
ParkingConfig auto_cfg()
{
  ParkingConfig c;
  c.auto_col = true;
  return c;
}

struct Layout
{
  SimScan scan;
  SynthVision vis;
};

// blocked: LIMO 가 있는 1행 열. row2: 2행 세 칸에도 LIMO
Layout layout(std::vector<int> blocked, bool row2 = true)
{
  Layout l;
  for (int c : blocked) {l.scan.boxes.push_back(limo_in_col(c));}
  if (row2) {
    for (double cx : {0.73, 1.25, 1.77}) {l.scan.boxes.push_back({cx, -1.185, 0.22, 0.32});}
  }
  l.vis.limos = l.scan.boxes;   // 카메라도 같은 LIMO 에 바닥 선이 가린다
  return l;
}

RunResult run_auto(const ParkingConfig & cfg, const Layout & l, SimCar car = car_at(-1.0, 0.0, 0.0),
  double odom_scale = 1.0, double gyro_err = 0.0)
{
  return run_parking(cfg, car, l.vis, odom_scale, gyro_err, 45.0, SimLidar{}, 0.0, &l.scan);
}

void print_auto(const char * name, const RunResult & r)
{
  std::printf("[%s] phase=%s col=%d true=(%.3f, %.3f, %.1fdeg) min_margin=%.3f out=%d\n", name,
    ar_parking::to_string(r.phase).c_str(), r.col, r.true_pose.x, r.true_pose.y,
    r.true_pose.yaw * 180 / M_PI, r.fit_col.min_margin, r.fit_col.corners_out);
}
}  // namespace

TEST(ParkingAutoCol, ParksInColumn1WhenItIsFree)
{
  const RunResult r = run_auto(auto_cfg(), layout({2, 3}));
  print_auto("auto col1", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.col, 1);
  EXPECT_EQ(r.fit_col.corners_out, 0);
  EXPECT_GT(r.fit_col.min_margin, 0.08);
}

TEST(ParkingAutoCol, ParksInColumn2WhenItIsFree)
{
  const RunResult r = run_auto(auto_cfg(), layout({1, 3}));
  print_auto("auto col2", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.col, 2);
  EXPECT_EQ(r.fit_col.corners_out, 0);
  EXPECT_GT(r.fit_col.min_margin, 0.08);
}

TEST(ParkingAutoCol, ParksInColumn3WhenItIsFree)
{
  const RunResult r = run_auto(auto_cfg(), layout({1, 2}));
  print_auto("auto col3", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.col, 3);
  EXPECT_EQ(r.fit_col.corners_out, 0);
  EXPECT_GT(r.fit_col.min_margin, 0.08);
}

// 2행에 LIMO 가 없어도(빈 칸 뒤에서 돌아오는 빔이 없음) 같은 열을 고른다
TEST(ParkingAutoCol, WorksWithoutRowTwoLimos)
{
  for (int free_col = 1; free_col <= 3; ++free_col) {
    std::vector<int> blocked;
    for (int c = 1; c <= 3; ++c) {
      if (c != free_col) {blocked.push_back(c);}
    }
    const RunResult r = run_auto(auto_cfg(), layout(blocked, false));
    ASSERT_EQ(r.phase, ParkPhase::kDone) << "free " << free_col << "\n" << r.events;
    EXPECT_EQ(r.col, free_col);
    EXPECT_EQ(r.fit_col.corners_out, 0) << "free " << free_col;
  }
}

// 모델 오차(축거·odom·자이로·시작 자세)가 있어도 세 열 모두 칸 안
TEST(ParkingAutoCol, HandlesModelMismatchInEveryColumn)
{
  for (int free_col = 1; free_col <= 3; ++free_col) {
    std::vector<int> blocked;
    for (int c = 1; c <= 3; ++c) {
      if (c != free_col) {blocked.push_back(c);}
    }
    const RunResult r = run_auto(auto_cfg(), layout(blocked), car_at(-1.0, 0.03, 0.04, 0.23), 0.97, 0.004);
    print_auto("auto mismatch", r);
    ASSERT_EQ(r.phase, ParkPhase::kDone) << "free " << free_col << "\n" << r.events;
    EXPECT_EQ(r.col, free_col);
    EXPECT_EQ(r.fit_col.corners_out, 0) << "free " << free_col;
  }
}

// 2열이 빈 배치에서는 열 고정(예전 방식)과 같은 자리에 선다
TEST(ParkingAutoCol, Column2MatchesFixedColumn)
{
  const Layout l = layout({1, 3});
  const RunResult a = run_auto(auto_cfg(), l);
  const RunResult f = run_parking(ParkingConfig{}, car_at(-1.0, 0.0, 0.0), l.vis);
  ASSERT_EQ(a.phase, ParkPhase::kDone) << a.events;
  ASSERT_EQ(f.phase, ParkPhase::kDone) << f.events;
  EXPECT_NEAR(a.true_pose.x, f.true_pose.x, 0.02);
  EXPECT_NEAR(a.true_pose.y, f.true_pose.y, 0.02);
}

// 라이다 스캔이 한 장도 없으면 default_col
TEST(ParkingAutoCol, NoLidarUsesDefaultColumn)
{
  const Layout l = layout({1, 3});
  const RunResult r = run_parking(auto_cfg(), car_at(-1.0, 0.0, 0.0), l.vis);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.col, 2);
  ParkingConfig c3 = auto_cfg();
  c3.default_col = 3;
  EXPECT_EQ(run_parking(c3, car_at(-1.0, 0.0, 0.0), layout({1, 2}).vis).col, 3);
}

// 세 칸이 다 막혀 있으면 꺾지 않고 정지(실패)
TEST(ParkingAutoCol, AllBlockedFailsWithoutTurning)
{
  const RunResult r = run_auto(auto_cfg(), layout({1, 2, 3}));
  EXPECT_EQ(r.phase, ParkPhase::kFail) << r.events;
  EXPECT_EQ(r.col, 0);
  EXPECT_LT(std::abs(r.true_pose.yaw), 0.2);
  EXPECT_NE(r.events.find("no free cell"), std::string::npos) << r.events;
}

// 열을 정하기 전에는 v_corridor 로 올리지 않는다
TEST(ParkingAutoCol, NoSpeedUpBeforeColumnIsChosen)
{
  ParkingConfig cfg = auto_cfg();
  cfg.v_corridor = 0.35;
  const RunResult r = run_auto(cfg, layout({1, 2}));
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.col, 3);
  EXPECT_LE(r.v_cmd_max_unchosen, cfg.v_approach + 1e-9);
}

// 먼 확정 뒤 가까이서 다시 확정(위치가 바뀜)해도 열 배정이 맞다: 쌓아 둔 스캔을 새 위치로 다시 넣는다
TEST(ParkingAutoCol, ReanchorKeepsTheRightColumn)
{
  Layout l = layout({2, 3});
  l.vis.pitch_err_deg = 1.5;
  const RunResult r = run_auto(auto_cfg(), l);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_NE(r.events.find("near re-anchor"), std::string::npos) << r.events;
  EXPECT_EQ(r.col, 1);
  EXPECT_EQ(r.fit_col.corners_out, 0);
}

// 현장 설정(계획 반경 0.50, 붙기 0.30 m, 목표 −0.08): 1열은 회전이 시작선 뒤 0.15 m 라 붙기를 시작선 앞에서 한다
TEST(ParkingAutoCol, FieldConfigColumn1BuildsPathAndParks)
{
  ParkingConfig cfg = auto_cfg();
  cfg.radius_plan = 0.50;
  cfg.shift_len = 0.30;
  cfg.goal_dx = -0.08;
  const RunResult r = run_auto(cfg, layout({2, 3}));
  print_auto("auto col1 field", r);
  ASSERT_EQ(r.phase, ParkPhase::kDone) << r.events;
  EXPECT_EQ(r.col, 1);
  EXPECT_EQ(r.fit_col.corners_out, 0);
}
