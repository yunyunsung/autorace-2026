#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "ar_motion_calib/calib_sequencer.hpp"
#include "sim_car.hpp"

using ar_motion_calib::CalibCmd;
using ar_motion_calib::CalibSequencer;
using ar_motion_calib::Phase;
using ar_motion_calib::TestKind;
using ar_motion_calib::TestParams;
using ar_motion_calib_test::run_to_end;
using ar_motion_calib_test::SimCar;

namespace
{
TestParams circle(double speed, double steer)
{
  TestParams p;
  p.kind = TestKind::kCircle;
  p.speed = speed;
  p.steer = steer;
  return p;
}
const double kR50 = 0.20 / std::tan(0.5);  // 축거 0.2, 조향 0.5 rad → 0.366 m
}  // namespace

TEST(ParseTest, Names)
{
  EXPECT_EQ(ar_motion_calib::parse_test("circle"), TestKind::kCircle);
  EXPECT_EQ(ar_motion_calib::parse_test("stop"), TestKind::kStop);
  EXPECT_EQ(ar_motion_calib::parse_test("straight"), TestKind::kStraight);
  EXPECT_EQ(ar_motion_calib::parse_test("turn"), TestKind::kTurn);
  EXPECT_THROW(ar_motion_calib::parse_test("donut"), std::invalid_argument);
}

// 시작 전에는 정지 명령만 내고, 정지 중 자이로 평균을 바이어스로 잡는다
TEST(CalibSequencer, SettleSendsZeroAndEstimatesBias)
{
  CalibSequencer seq(circle(0.2, -0.5));
  for (int i = 0; i < 90; ++i) {   // 1.8초 < settle 2초
    const CalibCmd c = seq.update(0.0, 0.01, 0.02, true);
    EXPECT_DOUBLE_EQ(c.speed, 0.0);
    EXPECT_DOUBLE_EQ(c.steer, 0.0);
  }
  EXPECT_EQ(seq.phase(), Phase::kSettle);
  for (int i = 0; i < 15; ++i) {seq.update(0.0, 0.01, 0.02, true);}
  EXPECT_EQ(seq.phase(), Phase::kRun);
  EXPECT_NEAR(seq.result().gyro_bias, 0.01, 1e-9);
}

// 정지 대기 중 차가 움직이면 바이어스 표본을 버리고 다시 모은다
TEST(CalibSequencer, SettleRestartsIfMoving)
{
  CalibSequencer seq(circle(0.2, -0.5));
  for (int i = 0; i < 90; ++i) {seq.update(0.0, 0.0, 0.02, true);}
  seq.update(0.05, 0.0, 0.02, true);
  for (int i = 0; i < 50; ++i) {seq.update(0.0, 0.0, 0.02, true);}
  EXPECT_EQ(seq.phase(), Phase::kSettle);
}

// 센서가 아직 안 왔으면 시작 전에는 기다린다 (중단하지 않음)
TEST(CalibSequencer, WaitsForSensorsBeforeStart)
{
  CalibSequencer seq(circle(0.2, -0.5));
  for (int i = 0; i < 200; ++i) {seq.update(0.0, 0.0, 0.02, false);}
  EXPECT_EQ(seq.phase(), Phase::kSettle);
  EXPECT_FALSE(seq.finished());
}

TEST(CalibSequencer, CircleRightForwardMeasuresRadius)
{
  CalibSequencer seq(circle(0.2, -0.5));
  SimCar car;
  car.gyro_bias = 0.02;
  const CalibCmd last = run_to_end(seq, car);
  ASSERT_EQ(seq.phase(), Phase::kDone);
  const auto & r = seq.result();
  EXPECT_TRUE(r.ok);
  EXPECT_NEAR(r.radius, kR50, 0.005);
  EXPECT_NEAR(r.l_eff, 0.20, 0.003);
  EXPECT_LT(r.yaw_rate, 0.0);           // 오른쪽
  EXPECT_NEAR(r.measured_deg, 360.0, 3.0);
  EXPECT_NEAR(r.mean_speed, 0.2, 0.005);
  EXPECT_NEAR(r.gyro_bias, 0.02, 1e-6);
  EXPECT_DOUBLE_EQ(last.speed, 0.0);
  EXPECT_DOUBLE_EQ(last.steer, 0.0);
}

TEST(CalibSequencer, CircleReverseMeasuresRadius)
{
  CalibSequencer seq(circle(-0.2, 0.5));
  SimCar car;
  run_to_end(seq, car);
  ASSERT_EQ(seq.phase(), Phase::kDone);
  EXPECT_NEAR(seq.result().radius, kR50, 0.005);
  EXPECT_LT(car.x, 0.5);
}

TEST(CalibSequencer, StopMeasuresStoppingDistance)
{
  TestParams p;
  p.kind = TestKind::kStop;
  p.speed = 0.2;
  p.distance = 0.5;
  CalibSequencer seq(p);
  SimCar car;
  run_to_end(seq, car);
  ASSERT_EQ(seq.phase(), Phase::kDone);
  const auto & r = seq.result();
  EXPECT_GE(r.dist_at_stop_cmd, 0.5);
  EXPECT_LT(r.dist_at_stop_cmd, 0.51);
  EXPECT_NEAR(r.speed_at_stop_cmd, 0.2, 0.005);
  // 1차 지연 정지거리: 연속이면 v·τ = 0.030, sim 은 0.02초 단위라 v·(τ − dt) = 0.2 × 0.13 = 0.026
  EXPECT_NEAR(r.stop_distance, 0.026, 0.002);
  EXPECT_GT(r.stop_time, 0.3);
  EXPECT_NEAR(r.total_distance, r.dist_at_stop_cmd + r.stop_distance, 1e-9);
}

TEST(CalibSequencer, StraightReportsTotalDistance)
{
  TestParams p;
  p.kind = TestKind::kStraight;
  p.speed = 0.2;
  p.distance = 1.25;
  CalibSequencer seq(p);
  SimCar car;
  run_to_end(seq, car);
  ASSERT_EQ(seq.phase(), Phase::kDone);
  EXPECT_NEAR(seq.result().total_distance, car.x, 0.002);   // odom = 실제 (sim)
  EXPECT_GT(seq.result().total_distance, 1.25);
  EXPECT_NEAR(seq.result().final_pose.y, 0.0, 1e-6);
}

// 주차 회전: 0.3 직진 → 오른쪽 90° → 0.1 직진. 뒷축 최종 ≈ (0.3 + R, −(R + 0.1))
TEST(CalibSequencer, TurnRightNinety)
{
  TestParams p;
  p.kind = TestKind::kTurn;
  p.speed = 0.2;
  p.steer = -0.5;
  p.angle_deg = 90.0;
  p.distance = 0.3;
  p.post_distance = 0.1;
  CalibSequencer seq(p);
  SimCar car;
  run_to_end(seq, car);
  ASSERT_EQ(seq.phase(), Phase::kDone);
  const auto & r = seq.result();
  EXPECT_TRUE(r.ok);
  EXPECT_NEAR(r.final_yaw_deg, -90.0, 4.0);
  EXPECT_NEAR(r.turn_deg, -90.0, 4.0);
  EXPECT_NEAR(r.final_pose.x, 0.3 + kR50, 0.04);
  EXPECT_NEAR(r.final_pose.y, -(kR50 + 0.1), 0.06);
  // odom 결과가 sim 실제 위치와 같은지 (기구학 sim 이므로 같아야 함)
  EXPECT_NEAR(r.final_pose.x, car.x, 0.003);
  EXPECT_NEAR(r.final_pose.y, car.y, 0.003);
  // 앞범퍼 중앙 = 뒷축 + 0.26 · 방향, 출발 때 앞범퍼 (0.26, 0) 기준
  EXPECT_NEAR(r.bumper_x, car.x + 0.26 * std::cos(car.yaw) - 0.26, 0.004);
  EXPECT_NEAR(r.bumper_y, car.y + 0.26 * std::sin(car.yaw), 0.004);
}

// 조향 지연 보상: lead_deg 만큼 일찍 풀면 최종 방향이 목표에 더 가까움
TEST(CalibSequencer, TurnLeadReducesOvershoot)
{
  TestParams p;
  p.kind = TestKind::kTurn;
  p.speed = 0.2;
  p.steer = -0.5;
  p.angle_deg = 90.0;
  p.distance = 0.2;
  p.post_distance = 0.1;
  CalibSequencer a(p);
  SimCar ca;
  run_to_end(a, ca);
  p.lead_deg = 2.0;
  CalibSequencer b(p);
  SimCar cb;
  run_to_end(b, cb);
  EXPECT_LT(std::abs(b.result().final_yaw_deg + 90.0), std::abs(a.result().final_yaw_deg + 90.0));
}

TEST(CalibSequencer, AbortsWhenSensorsDropWhileMoving)
{
  CalibSequencer seq(circle(0.2, -0.5));
  SimCar car;
  CalibCmd c;
  for (int i = 0; i < 200; ++i) {   // 정지 2초 + 주행 2초
    c = seq.update(car.vx(), car.gz(), 0.02, true);
    car.step(c, 0.02);
  }
  ASSERT_EQ(seq.phase(), Phase::kRun);
  c = seq.update(car.vx(), car.gz(), 0.02, false);
  EXPECT_EQ(seq.phase(), Phase::kAborted);
  EXPECT_TRUE(seq.finished());
  EXPECT_FALSE(seq.result().ok);
  EXPECT_FALSE(seq.result().reason.empty());
  EXPECT_DOUBLE_EQ(c.speed, 0.0);
  EXPECT_DOUBLE_EQ(c.steer, 0.0);
  c = seq.update(car.vx(), car.gz(), 0.02, true);   // 끝난 뒤에는 계속 정지
  EXPECT_DOUBLE_EQ(c.speed, 0.0);
}

TEST(CalibSequencer, AbortsOnTimeout)
{
  TestParams p = circle(0.2, -0.5);
  p.timeout = 5.0;   // 원 한 바퀴(약 12초)보다 짧음
  CalibSequencer seq(p);
  SimCar car;
  run_to_end(seq, car);
  EXPECT_EQ(seq.phase(), Phase::kAborted);
  EXPECT_FALSE(seq.result().ok);
}
