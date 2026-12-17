// PurePursuit 테스트. 정답은 옛 Python 제어기(autorace_control/follower.py)의 틱별 출력 (make_fixtures.py).
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <string>
#include <vector>

#include "ar_lane_follower/imu_yaw.hpp"
#include "ar_lane_follower/pose.hpp"
#include "ar_lane_follower/pure_pursuit.hpp"
#include "reference_cases.hpp"

using namespace ar_lane_follower;

namespace
{
const YAML::Node kParams =
  YAML::LoadFile(std::string(TEST_DIR) + "/../config/lane_follower.yaml")["/**"]["ros__parameters"];

// 패키지 YAML 을 그대로 읽는다 (설정값이 YAML 한 곳에만 있게)
FollowerConfig load_yaml()
{
  const YAML::Node & p = kParams;
  FollowerConfig c;
  c.v_max = p["v_max"].as<double>();
  c.k_gain = p["k_gain"].as<double>();
  c.steer_scale = p["steer_scale"].as<double>();
  c.lookahead = p["lookahead"].as<double>();
  c.Ld_min = p["Ld_min"].as<double>();
  c.Ld_max = p["Ld_max"].as<double>();
  c.conf_min = p["conf_min"].as<double>();
  c.stale_time = p["stale_time"].as<double>();
  c.hold_time = p["hold_time"].as<double>();
  c.k_on = p["k_on"].as<double>();
  c.on_ticks = p["on_ticks"].as<int>();
  c.latch_radius = p["latch_radius"].as<double>();
  c.k_straight = p["k_straight"].as<double>();
  c.off_ticks = p["off_ticks"].as<int>();
  c.lost_turn_max = p["lost_turn_max"].as<double>();
  c.v_min_ratio = p["v_min_ratio"].as<double>();
  c.a_max = p["a_max"].as<double>();
  c.d_max = p["d_max"].as<double>();
  c.k_max = p["k_max"].as<double>();
  c.dk_max = p["dk_max"].as<double>();
  c.wheelbase = p["wheelbase"].as<double>();
  c.steer_max = p["steer_max"].as<double>();
  c.yaw_damp = p["yaw_damp"].as<double>();
  c.yaw_damp_v_min = p["yaw_damp_v_min"].as<double>();
  return c;
}

const double kDt = 1.0 / kParams["rate"].as<double>();

std::vector<Point2> ref_path(int id)
{
  std::vector<Point2> pts;
  for (double x : kRefPathX) {
    const double y = id == 0 ? 0.0 : id == 1 ? -0.6 * x * x : 0.10;
    pts.push_back({x, y});
  }
  return pts;
}
}  // namespace

// 7 가지 시나리오에서 틱마다 Python 과 같은 명령·모드·래치
TEST(PurePursuit, MatchesPythonReference)
{
  // 기준값(reference_cases.hpp)은 v_max 1.1 로 만들었다. v_max 는 현장에서 바꾸므로 여기서는 1.1 로 고정
  FollowerConfig ref_cfg = load_yaml();
  ref_cfg.v_max = 1.1;
  for (const auto & c : kRefCases) {
    PurePursuit pp(ref_cfg);
    for (size_t i = 0; i < c.ticks.size(); ++i) {
      const RefTick & r = c.ticks[i];
      SCOPED_TRACE(std::string(c.name) + " tick " + std::to_string(i));
      const double t = i * kDt;
      std::optional<Pose2D> pose;
      if (r.has_pose) {pose = Pose2D{r.px, r.py, r.pyaw};}
      if (r.has_path) {pp.update_path(ref_path(r.path_id), r.conf, pose, t);}
      const Command cmd = pp.step(t, pose, kDt);
      ASSERT_NEAR(cmd.speed, r.v, 1e-9);
      ASSERT_NEAR(cmd.omega, r.w, 1e-9);
      ASSERT_EQ(static_cast<int>(cmd.mode), r.mode);
      ASSERT_EQ(cmd.latched, r.latched != 0);
    }
  }
}

TEST(PurePursuit, TargetIsFirstPathPointBeyondLookahead)
{
  PurePursuit pp(load_yaml());
  pp.update_path(ref_path(2), 1.0, std::nullopt, 0.0);
  const Command cmd = pp.step(0.0, std::nullopt, kDt);
  ASSERT_TRUE(cmd.has_target);
  EXPECT_NEAR(cmd.lookahead, load_yaml().Ld_min, 1e-12);    // 정지 상태 속도 비례값은 Ld_min 보다 작다
  EXPECT_GE(std::hypot(cmd.target_x, cmd.target_y), cmd.lookahead);
  EXPECT_NEAR(cmd.target_y, 0.10, 1e-12);
}

TEST(PurePursuit, ResetMotionRestartsFromZeroSpeed)
{
  PurePursuit pp(load_yaml());
  for (int i = 0; i < 20; ++i) {
    pp.update_path(ref_path(0), 1.0, std::nullopt, i * kDt);
    pp.step(i * kDt, std::nullopt, kDt);
  }
  pp.reset_motion();
  pp.update_path(ref_path(0), 1.0, std::nullopt, 20 * kDt);
  const Command cmd = pp.step(20 * kDt, std::nullopt, kDt);
  EXPECT_NEAR(cmd.speed, load_yaml().a_max * kDt, 1e-12);   // 가속 제한으로 한 틱만큼만
}

TEST(Steering, ScaleThenClampToSteerMax)
{
  FollowerConfig c = load_yaml();
  EXPECT_DOUBLE_EQ(steering_angle(0.0, 1.0, c), 0.0);                 // 정지 중에는 0
  const double raw = std::atan(c.wheelbase * 0.2 / 1.0);
  EXPECT_NEAR(steering_angle(1.0, 0.2, c), raw * c.steer_scale, 1e-12);
  EXPECT_NEAR(steering_angle(1.0, 50.0, c), c.steer_max, 1e-12);     // 한계에서 자름
  EXPECT_NEAR(steering_angle(1.0, -50.0, c), -c.steer_max, 1e-12);
}

TEST(ImuYaw, LearnsBiasWhileStoppedThenIntegrates)
{
  ImuYaw imu(2.0);
  // 움직이는 동안 모은 표본은 버린다
  imu.on_imu(0.0, 0.5, false);
  // 정지 중 2초: 바이어스 0.01
  for (int i = 0; i <= 200; ++i) {imu.on_imu(1.0 + i * 0.01, 0.01, true);}
  ASSERT_TRUE(imu.ready());
  EXPECT_NEAR(imu.bias(), 0.01, 1e-12);
  // 처음 odom 요에 맞춘다
  EXPECT_NEAR(*imu.fuse(0.3), 0.3, 1e-12);
  // 1초 동안 0.11 rad/s → 바이어스 빼고 0.1 rad 돔
  for (int i = 1; i <= 100; ++i) {imu.on_imu(3.0 + i * 0.01, 0.11, false);}
  EXPECT_NEAR(*imu.fuse(9.9), 0.4, 1e-9);       // odom 요는 무시하고 자이로 적분
}

TEST(ImuYaw, NotReadyBeforeBias)
{
  ImuYaw imu(2.0);
  imu.on_imu(0.0, 0.0, true);
  EXPECT_FALSE(imu.ready());
  EXPECT_FALSE(imu.fuse(0.3).has_value());
}

// ── 요레이트 감쇠 ──────────────────────────────────────────────────────────
namespace
{
// 반경 R 원호 경로 (왼쪽 +). R 이 0 이면 직선 y = 0
std::vector<Point2> arc_path(double R)
{
  std::vector<Point2> pts;
  for (double x : kRefPathX) {
    pts.push_back({x, R == 0.0 ? 0.0 : (R > 0 ? 1 : -1) * (std::abs(R) - std::sqrt(R * R - x * x))});
  }
  return pts;
}

FollowerConfig damp_cfg(double yaw_damp)
{
  FollowerConfig c = load_yaml();
  c.yaw_damp = yaw_damp;
  c.dk_max = 1e9;          // 곡률 변화율 제한을 풀어 감쇠 항만 비교
  c.a_max = 1e9;           // 첫 틱부터 v_max (v_ref 가 정해지게)
  return c;
}

// 같은 입력으로 감쇠 있음/없음을 한 틱 돌려 명령 곡률(ω/v)을 비교
std::pair<double, double> curvature_with_without(double R, double yaw_rate, double yaw_damp)
{
  PurePursuit with(damp_cfg(yaw_damp)), without(damp_cfg(yaw_damp));
  for (int i = 0; i < 2; ++i) {     // 두 틱: 첫 틱으로 v_prev 를 v_max 로
    with.update_path(arc_path(R), 1.0, std::nullopt, i * kDt);
    without.update_path(arc_path(R), 1.0, std::nullopt, i * kDt);
    const Command a = with.step(i * kDt, std::nullopt, kDt, yaw_rate);
    const Command b = without.step(i * kDt, std::nullopt, kDt, std::nullopt);
    if (i == 1) {return {a.omega / a.speed, b.omega / b.speed};}
  }
  return {0, 0};
}
}  // namespace

// 직선 경로인데 차가 왼쪽으로 돌고 있으면(흔들림) 그만큼 오른쪽으로 덜어 낸다
TEST(YawDamping, StraightPathOpposesYawRate)
{
  const FollowerConfig c = damp_cfg(0.3);
  const double r = 0.5;                                   // 왼쪽으로 0.5 rad/s 회전 중
  const auto [k_with, k_without] = curvature_with_without(0.0, r, 0.3);
  EXPECT_NEAR(k_without, 0.0, 1e-9);
  EXPECT_NEAR(k_with, -0.3 * (r / std::max(c.v_max, c.yaw_damp_v_min)), 1e-9);
}

// 곡선을 경로 곡률만큼 정상적으로 돌고 있으면 감쇠 항은 0 (곡선 조향 세기를 줄이지 않는다)
TEST(YawDamping, SteadyCurveIsNotWeakened)
{
  const FollowerConfig c = damp_cfg(0.3);
  const double R = -1.5;                                  // 오른쪽 반경 1.5m
  const double r = c.v_max / R;                           // 경로 곡률대로 도는 요레이트
  const auto [k_with, k_without] = curvature_with_without(R, r, 0.3);
  EXPECT_NEAR(k_with, k_without, 1e-6);
}

// yaw_damp 0 이면 요레이트를 줘도 그대로
TEST(YawDamping, ZeroGainDoesNothing)
{
  const auto [k_with, k_without] = curvature_with_without(-1.5, 0.9, 0.0);
  EXPECT_NEAR(k_with, k_without, 1e-12);
}

// ── 속도별 조향 모델 (#28) ──
namespace
{
LowSpeedModel load_low()
{
  const YAML::Node p = kParams;
  LowSpeedModel m;
  m.v_upto = p["low_speed.v_upto"].as<double>();
  m.lookahead = p["low_speed.lookahead"].as<double>();
  m.k_gain = p["low_speed.k_gain"].as<double>();
  m.steer_scale = p["low_speed.steer_scale"].as<double>();
  return m;
}
}  // namespace

// 0.2~0.8 은 라바콘(ar_cones) 실차 값: 전방주시 0.4 고정, 이득 1.0, 배율 1.6
TEST(SpeedModel, LowSpeedUsesConesTuning)
{
  for (const double v : {0.2, 0.3, 0.8}) {
    FollowerConfig c = load_yaml();
    c.v_max = v;
    const FollowerConfig o = apply_speed_model(c, load_low());
    EXPECT_DOUBLE_EQ(o.k_gain, 1.0) << v;
    EXPECT_DOUBLE_EQ(o.steer_scale, 1.6) << v;
    EXPECT_DOUBLE_EQ(o.Ld_min, 0.4) << v;
    EXPECT_DOUBLE_EQ(o.Ld_max, 0.4) << v;
    EXPECT_DOUBLE_EQ(o.v_max, v) << v;
    EXPECT_DOUBLE_EQ(o.a_max, c.a_max) << v;         // 출력 제한 등 나머지는 그대로
  }
}

// 평소 주행(저속 기준 v_upto 보다 빠름)은 lane-driving 실차 값 그대로
TEST(SpeedModel, NormalSpeedKeepsLaneTuning)
{
  const FollowerConfig c = load_yaml();
  ASSERT_GT(c.v_max, load_low().v_upto);   // v_max 는 현장에서 바꾼다 (1.1·1.2·1.4)
  const FollowerConfig o = apply_speed_model(c, load_low());
  EXPECT_DOUBLE_EQ(o.k_gain, 2.75);
  EXPECT_DOUBLE_EQ(o.steer_scale, 1.3);
  EXPECT_DOUBLE_EQ(o.lookahead, 0.52);
  EXPECT_DOUBLE_EQ(o.Ld_min, 1.25);
  EXPECT_DOUBLE_EQ(o.Ld_max, 1.40);
}

// 저속 값으로 달리면 전방주시는 속도와 상관없이 0.4
TEST(SpeedModel, LowSpeedLookaheadIsFixed)
{
  FollowerConfig c = load_yaml();
  c.v_max = 0.3;
  PurePursuit pp(apply_speed_model(c, load_low()));
  pp.update_path({{0.2, 0.0}, {0.4, 0.0}, {0.6, 0.0}, {0.8, 0.0}}, 1.0, std::nullopt, 0.0);
  const Command cmd = pp.step(0.05, std::nullopt, 0.05, std::nullopt);
  EXPECT_NEAR(cmd.lookahead, 0.4, 1e-12);
}

// 저속(0.8 이하)에는 곡선 주행 로직(코너 래치·끊김 회전·요레이트 감쇠)을 안 쓴다.
// 곡선은 1.1 에서만 달리고, 저속 곡선 미션(M8 라바콘·M7 3차선)은 이 로직 없이 ar_path_tracker 로 실차 통과했다.
// 저속 전방주시 0.4 에서는 직선에서 5 cm 만 비켜도 래치가 '급한 우회전'으로 잘못 걸렸다.
TEST(SpeedModel, LowSpeedNoCornerLatchOnStraightOffset)
{
  FollowerConfig c = load_yaml();
  c.v_max = 0.3;
  PurePursuit pp(apply_speed_model(c, load_low()));
  for (int i = 0; i < 20; ++i) {
    std::vector<Point2> path;
    for (double x = 0.05; x <= 1.30; x += 0.05) {path.push_back({x, -0.05});}
    pp.update_path(path, 1.0, std::nullopt, i * 0.05);
    const Command cmd = pp.step(i * 0.05 + 0.01, std::nullopt, 0.05, std::nullopt);
    EXPECT_FALSE(cmd.latched) << i;
  }
}

// 저속에서 급한 우회전 중 인식이 끊기면 회전을 이어가지 않고 선다 (ar_path_tracker 끊김과 같게)
TEST(SpeedModel, LowSpeedStopsWhenPathLostInTurn)
{
  FollowerConfig c = load_yaml();
  c.v_max = 0.3;
  PurePursuit pp(apply_speed_model(c, load_low()));
  std::vector<Point2> path;
  for (double a = 0.0; a < 1.2; a += 0.05) {path.push_back({0.5 * std::sin(a), -0.5 * (1.0 - std::cos(a))});}
  pp.update_path(path, 1.0, std::nullopt, 0.0);
  for (int i = 0; i < 5; ++i) {pp.step(0.01 + i * 0.05, std::nullopt, 0.05, std::nullopt);}
  const Command cmd = pp.step(5.0, std::nullopt, 0.05, std::nullopt);   // 경로가 오래 끊김
  EXPECT_EQ(cmd.mode, Mode::kLost);
  EXPECT_DOUBLE_EQ(apply_speed_model(c, load_low()).yaw_damp, 0.0);
}

// 1.1 은 곡선 로직을 그대로 쓴다
TEST(SpeedModel, NormalSpeedKeepsCornerLogic)
{
  const FollowerConfig c = load_yaml();
  const FollowerConfig o = apply_speed_model(c, load_low());
  EXPECT_DOUBLE_EQ(o.k_on, c.k_on);
  EXPECT_DOUBLE_EQ(o.lost_turn_max, c.lost_turn_max);
  EXPECT_DOUBLE_EQ(o.yaw_damp, c.yaw_damp);
}

// 미션 → 차선 전환 시간 계산에 쓰는 목표 속도: 곡선 구간·속도 상한을 반영 (11-15)
TEST(PurePursuit, TargetSpeedFollowsCurveZoneAndCap)
{
  FollowerConfig c = load_yaml();
  c.v_max = 1.1;
  c.curve_speed = 0.81;
  PurePursuit pp(c);
  EXPECT_DOUBLE_EQ(pp.target_speed(), 1.1);
  pp.set_curve_zone(true);
  EXPECT_DOUBLE_EQ(pp.target_speed(), 0.81);
  pp.set_speed_cap(0.3);
  EXPECT_DOUBLE_EQ(pp.target_speed(), 0.3);
}
