// ControlMux 테스트: control 이 경로 종류(차선/미션)에 따라 추종기를 고르고, stop·slow 를 출력단에서 건다.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "ar_lane_follower/control_mux.hpp"
#include "ar_lane_follower/pure_pursuit.hpp"
#include "ar_path_tracker/path_tracker.hpp"

using namespace ar_lane_follower;
namespace apt = ar_path_tracker;

namespace
{
const YAML::Node kParams =
  YAML::LoadFile(std::string(TEST_DIR) + "/../config/lane_follower.yaml")["/**"]["ros__parameters"];

FollowerConfig lane_cfg()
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

// ar_cones/config/cones.yaml 실차 값
apt::TrackerConfig cones_cfg()
{
  apt::TrackerConfig c;
  c.speed = 0.8;
  c.lookahead = 0.4;
  c.k_gain = 1.0;
  c.steer_scale = 1.6;
  return c;
}

const double kDt = 0.05;

std::vector<Point2> curve(double a)   // y = a·x², 차 기준 (a < 0 이면 우회전)
{
  std::vector<Point2> pts;
  for (double x = 0.2; x <= 1.6; x += 0.05) {pts.push_back({x, a * x * x});}
  return pts;
}

PlanInput lane_plan(const std::vector<Point2> & pts, double conf = 1.0)
{
  PlanInput in;
  in.pts = pts;
  in.profile = PlanInput::kLane;
  in.conf = conf;
  return in;
}

PlanInput mission_plan(const std::vector<Point2> & pts, const std::string & name = "cones", uint8_t id = 8)
{
  PlanInput in;
  in.pts = pts;
  in.profile = PlanInput::kMission;
  in.profile_name = name;
  in.mission_id = id;
  in.conf = 1.0;
  return in;
}

// 자전거 모형으로 차를 움직인다 (조향각 → 곡률은 배율을 되돌려서)
void drive(Pose2D & pose, double v, double steer, double steer_scale, double wheelbase, double dt)
{
  const double k = std::tan(steer / steer_scale) / wheelbase;
  pose.yaw += v * k * dt;
  pose.x += v * std::cos(pose.yaw) * dt;
  pose.y += v * std::sin(pose.yaw) * dt;
}

ControlMux make_mux()
{
  return ControlMux(lane_cfg(), {{"cones", cones_cfg()}}, MuxConfig{});
}
}  // namespace

// 차선 경로: 기존 PurePursuit 와 틱마다 같은 속도·조향·모드 (차선 주행이 바뀌지 않음)
TEST(ControlMux, LaneMatchesPurePursuitExactly)
{
  const FollowerConfig cfg = lane_cfg();
  PurePursuit pp(cfg);
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  for (int i = 0; i < 120; ++i, t += kDt) {
    if (i % 2 == 0 && i < 100) {   // 영상은 10 Hz, 마지막엔 끊겨서 HOLD·LOST 까지
      const auto pts = curve(i < 50 ? -0.3 : 0.05);
      pp.update_path(pts, 0.9, pose, t);
      mux.on_plan(lane_plan(pts, 0.9), pose, t);
    }
    const Command c = pp.step(t, pose, kDt, 0.01 * i);
    const MuxOutput o = mux.step(t, pose, kDt, 0.01 * i);
    const double steer = steering_angle(c.speed, c.omega, cfg);
    ASSERT_DOUBLE_EQ(o.speed, c.speed) << "tick " << i;
    ASSERT_DOUBLE_EQ(o.steering_angle, steer) << "tick " << i;
    ASSERT_EQ(o.cmd.mode, c.mode) << "tick " << i;
    ASSERT_FALSE(o.mission);
    drive(pose, c.speed, steer, cfg.steer_scale, cfg.wheelbase, kDt);
  }
}

// 미션 경로: 그 프로파일 값으로 PathTracker 단독과 같은 출력 (라바콘 실차 값 그대로)
TEST(ControlMux, MissionMatchesPathTrackerExactly)
{
  const apt::TrackerConfig cfg = cones_cfg();
  apt::PathTracker tr(cfg);
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  for (int i = 0; i < 80; ++i, t += kDt) {
    const auto pts = curve(i < 40 ? 0.4 : -0.4);
    std::vector<apt::Point2> tp;
    for (const auto & p : pts) {tp.push_back({p.x, p.y});}
    tr.set_path(tp, apt::Pose2D{pose.x, pose.y, pose.yaw}, t, {false, false, 0.0});
    mux.on_plan(mission_plan(pts), pose, t);
    const apt::TrackerOutput a = tr.step(t, apt::Pose2D{pose.x, pose.y, pose.yaw}, kDt);
    const MuxOutput o = mux.step(t, pose, kDt, std::nullopt);
    ASSERT_DOUBLE_EQ(o.speed, a.speed) << "tick " << i;
    ASSERT_DOUBLE_EQ(o.steering_angle, a.steering_angle) << "tick " << i;
    ASSERT_TRUE(o.mission);
    drive(pose, a.speed, a.steering_angle, cfg.steer_scale, cfg.wheelbase, kDt);
  }
}

// 차선 → 미션으로 바뀌는 첫 틱에 0 부터 다시 가속하지 않는다 (감속은 d_max 안에서만)
TEST(ControlMux, SwitchToMissionContinuesSpeed)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0, v_prev = 0.0;
  for (int i = 0; i < 60; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    v_prev = mux.step(t, pose, kDt, std::nullopt).speed;
  }
  ASSERT_GT(v_prev, 0.7);
  mux.on_plan(mission_plan(curve(0.0)), pose, t);
  const MuxOutput o = mux.step(t, pose, kDt, std::nullopt);
  EXPECT_TRUE(o.mission);
  EXPECT_GE(o.speed, v_prev - cones_cfg().d_max * kDt - 1e-9);
}

// 차선에서 코너 래치가 걸린 채 미션 경로로 바뀌어도 래치 회전(CORNER)이 나오지 않고, 차선으로 돌아오면 래치가 풀려 있다
TEST(ControlMux, NoCornerLatchCarriesAcrossSwitch)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  for (int i = 0; i < 20; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(-1.0)), pose, t);
    mux.step(t, pose, kDt, std::nullopt);
  }
  ASSERT_TRUE(mux.lane().latched());
  MuxOutput o;
  for (int i = 0; i < 40; ++i, t += kDt) {
    mux.on_plan(mission_plan(curve(0.0)), pose, t);
    o = mux.step(t, pose, kDt, std::nullopt);
    ASSERT_NE(o.cmd.mode, Mode::kCorner) << "tick " << i;
  }
  EXPECT_LT(std::abs(o.steering_angle), 0.05);   // 직선 미션 경로라 곧게
  mux.on_plan(lane_plan(curve(0.0)), pose, t);
  o = mux.step(t, pose, kDt, std::nullopt);
  EXPECT_FALSE(mux.lane().latched());
  EXPECT_FALSE(o.cmd.latched);
}

// stop: d_max 안에서 0 까지 줄이고 유지. 신호가 flag_timeout 넘게 안 오면 풀려 다시 달린다
TEST(ControlMux, StopFlagStopsAndExpires)
{
  const FollowerConfig cfg = lane_cfg();
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0, v_prev = 0.0;
  for (int i = 0; i < 60; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    v_prev = mux.step(t, pose, kDt, std::nullopt).speed;
  }
  for (int i = 0; i < 40; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    mux.set_stop(true, t);
    const MuxOutput o = mux.step(t, pose, kDt, std::nullopt);
    ASSERT_GE(o.speed, v_prev - cfg.d_max * kDt - 1e-9) << "tick " << i;
    ASSERT_LE(o.speed, v_prev + 1e-9);
    EXPECT_TRUE(o.stop);
    v_prev = o.speed;
  }
  EXPECT_DOUBLE_EQ(v_prev, 0.0);
  MuxOutput o;
  for (int i = 0; i < 20; ++i, t += kDt) {   // 1 s 동안 stop 을 안 보냄 (timeout 0.3 s)
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    o = mux.step(t, pose, kDt, std::nullopt);
  }
  EXPECT_FALSE(o.stop);
  EXPECT_GT(o.speed, 0.3);
}

// slow: 0.2 m/s 상한
TEST(ControlMux, SlowFlagCapsSpeed)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  MuxOutput o;
  for (int i = 0; i < 80; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    mux.set_slow(true, t);
    o = mux.step(t, pose, kDt, std::nullopt);
    ASSERT_LE(o.speed, MuxConfig{}.slow_speed + 1e-9) << "tick " << i;
  }
  EXPECT_TRUE(o.slow);
  EXPECT_NEAR(o.speed, MuxConfig{}.slow_speed, 1e-9);
}

// 미션 번호가 바뀌면 앞 미션이 걸어 둔 stop 을 지운다
TEST(ControlMux, MissionChangeClearsFlags)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  mux.on_mission(3, t);
  mux.on_plan(lane_plan(curve(0.0)), pose, t);
  mux.set_stop(true, t);
  EXPECT_TRUE(mux.step(t, pose, kDt, std::nullopt).stop);
  mux.on_mission(0, t);
  t += kDt;
  mux.on_plan(lane_plan(curve(0.0)), pose, t);
  const MuxOutput o = mux.step(t, pose, kDt, std::nullopt);
  EXPECT_FALSE(o.stop);
  EXPECT_GT(o.speed, 0.0);
}

// 설정에 없는 프로파일의 미션 경로는 버리고 (따라가지 않음) 개수를 센다
TEST(ControlMux, UnknownProfileIgnored)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  mux.on_plan(lane_plan(curve(0.0)), pose, 0.0);
  mux.on_plan(mission_plan(curve(0.5), "nope"), pose, 0.0);
  const MuxOutput o = mux.step(0.0, pose, kDt, std::nullopt);
  EXPECT_FALSE(o.mission);
  EXPECT_EQ(mux.unknown_profiles(), 1u);
}

// slow 가 풀리면 (예전 cmd_switch 상한이 사라질 때처럼) 그 틱부터 차선 추종 출력을 그대로 낸다.
// 상한이 없을 때 출력단이 속도를 따로 붙잡고 있으면 차선 주행이 "그대로"가 아니게 된다 (리뷰 Important 1)
TEST(ControlMux, SlowReleaseReturnsToLaneOutputImmediately)
{
  const FollowerConfig cfg = lane_cfg();
  PurePursuit pp(cfg);
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  for (int i = 0; i < 100; ++i, t += kDt) {
    const auto pts = curve(0.0);
    pp.update_path(pts, 1.0, pose, t);
    mux.on_plan(lane_plan(pts), pose, t);
    if (i < 60) {mux.set_slow(true, t);}   // 60 틱 서행, 그 뒤 안 보냄 (timeout 0.3 s = 6 틱)
    const Command c = pp.step(t, pose, kDt, std::nullopt);
    const MuxOutput o = mux.step(t, pose, kDt, std::nullopt);
    if (!o.slow) {ASSERT_DOUBLE_EQ(o.speed, c.speed) << "tick " << i;}
  }
}

// 실행 중 slow_speed 를 바꾸면 다음 틱부터 새 상한 (ros2 param set slow_speed)
TEST(ControlMux, SlowSpeedChangeTakesEffectWhileRunning)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  for (int i = 0; i < 40; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    mux.set_slow(true, t);
    mux.step(t, pose, kDt, std::nullopt);
  }
  MuxConfig c = mux.config();
  c.slow_speed = 0.1;
  mux.set_config(c);
  MuxOutput o;
  for (int i = 0; i < 20; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    mux.set_slow(true, t);
    o = mux.step(t, pose, kDt, std::nullopt);
  }
  EXPECT_TRUE(o.slow);
  EXPECT_NEAR(o.speed, 0.1, 1e-9);
}

// 실행 중 flag_timeout 을 늘리면 그만큼 오래 stop 이 유지된다
TEST(ControlMux, FlagTimeoutChangeTakesEffect)
{
  ControlMux mux = make_mux();
  MuxConfig c = mux.config();
  c.flag_timeout = 1.0;
  mux.set_config(c);
  Pose2D pose;
  mux.on_plan(lane_plan(curve(0.0)), pose, 0.0);
  mux.set_stop(true, 0.0);
  EXPECT_TRUE(mux.step(0.6, pose, kDt, std::nullopt).stop);   // 기본 0.3 s 였으면 풀렸을 시각
  EXPECT_FALSE(mux.step(1.1, pose, kDt, std::nullopt).stop);
}

// 실행 중 미션 프로파일 값을 바꾸면 그 추종기가 새 값으로 따라간다 (profiles.cones.speed)
TEST(ControlMux, ProfileConfigChangeTakesEffect)
{
  ControlMux mux = make_mux();
  ASSERT_NE(mux.profile_config("cones"), nullptr);
  EXPECT_DOUBLE_EQ(mux.profile_config("cones")->speed, cones_cfg().speed);
  apt::TrackerConfig c = *mux.profile_config("cones");
  c.speed = 0.3;
  ASSERT_TRUE(mux.set_profile_config("cones", c));
  EXPECT_DOUBLE_EQ(mux.profile_config("cones")->speed, 0.3);
  Pose2D pose;
  double t = 0.0;
  MuxOutput o;
  for (int i = 0; i < 60; ++i, t += kDt) {
    mux.on_plan(mission_plan(curve(0.0)), pose, t);
    o = mux.step(t, pose, kDt, std::nullopt);
  }
  EXPECT_TRUE(o.mission);
  EXPECT_NEAR(o.speed, 0.3, 1e-9);
}

// 설정에 없는 프로파일은 값을 바꿀 수 없다
TEST(ControlMux, UnknownProfileConfigNotSet)
{
  ControlMux mux = make_mux();
  EXPECT_EQ(mux.profile_config("nope"), nullptr);
  EXPECT_FALSE(mux.set_profile_config("nope", apt::TrackerConfig{}));
}

// mission(): 지금 따라가는 경로가 미션 경로인지 (상태 표시용). 정지 중에도 마지막으로 받은 경로 기준
TEST(ControlMux, MissionFlagFollowsLatestPlan)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  EXPECT_FALSE(mux.mission());
  mux.on_plan(mission_plan(curve(0.0)), pose, 0.0);
  EXPECT_TRUE(mux.mission());
  mux.on_plan(lane_plan(curve(0.0)), pose, 0.1);
  EXPECT_FALSE(mux.mission());
  mux.on_plan(mission_plan(curve(0.0), "nope"), pose, 0.2);   // 모르는 프로파일은 버리므로 차선 그대로
  EXPECT_FALSE(mux.mission());
}

// 미션 매니저가 죽어 MissionState 가 state_timeout 넘게 안 오면 매 틱 0 (cmd_switch 은퇴 뒤에도 남는 감시, 이슈 #19 4번)
TEST(ControlMux, MissionStateLossStops)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  MuxOutput o;
  for (int i = 0; i < 60; ++i, t += kDt) {
    mux.on_mission(0, t);
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    o = mux.step(t, pose, kDt, std::nullopt);
  }
  ASSERT_GT(o.speed, 0.5);
  ASSERT_FALSE(o.state_lost);
  const double t_last = t - kDt;   // 마지막 MissionState
  for (int i = 0; i < 40; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);   // 경로는 계속 온다 (차선 인식은 살아 있음)
    o = mux.step(t, pose, kDt, std::nullopt);
    const double gap = t - t_last;   // 시각을 0.05 씩 더해 경계(0.3 s)는 부동소수 오차로 어느 쪽도 될 수 있다
    if (gap < MuxConfig{}.state_timeout - 1e-6) {
      ASSERT_FALSE(o.state_lost) << "tick " << i;
      ASSERT_GT(o.speed, 0.5) << "tick " << i;
    } else if (gap > MuxConfig{}.state_timeout + 1e-6) {
      ASSERT_TRUE(o.state_lost) << "tick " << i;
      ASSERT_DOUBLE_EQ(o.speed, 0.0) << "tick " << i;
      ASSERT_DOUBLE_EQ(o.steering_angle, 0.0) << "tick " << i;
      ASSERT_EQ(o.cmd.mode, Mode::kStop) << "tick " << i;
    }
  }
}

// 서행 구간에서 매니저가 죽어도 0.2 m/s 를 넘는 틱이 없다 (서행이 풀리기 전에 먼저 선다)
TEST(ControlMux, MissionStateLossInSlowZoneNeverExceedsSlowSpeed)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  for (int i = 0; i < 80; ++i, t += kDt) {
    mux.on_mission(5, t);
    mux.set_slow(true, t + 0.01);   // slow_zone 은 MissionState 를 받고 나서 보낸다
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    ASSERT_LE(mux.step(t, pose, kDt, std::nullopt).speed, MuxConfig{}.slow_speed + 1e-9);
  }
  MuxOutput o;
  for (int i = 0; i < 40; ++i, t += kDt) {   // 매니저도 slow_zone 도 끊김
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    o = mux.step(t, pose, kDt, std::nullopt);
    ASSERT_LE(o.speed, MuxConfig{}.slow_speed + 1e-9) << "tick " << i;
  }
  EXPECT_TRUE(o.state_lost);
  EXPECT_DOUBLE_EQ(o.speed, 0.0);
}

// MissionState 가 다시 오면 0 부터 다시 가속한다 (끊기기 전 속도로 튀지 않음)
TEST(ControlMux, MissionStateReturnRestartsFromZero)
{
  const FollowerConfig cfg = lane_cfg();
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  for (int i = 0; i < 60; ++i, t += kDt) {
    mux.on_mission(0, t);
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    mux.step(t, pose, kDt, std::nullopt);
  }
  for (int i = 0; i < 20; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    mux.step(t, pose, kDt, std::nullopt);
  }
  mux.on_mission(0, t);
  mux.on_plan(lane_plan(curve(0.0)), pose, t);
  const MuxOutput o = mux.step(t, pose, kDt, std::nullopt);
  EXPECT_FALSE(o.state_lost);
  EXPECT_LE(o.speed, cfg.a_max * kDt + 1e-9);
}

// MissionState 를 한 번도 안 받았으면 감시하지 않는다 (MissionState 없이 ControlMux 만 쓰는 시험)
TEST(ControlMux, NoStateWatchBeforeFirstMissionState)
{
  ControlMux mux = make_mux();
  Pose2D pose;
  double t = 0.0;
  MuxOutput o;
  for (int i = 0; i < 60; ++i, t += kDt) {
    mux.on_plan(lane_plan(curve(0.0)), pose, t);
    o = mux.step(t, pose, kDt, std::nullopt);
  }
  EXPECT_FALSE(o.state_lost);
  EXPECT_GT(o.speed, 0.5);
}
