// 실행 중 ros2 param set 반영 테스트: 바꾼 값이 control 설정에 실제로 들어가고,
// 실행 중 못 바꾸는 값은 성공이라고 답하지 않는다 (이슈 #19 1번)
#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include <rclcpp/parameter.hpp>

#include "ar_lane_follower/control_mux.hpp"
#include "ar_lane_follower/runtime_params.hpp"
#include "ar_path_tracker/path_tracker.hpp"

using namespace ar_lane_follower;
using rclcpp::Parameter;
namespace apt = ar_path_tracker;

namespace
{
ControlMux make_mux()
{
  apt::TrackerConfig cones;
  cones.speed = 0.8;
  cones.k_gain = 1.0;
  return ControlMux(FollowerConfig{}, {{"cones", cones}}, MuxConfig{});
}
}  // namespace

TEST(RuntimeParams, ProfileParamUpdatesThatTracker)
{
  ControlMux mux = make_mux();
  const auto r = apply_runtime_params(mux, {Parameter("profiles.cones.k_gain", 1.5)});
  EXPECT_TRUE(r.successful) << r.reason;
  EXPECT_DOUBLE_EQ(mux.profile_config("cones")->k_gain, 1.5);
  EXPECT_DOUBLE_EQ(mux.profile_config("cones")->speed, 0.8);   // 다른 값은 그대로
}

TEST(RuntimeParams, FlagTimeoutAndSlowSpeedUpdate)
{
  ControlMux mux = make_mux();
  const auto r = apply_runtime_params(mux, {Parameter("flag_timeout", 0.6), Parameter("slow_speed", 0.15)});
  EXPECT_TRUE(r.successful) << r.reason;
  EXPECT_DOUBLE_EQ(mux.config().flag_timeout, 0.6);
  EXPECT_DOUBLE_EQ(mux.config().slow_speed, 0.15);
}

// 원래 되던 차선 값 (double·int) 은 그대로 된다
TEST(RuntimeParams, LaneParamsStillUpdate)
{
  ControlMux mux = make_mux();
  const auto r = apply_runtime_params(mux, {Parameter("k_gain", 3.3), Parameter("on_ticks", 7)});
  EXPECT_TRUE(r.successful) << r.reason;
  EXPECT_DOUBLE_EQ(mux.lane().config().k_gain, 3.3);
  EXPECT_EQ(mux.lane().config().on_ticks, 7);
}

// 토픽·rate 처럼 시작할 때만 읽는 값은 바꿔도 반영이 안 되므로 실패로 돌려준다
TEST(RuntimeParams, StartupOnlyParamRejected)
{
  ControlMux mux = make_mux();
  const auto r = apply_runtime_params(mux, {Parameter("rate", 30.0)});
  EXPECT_FALSE(r.successful);
  EXPECT_NE(r.reason.find("rate"), std::string::npos) << r.reason;
}

// 하나라도 거부되면 같이 보낸 값도 하나도 안 바꾼다 (ros2 param set 은 다 되거나 하나도 안 되거나)
TEST(RuntimeParams, RejectedBatchChangesNothing)
{
  ControlMux mux = make_mux();
  const auto r = apply_runtime_params(mux,
      {Parameter("slow_speed", 0.1), Parameter("profiles.cones.k_gain", 1.5), Parameter("k_gain", 3.3),
        Parameter("rate", 30.0)});
  EXPECT_FALSE(r.successful);
  EXPECT_DOUBLE_EQ(mux.config().slow_speed, MuxConfig{}.slow_speed);
  EXPECT_DOUBLE_EQ(mux.profile_config("cones")->k_gain, 1.0);
  EXPECT_DOUBLE_EQ(mux.lane().config().k_gain, FollowerConfig{}.k_gain);
}

// 출력단 상한이 음수가 되면 후진 명령이 나간다
TEST(RuntimeParams, NegativeSlowSpeedRejected)
{
  ControlMux mux = make_mux();
  EXPECT_FALSE(apply_runtime_params(mux, {Parameter("slow_speed", -0.1)}).successful);
  EXPECT_DOUBLE_EQ(mux.config().slow_speed, MuxConfig{}.slow_speed);
}

TEST(RuntimeParams, NonPositiveFlagTimeoutRejected)
{
  ControlMux mux = make_mux();
  EXPECT_FALSE(apply_runtime_params(mux, {Parameter("flag_timeout", 0.0)}).successful);
  EXPECT_DOUBLE_EQ(mux.config().flag_timeout, MuxConfig{}.flag_timeout);
}

TEST(RuntimeParams, UnknownProfileOrKeyRejected)
{
  ControlMux mux = make_mux();
  EXPECT_FALSE(apply_runtime_params(mux, {Parameter("profiles.nope.k_gain", 1.5)}).successful);
  EXPECT_FALSE(apply_runtime_params(mux, {Parameter("profiles.cones.nope", 1.5)}).successful);
  // 프로파일 목록은 시작할 때 추종기를 만들 때만 쓴다
  EXPECT_FALSE(apply_runtime_params(mux, {Parameter("profiles", std::vector<std::string>{"cones", "x"})}).successful);
}

// rclcpp 가 모든 노드에 두는 use_sim_time 은 막지 않는다
TEST(RuntimeParams, UseSimTimePassesThrough)
{
  ControlMux mux = make_mux();
  EXPECT_TRUE(apply_runtime_params(mux, {Parameter("use_sim_time", true)}).successful);
}

TEST(RuntimeParams, StateTimeoutUpdatesAndRejectsNonPositive)
{
  ControlMux mux = make_mux();
  EXPECT_TRUE(apply_runtime_params(mux, {Parameter("state_timeout", 0.5)}).successful);
  EXPECT_DOUBLE_EQ(mux.config().state_timeout, 0.5);
  EXPECT_FALSE(apply_runtime_params(mux, {Parameter("state_timeout", 0.0)}).successful);
  EXPECT_DOUBLE_EQ(mux.config().state_timeout, 0.5);
}

// v_max·low_speed.* 는 시작할 때 조향 모델을 고르는 값이라 주행 중에는 못 바꾼다 (#28).
// 저속 모델(라바콘 값, 곡선 로직 끔)인 채로 v_max 만 1.1 로 올라가는 일을 막는다
TEST(RuntimeParams, SpeedModelParamsRejected)
{
  ControlMux mux = make_mux();
  for (const char * n : {"v_max", "low_speed.v_upto", "low_speed.lookahead", "low_speed.k_gain", "low_speed.steer_scale"}) {
    const auto r = apply_runtime_params(mux, {Parameter(n, 1.1)});
    EXPECT_FALSE(r.successful) << n;
    EXPECT_NE(r.reason.find(n), std::string::npos) << r.reason;
  }
  EXPECT_DOUBLE_EQ(mux.lane().config().v_max, FollowerConfig{}.v_max);
}
