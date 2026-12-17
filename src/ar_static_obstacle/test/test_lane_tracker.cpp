// lane_tracker 테스트: DA·LL 평행선 맞춤으로 시작·보정, 차선 넘어갈 때 차선 번호, 오도메트리만
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <string>
#include <vector>

#include "ar_static_obstacle/lane_tracker.hpp"

using namespace ar_static_obstacle;   // NOLINT

namespace
{
YAML::Node params()
{
  return YAML::LoadFile(std::string(TEST_DIR) + "/../config/static_obstacle.yaml")["/**"]["ros__parameters"];
}

TrackerConfig tracker_cfg()
{
  const auto p = params();
  return {p["lane_width"].as<double>(), p["lane_count"].as<int>(), p["track_x_ref"].as<double>()};
}

double y_at(const Line & l, double x) {return l.slope * x + l.offset;}

// 실제 도로: 가운데 차선 중심선이 월드 점 (0, c0) 을 지나고 방향 th. 실제 차 자세 car 에서 카메라가 보는 점 (base_link).
// LL = 차선 선 4개 (가운데 차선 중심에서 ±W/2, ±3W/2), DA = 차가 있는 차선 중심. x 0.6~1.3, 옆은 ±0.6 안만
struct Road
{
  double th = 0.0, c0 = 0.0, w = 0.52;

  double dist(double wx, double wy) const {return -std::sin(th) * wx + std::cos(th) * (wy - c0);}

  LanePoints see(const Pose2 & car, bool ll = true, bool da = true) const
  {
    LanePoints lp;
    const double rel = th - car.yaw, cr = std::cos(rel);
    const double d_car = dist(car.x, car.y);
    const double my_lane_d = std::round(d_car / w) * w;
    std::vector<double> ds;
    if (ll) {ds = {-1.5 * w, -0.5 * w, 0.5 * w, 1.5 * w};}
    for (double x = 0.6; x <= 1.3 + 1e-9; x += 0.05) {
      const double wx = car.x + std::cos(car.yaw) * x, wy = car.y + std::sin(car.yaw) * x;
      const double a = dist(wx, wy);   // base (x, 0) 의 d. base y 가 1 늘면 d 는 cos(rel) 늘어남
      for (double d : ds) {
        const double y = (d - a) / cr;
        if (std::abs(y) <= 0.6) {lp.lines.push_back({x, y});}
      }
      if (da) {lp.centers.push_back({x, (my_lane_d - a) / cr});}
    }
    return lp;
  }
};
}  // namespace

TEST(LaneTracker, NeedsCameraToStart)
{
  LaneTracker t(tracker_cfg());
  t.reset(1);
  EXPECT_FALSE(t.update({0, 0, 0}, {}));
  EXPECT_FALSE(t.initialized());
}

TEST(LaneTracker, InitPlacesNeighborLanes)
{
  const TrackerConfig c = tracker_cfg();
  LaneTracker t(c);
  t.reset(1);
  Road road;
  road.c0 = 0.02;   // 차가 가운데 차선 중심에서 2cm 오른쪽
  EXPECT_TRUE(t.update({0, 0, 0}, road.see({0, 0, 0})));
  EXPECT_EQ(t.current_lane(), 1);
  EXPECT_NEAR(y_at(t.lane_line(1, {0, 0, 0}), 1.0), 0.02, 0.005);
  EXPECT_NEAR(y_at(t.lane_line(0, {0, 0, 0}), 1.0), 0.02 + c.lane_width, 0.005);
  EXPECT_NEAR(y_at(t.lane_line(2, {0, 0, 0}), 1.0), 0.02 - c.lane_width, 0.005);
}

TEST(LaneTracker, InitWithLaneLinesOnly)
{
  // DA 가 없어도 LL 선만으로 시작 (차 정면에 가장 가까운 차선 중심 = start_lane)
  LaneTracker t(tracker_cfg());
  t.reset(1);
  Road road;
  road.c0 = -0.03;
  EXPECT_TRUE(t.update({0, 0, 0}, road.see({0, 0, 0}, true, false)));
  EXPECT_NEAR(y_at(t.lane_line(1, {0, 0, 0}), 0.0), -0.03, 0.005);
}

TEST(LaneTracker, InitWhenCarIsAngledToLane)
{
  // 실차 so_1113_213212: 차를 차선에 30° 비스듬히 놓고 출발. 차 방향 ±45° 에서 찾으므로 방향을 바로 잡는다
  LaneTracker t(tracker_cfg());
  t.reset(1);
  Road road;
  road.th = -30.0 * M_PI / 180.0;
  ASSERT_TRUE(t.update({0, 0, 0}, road.see({0, 0, 0})));
  EXPECT_NEAR(std::atan(t.lane_line(1, {0, 0, 0}).slope), road.th, 0.5 * M_PI / 180.0);
  EXPECT_NEAR(y_at(t.lane_line(1, {0, 0, 0}), 0.0), 0.0, 0.01);
}

TEST(LaneTracker, StartInEdgeLane)
{
  const TrackerConfig c = tracker_cfg();
  LaneTracker t(c);
  t.reset(2);
  Road road;
  road.c0 = c.lane_width;   // 가운데 차선이 차 왼쪽 한 칸
  t.update({0, 0, 0}, road.see({0, 0, 0}));
  EXPECT_EQ(t.current_lane(), 2);
  EXPECT_NEAR(y_at(t.lane_line(1, {0, 0, 0}), 0.0), c.lane_width, 0.005);
}

TEST(LaneTracker, OdometryOnlyFollowsYaw)
{
  // 카메라 없이 차가 0.1 rad 왼쪽으로 돌면 차 기준 차선은 오른쪽으로 기운다
  LaneTracker t(tracker_cfg());
  t.reset(1);
  t.update({0, 0, 0}, Road().see({0, 0, 0}));
  EXPECT_FALSE(t.update({0.0, 0.0, 0.1}, {}));
  EXPECT_NEAR(t.lane_line(1, {0.0, 0.0, 0.1}).slope, std::tan(-0.1), 1e-3);
}

TEST(LaneTracker, CameraPullsOutOdometryDrift)
{
  // 오도메트리가 옆으로 5cm 틀렸어도(실제로는 안 감) 카메라를 계속 받으면 그쪽으로 수렴
  LaneTracker t(tracker_cfg());
  t.reset(1);
  const Road road;
  t.update({0, 0, 0}, road.see({0, 0, 0}));
  Pose2 truth{0, 0, 0}, odom{0, 0, 0};
  for (int k = 0; k < 40; ++k) {
    truth.x += 0.02;
    odom = {truth.x, 0.05, 0.0};
    EXPECT_TRUE(t.update(odom, road.see(truth)));
  }
  EXPECT_NEAR(y_at(t.lane_line(1, odom), 0.0), 0.0, 0.005);
}

TEST(LaneTracker, GradualDriftIsCorrected)
{
  // 바퀴 기록 오차는 조금씩 쌓인다: 옆으로 매 장 1 cm 씩 20 cm 까지 밀려도 매 장 고쳐져 차선을 놓치지 않는다
  // (한 번에 15 cm 넘게 튀는 측정은 차선이 애매해 안 쓴다: HalfLaneAmbiguousMeasurementsDoNotFlipLane)
  LaneTracker t(tracker_cfg());
  t.reset(1);
  const Road road;
  t.update({0, 0, 0}, road.see({0, 0, 0}));
  Pose2 truth{0, 0, 0}, odom{0, 0, 0};
  for (int k = 0; k < 60; ++k) {
    truth.x += 0.02;
    odom = {truth.x, std::min(0.20, 0.01 * k), 0.0};
    t.update(odom, road.see(truth));
  }
  EXPECT_EQ(t.current_lane(), 1);
  EXPECT_NEAR(y_at(t.lane_line(1, odom), 0.0), 0.0, 0.01);
}

TEST(LaneTracker, RecoversDirectionAfterLosingIt)
{
  // 실차 so_1113_214407: 크게 돈 뒤 추적 방향이 틀어지자 그 근처(±30°)만 찾아 30 초 못 맞췄다.
  // 오도메트리 요가 40° 틀어져도 차 방향 ±45° 에서 다시 찾아 차선 방향을 되찾는다
  LaneTracker t(tracker_cfg());
  t.reset(1);
  const Road road;
  t.update({0, 0, 0}, road.see({0, 0, 0}));
  const double jump = 40.0 * M_PI / 180.0;
  Pose2 truth{0, 0, 0}, odom{0, 0, jump};
  for (int k = 0; k < 80; ++k) {
    truth.x += 0.02;
    odom = {std::cos(jump) * truth.x, std::sin(jump) * truth.x, jump};   // 오도메트리는 40° 돌아간 방향으로 간다고 봄
    t.update(odom, road.see(truth));
  }
  EXPECT_TRUE(t.last_fit().ok);
  EXPECT_NEAR(std::atan(t.lane_line(1, odom).slope), 0.0, 1.0 * M_PI / 180.0);   // 실제 차는 차선과 나란함
}

TEST(LaneTracker, CameraAfterCrossingSwitchesLane)
{
  // 왼쪽 차선으로 옮겨 가면 (오도메트리·카메라 모두) 차선 번호가 0 으로
  const TrackerConfig c = tracker_cfg();
  LaneTracker t(c);
  t.reset(1);
  const Road road;
  t.update({0, 0, 0}, road.see({0, 0, 0}));
  Pose2 car{0, 0, 0};
  for (int k = 1; k <= 20; ++k) {
    car = {0.05 * k, c.lane_width * k / 20.0, 0.0};
    t.update(car, road.see(car));
  }
  EXPECT_EQ(t.current_lane(), 0);
  EXPECT_NEAR(y_at(t.lane_line(0, car), 0.0), 0.0, 0.01);
}

TEST(LaneTracker, OdometryAloneSwitchesLaneAfterCrossing)
{
  // 카메라 없이 오도메트리로만 왼쪽 차선 중심까지 가면 차선 번호가 0 으로 (카메라 애매해도 넘어간 걸 알아야 함)
  const TrackerConfig c = tracker_cfg();
  LaneTracker t(c);
  t.reset(1);
  t.update({0, 0, 0}, Road().see({0, 0, 0}));
  t.update({0.5, c.lane_width / 2.0 + 0.01, 0.0}, {});   // 경계 바로 넘음: 히스테리시스 안이라 그대로
  EXPECT_EQ(t.current_lane(), 1);
  t.update({1.0, c.lane_width * 0.8, 0.0}, {});
  EXPECT_EQ(t.current_lane(), 0);
}

TEST(LaneTracker, WrongFirstFrameIsCorrectedQuickly)
{
  // 실차 so_1113_230258: 켜진 첫 장이 엉뚱한 방향(25°)에 맞았다. 다음 장들부터 맞으면 몇 장 안에 고쳐져야 한다
  LaneTracker t(tracker_cfg());
  t.reset(1);
  Road wrong;
  wrong.th = 25.0 * M_PI / 180.0;
  ASSERT_TRUE(t.update({0, 0, 0}, wrong.see({0, 0, 0})));
  EXPECT_FALSE(t.confident());   // 첫 장만으로는 확신하지 않는다
  const Road road;               // 실제 차선은 차와 나란함
  Pose2 car{0, 0, 0};
  int frames = 0;
  while (!t.confident() && frames < 20) {
    car.x += 0.01;   // 서 있다 막 출발 (10 Hz · 0.1 m/s)
    t.update(car, road.see(car, true, true));
    ++frames;
  }
  EXPECT_TRUE(t.confident());
  EXPECT_LE(frames, 8);   // 약 0.8 초 안
  EXPECT_NEAR(std::atan(t.lane_line(1, car).slope), 0.0, 1.0 * M_PI / 180.0);
}

TEST(LaneTracker, SingleOutlierFrameIsIgnored)
{
  // 자리 잡은 뒤 한 장만 엉뚱하게 맞으면 버린다 (방향이 튀지 않게)
  LaneTracker t(tracker_cfg());
  t.reset(1);
  const Road road;
  Pose2 car{0, 0, 0};
  for (int k = 0; k < 30; ++k) {
    car.x += 0.03;
    t.update(car, road.see(car));
  }
  ASSERT_TRUE(t.confident());
  Road wrong;
  wrong.th = 20.0 * M_PI / 180.0;
  car.x += 0.03;
  LaneTracker copy = t;
  copy.update(car, wrong.see(car));
  EXPECT_NEAR(std::atan(copy.lane_line(1, car).slope), 0.0, 1.0 * M_PI / 180.0);
}

TEST(LaneTracker, HalfLaneAmbiguousMeasurementsDoNotFlipLane)
{
  // 실차 so_1114_160937: 비스듬히 돌 때 측정이 반 차선(0.26)만큼 어긋난 채 여러 장 이어지자 그 값으로 다시 잡아 차선 번호가 뒤집혔다.
  // 반 칸 가까이 다른 옆 거리는 쓰지 않으므로 차선 번호·옆 위치가 그대로여야 한다
  const TrackerConfig c = tracker_cfg();
  LaneTracker t(c);
  t.reset(1);
  const Road road;
  Pose2 car{0, 0, 0};
  for (int k = 0; k < 20; ++k) {
    car.x += 0.03;
    t.update(car, road.see(car));
  }
  ASSERT_EQ(t.current_lane(), 1);
  Road shifted;
  shifted.c0 = 0.24;   // 반 칸 가까이 밀린 측정
  for (int k = 0; k < 10; ++k) {
    car.x += 0.03;
    t.update(car, shifted.see(car));
  }
  EXPECT_EQ(t.current_lane(), 1);
  EXPECT_NEAR(y_at(t.lane_line(1, car), 0.0), 0.0, 0.02);
}
