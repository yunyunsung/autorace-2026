// 보행자 정지선 → 3차선 진입 코너 odom 회전 (odom_turn.hpp) 시험.
// 폐루프: 실제 PurePursuit(odom 회전 곡률) + 조향 지연·배율이 다른 자전거 모델로, bag 12개(11-19 13시 9개 + 11-18 18시
// 3개) 평균 궤적(돈 각·옆 이동)과 같은지, 진입·원호 중 왼쪽 조향이 없는지 본다.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <deque>
#include <string>
#include <vector>

#include "ar_lane_follower/odom_turn.hpp"
#include "ar_lane_follower/pure_pursuit.hpp"

using namespace ar_lane_follower;

namespace
{
const YAML::Node kParams =
  YAML::LoadFile(std::string(TEST_DIR) + "/../config/lane_follower.yaml")["/**"]["ros__parameters"];
constexpr double kDeg = M_PI / 180.0;

OdomTurnConfig yaml_turn()
{
  const auto v = kParams["ped_corner"].as<std::vector<double>>();
  return {v.at(0), v.at(1), v.at(2) * kDeg, kParams["corner_assist_give_up"].as<double>(), v.at(3) * kDeg};
}

FollowerConfig yaml_follower()
{
  const YAML::Node & p = kParams;
  FollowerConfig c;
  c.v_max = p["v_max"].as<double>();
  c.k_gain = p["k_gain"].as<double>();
  c.steer_scale = p["steer_scale"].as<double>();
  c.lookahead = p["lookahead"].as<double>();
  c.Ld_min = p["Ld_min"].as<double>();
  c.Ld_max = p["Ld_max"].as<double>();
  c.a_max = p["a_max"].as<double>();
  c.d_max = p["d_max"].as<double>();
  c.k_max = p["k_max"].as<double>();
  c.dk_max = p["dk_max"].as<double>();
  c.wheelbase = p["wheelbase"].as<double>();
  c.steer_max = p["steer_max"].as<double>();
  c.curve_speed = p["curve_speed"].as<double>();
  return c;
}

// 3차선(미션 7) 앞 속도 상한 (next_mission_speed)
double speed_cap7()
{
  const auto v = kParams["next_mission_speed"].as<std::vector<double>>();
  for (size_t i = 0; i + 1 < v.size(); i += 2) {if (v[i] == 7.0) {return v[i + 1];}}
  return 0.0;
}
}  // namespace

TEST(OdomTurn, ReferenceEntryThenArcThenHold)
{
  OdomTurn t({1.0, 0.5, 90.0 * kDeg, 2.0, 20.0 * kDeg});
  EXPECT_DOUBLE_EQ(t.reference(0.0), 0.0);
  EXPECT_NEAR(t.reference(0.5), 5.0 * kDeg, 1e-12);          // 20° × (0.5)²
  EXPECT_NEAR(t.reference(1.0), 20.0 * kDeg, 1e-12);
  EXPECT_NEAR(t.reference(1.25), 20.0 * kDeg + 0.5, 1e-12);  // + 0.25 m / 0.5 m
  EXPECT_NEAR(t.reference(5.0), 90.0 * kDeg, 1e-12);
  EXPECT_NEAR(t.curvature(0.5), 2.0 * 20.0 * kDeg * 0.5, 1e-12);   // 진입: 곡률이 거리에 비례
  EXPECT_NEAR(t.curvature(1.1), 2.0, 1e-12);
  EXPECT_DOUBLE_EQ(t.curvature(t.arc_end() + 0.01), 0.0);
}

TEST(OdomTurn, CommandFollowsReferenceAndCorrectsHeading)
{
  OdomTurn t({1.0, 0.5, 90.0 * kDeg, 2.0, 0.0});
  t.start(10.0, 0.3);                                         // 출발 누적 거리 10 m, 정지 방향 0.3 rad
  EXPECT_NEAR(*t.update(10.5, 0.3, 0.0), 0.0, 1e-12);        // 진입 각 0: 직진 구간, 방향 맞음
  EXPECT_LT(*t.update(10.5, 0.4, 0.0), 0.0);                  // 왼쪽으로 틀어짐 → 오른쪽으로 되돌림
  const double ref = t.reference(1.25);
  EXPECT_NEAR(*t.update(11.25, 0.3 - ref, 0.0), -2.0, 1e-12);   // 원호 위, 방향 맞음 → −1/R
  EXPECT_LT(*t.update(11.25, 0.3 - ref + 0.1, 0.0), -2.0);      // 덜 돌았음 → 더 오른쪽
  EXPECT_GT(*t.update(11.25, 0.3 - ref - 0.1, 0.0), -2.0);      // 더 돌았음 → 덜
  EXPECT_NEAR(*t.update(13.0, 0.3 - M_PI / 2.0, 0.0), 0.0, 1e-12);   // 다 돈 뒤 그 방향 유지
  EXPECT_NEAR(*t.update(10.9, 0.3, 0.6), -2.0, 1e-12);       // 0.6 m/s × 0.25 s 앞이 원호면 미리 1/R
}

TEST(OdomTurn, GivesUpAfterArcPlusMargin)
{
  OdomTurn t({1.0, 0.5, 90.0 * kDeg, 2.0, 0.0});
  t.start(0.0, 0.0);
  EXPECT_TRUE(t.update(t.arc_end() + 1.9, -M_PI / 2.0, 0.0).has_value());
  EXPECT_FALSE(t.update(t.arc_end() + 2.1, -M_PI / 2.0, 0.0).has_value());
  EXPECT_FALSE(t.active());
  EXPECT_EQ(t.why(), "거리 초과");
}

TEST(OdomTurn, FollowerIgnoresPathWhileTurning)
{
  PurePursuit pp(yaml_follower());
  pp.set_curve_zone(true);
  pp.set_speed_cap(0.6);
  pp.seed_motion(0.6, 0.0);
  // 정면을 가리키는 경로(고리 폴백 같은)가 와도 odom 회전 곡률을 낸다
  pp.update_path({{0.3, 0.0}, {0.6, 0.0}, {0.9, 0.0}, {1.2, 0.0}}, 0.35, std::nullopt, 0.0);
  pp.set_odom_turn(-2.0);
  Command c;
  for (int i = 0; i < 40; ++i) {c = pp.step(0.05 * i, std::nullopt, 0.05);}
  EXPECT_NEAR(c.omega / c.speed, -2.0, 1e-9);
  EXPECT_DOUBLE_EQ(pp.steer_scale(), 1.0);                    // 배율 없이 그 곡률
  EXPECT_FALSE(c.latched);
  // 경로가 끊겨도(1 s 넘게) 서지 않는다
  for (int i = 40; i < 80; ++i) {c = pp.step(0.05 * i, std::nullopt, 0.05);}
  EXPECT_NEAR(c.speed, 0.6, 1e-9);
}

// 보행자 정지에서 출발 → 3차선 미션이 켜지는 1.62 m 까지. 조향 지연 0.1·0.15·0.2 s (bag 12개 0.07~0.17 s),
// 실제 조향 = 명령 × 0.88·0.94·1.00 (bag 12개 회전 중 0.88~1.00). bag 12개 평균 궤적과 견준다.
TEST(OdomTurn, ClosedLoopMatchesBagTrajectory)
{
  struct Pt {double d, deg, lat;};
  const std::vector<Pt> bag{{0.50, 2.8, -0.009}, {0.80, 8.3, -0.038}, {1.03, 12.5, -0.079}, {1.22, 20.3, -0.131},
    {1.41, 40.3, -0.225}, {1.54, 54.8, -0.321}, {1.62, 62.7, -0.390}};
  const OdomTurnConfig tc = yaml_turn();
  const FollowerConfig fc = yaml_follower();
  const double cap = speed_cap7();
  std::printf("3차선 앞 속도 상한 %.2f m/s\n", cap);
  for (double gain : {0.88, 0.94, 1.0}) {
    for (int delay : {2, 3, 4}) {
      PurePursuit pp(fc);
      pp.set_curve_zone(true);
      pp.set_speed_cap(cap);
      OdomTurn t(tc);
      t.start(0.0, 0.0);
      double y = 0.0, yaw = 0.0, dist = 0.0, v_meas = 0.0, max_left = -1.0, worst_deg = 0.0, worst_lat = 0.0;
      std::deque<double> q(delay, 0.0);
      size_t k = 0;
      for (int i = 0; i < 2000 && k < bag.size(); ++i) {
        pp.set_odom_turn(t.update(dist, yaw, v_meas));
        const Command c = pp.step(0.05 * i, std::nullopt, 0.05);
        FollowerConfig sc = fc;
        sc.steer_scale = pp.steer_scale();
        const double steer = steering_angle(c.speed, c.omega, sc);
        if (dist > 0.3) {max_left = std::max(max_left, steer);}
        q.push_back(steer);
        const double wheel = q.front() * gain;
        q.pop_front();
        const double v = c.speed;
        v_meas = v;
        yaw += v * std::tan(wheel) / fc.wheelbase * 0.05;
        y += v * std::sin(yaw) * 0.05;
        dist += v * 0.05;
        while (k < bag.size() && dist >= bag[k].d) {
          worst_deg = std::max(worst_deg, std::abs(-yaw / kDeg - bag[k].deg));
          worst_lat = std::max(worst_lat, std::abs(y - bag[k].lat));
          ++k;
        }
      }
      SCOPED_TRACE("조향 배율 " + std::to_string(gain) + ", 지연 " + std::to_string(delay * 0.05) + " s");
      EXPECT_LT(worst_deg, 5.0);
      EXPECT_LT(worst_lat, 0.04);
      EXPECT_LT(max_left, 0.0);                   // 진입·원호 중 왼쪽 조향 없음
      std::printf("배율 %.2f 지연 %.2f s: 1.62 m 에서 %.1f°, 옆 %+.3f m | bag 과 최대 차이 %.1f°, %.1f cm\n", gain,
        delay * 0.05, -yaw / kDeg, y, worst_deg, worst_lat * 100);
    }
  }
}
