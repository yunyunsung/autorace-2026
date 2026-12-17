// obstacle_lanes 테스트: ROI, 클러스터, 차선 중심 보간, 차선 할당 (내 차 통로 기준), 빈 거리
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <string>
#include <vector>

#include "ar_static_obstacle/obstacle_lanes.hpp"

using ar_static_obstacle::analyze;
using ar_static_obstacle::center_at;
using ar_static_obstacle::cluster_points;
using ar_static_obstacle::Obstacle;
using ar_static_obstacle::PerceptionConfig;
using ar_static_obstacle::Point2;
using ar_static_obstacle::roi_filter;

namespace
{
PerceptionConfig load_yaml()
{
  const YAML::Node p =
    YAML::LoadFile(std::string(TEST_DIR) + "/../config/static_obstacle.yaml")["/**"]["ros__parameters"];
  return {p["x_max"].as<double>(), p["edge_margin"].as<double>(), p["cluster_dist"].as<double>(),
    p["min_pts"].as<int>(), p["lane_width"].as<double>(), p["ego_half_width"].as<double>(),
    p["side_clearance"].as<double>(), p["lane_count"].as<int>()};
}

// 라이다가 보는 LIMO 앞면: x 에 y0~y1 을 2.5cm 간격 점으로 (2m 에서 라이다 각 간격 ≈ 3cm)
std::vector<Point2> wall(double x, double y0, double y1, double step = 0.025)
{
  std::vector<Point2> out;
  for (double y = y0; y <= y1 + 1e-9; y += step) {
    out.push_back({x, y});
  }
  return out;
}

const std::vector<Point2> kStraight{{0.3, 0.0}, {1.3, 0.0}};   // 차선 가운데를 똑바로 가는 경로
}  // namespace

TEST(ObstacleLanes, ConfigLoads)
{
  const PerceptionConfig c = load_yaml();
  EXPECT_EQ(c.lane_count, 3);
  EXPECT_GT(c.lane_width, 0.4);
  EXPECT_GT(c.cluster_dist, 0.0);
}

TEST(ObstacleLanes, CenterInterpolatesAndExtends)
{
  const std::vector<Point2> c{{0.5, 0.0}, {1.0, 0.1}, {1.5, 0.1}};
  EXPECT_NEAR(center_at(c, 0.75), 0.05, 1e-9);   // 안: 보간
  EXPECT_NEAR(center_at(c, 2.0), 0.1, 1e-9);     // 뒤: 마지막 구간 기울기 0 으로 연장
  EXPECT_NEAR(center_at(c, 0.0), -0.1, 1e-9);    // 앞: 첫 구간 기울기로 연장
  EXPECT_DOUBLE_EQ(center_at({}, 1.0), 0.0);     // 경로 없음: 차 정면
}

TEST(ObstacleLanes, RoiDropsBehindFarAndOutsideBand)
{
  const PerceptionConfig c = load_yaml();
  const double edge = 1.5 * c.lane_width + c.edge_margin;   // 가운데 차선이면 바깥 경계 + 여유
  const auto kept = roi_filter({{-0.1, 0.0}, {1.0, 0.0}, {c.x_max + 0.1, 0.0}, {1.0, edge + 0.05}, {1.0, -edge - 0.05}},
    kStraight, 1, c);
  ASSERT_EQ(kept.size(), 1u);
  EXPECT_DOUBLE_EQ(kept[0].x, 1.0);
}

TEST(ObstacleLanes, EdgeLaneEgoStillSeesFarEdgeLane)
{
  // 2026-11-10 실차: 오른쪽 차선에 있을 때 왼쪽 끝 차선(중심 +2·폭) 장애물이 차 기준 ±0.9 범위 밖이라 잘렸다
  const PerceptionConfig c = load_yaml();
  const double far_left = 2.0 * c.lane_width;
  const auto s = analyze(wall(1.6, far_left - 0.1, far_left + 0.1), kStraight, 2, c);
  ASSERT_EQ(s.obstacles.size(), 1u);
  EXPECT_EQ(s.obstacles[0].lanes, std::vector<int>({0}));
  EXPECT_NEAR(s.free_dist[0], 1.6, 1e-9);
}

TEST(ObstacleLanes, ClustersSeparateAndDropNoise)
{
  const PerceptionConfig c = load_yaml();
  std::vector<Point2> pts = wall(1.0, -0.1, 0.1);         // 장애물 1
  const auto b = wall(1.5, 0.4, 0.6);                      // 장애물 2 (멀리, 왼쪽)
  pts.insert(pts.end(), b.begin(), b.end());
  pts.push_back({0.8, -0.7});                              // 외딴 점 하나 (잡음)
  const auto obs = cluster_points(pts, c);
  ASSERT_EQ(obs.size(), 2u);
  EXPECT_NEAR(obs[0].x_min, 1.0, 1e-9);                    // 가까운 순
  EXPECT_NEAR(obs[0].y_min, -0.1, 1e-9);
  EXPECT_NEAR(obs[0].y_max, 0.1, 1e-9);
  EXPECT_NEAR(obs[1].x_min, 1.5, 1e-9);
}

TEST(ObstacleLanes, AssignsLanesRelativeToCurrentLane)
{
  const PerceptionConfig c = load_yaml();   // 폭 0.55, 여유 0.10
  const double w = c.lane_width;
  std::vector<Point2> pts = wall(1.0, -0.05, 0.05);         // 내 차선 가운데
  const auto left = wall(1.4, w - 0.05, w + 0.05);          // 왼쪽 차선 가운데
  pts.insert(pts.end(), left.begin(), left.end());

  const auto mid = analyze(pts, kStraight, 1, c);           // 가운데 차선에 있을 때
  ASSERT_EQ(mid.obstacles.size(), 2u);
  EXPECT_EQ(mid.obstacles[0].lanes, std::vector<int>({1}));
  EXPECT_EQ(mid.obstacles[1].lanes, std::vector<int>({0}));
  EXPECT_NEAR(mid.free_dist[0], 1.4, 1e-9);
  EXPECT_NEAR(mid.free_dist[1], 1.0, 1e-9);
  EXPECT_NEAR(mid.free_dist[2], c.x_max, 1e-9);            // 오른쪽은 비었다

  const auto right = analyze(pts, kStraight, 2, c);         // 오른쪽 차선에 있을 때: 같은 점이 한 칸씩 왼쪽 차선
  EXPECT_EQ(right.obstacles[0].lanes, std::vector<int>({2}));
  EXPECT_EQ(right.obstacles[1].lanes, std::vector<int>({1}));
}

TEST(ObstacleLanes, LimoOnBoundaryBlocksBothLanes)
{
  const PerceptionConfig c = load_yaml();
  const double edge = c.lane_width / 2.0;                   // 가운데·왼쪽 차선 경계
  // 폭 0.22 LIMO 가 경계 한가운데: 두 차선 중앙 어느 쪽으로 지나가도 통로(±(0.11+여유))에 걸린다
  const auto s = analyze(wall(1.0, edge - 0.11, edge + 0.11), kStraight, 1, c);
  ASSERT_EQ(s.obstacles.size(), 1u);
  EXPECT_EQ(s.obstacles[0].lanes, std::vector<int>({0, 1}));
}

TEST(ObstacleLanes, ObstacleJustPastBoundaryDoesNotBlockNeighbor)
{
  // 2026-11-10 실차 배치: 오른쪽 차선 장애물의 왼쪽 끝이 가운데·오른쪽 경계보다 4cm 오른쪽.
  // 가운데 차선 중앙으로 지나가면 옆 간격이 충분하므로 오른쪽 차선만 점유
  const PerceptionConfig c = load_yaml();
  const double edge = -c.lane_width / 2.0;
  const auto s = analyze(wall(1.14, edge - 0.26, edge - 0.04), kStraight, 1, c);
  ASSERT_EQ(s.obstacles.size(), 1u);
  EXPECT_EQ(s.obstacles[0].lanes, std::vector<int>({2}));
  EXPECT_NEAR(s.free_dist[1], c.x_max, 1e-9);
  EXPECT_NEAR(s.free_dist[2], 1.14, 1e-9);
}

TEST(ObstacleLanes, IntrusionIntoCorridorBlocksLane)
{
  // 오른쪽 차선 장애물이 경계를 넘어 가운데 차선 통로 안까지 들어오면 가운데도 점유
  const PerceptionConfig c = load_yaml();
  const double corridor = c.ego_half_width + c.side_clearance;
  const auto s = analyze(wall(1.0, -corridor - 0.25, -corridor + 0.01), kStraight, 1, c);
  ASSERT_EQ(s.obstacles.size(), 1u);
  EXPECT_EQ(s.obstacles[0].lanes, std::vector<int>({1, 2}));
}

TEST(ObstacleLanes, CurvedCenterShiftsLanes)
{
  const PerceptionConfig c = load_yaml();
  // 경로가 1m 에서 왼쪽으로 0.2 치우침: 차 정면 y=0 장애물은 내 차선 중앙에서 오른쪽으로 0.2 → 가운데 통로 끝에 걸림
  const std::vector<Point2> curved{{0.3, 0.0}, {1.0, 0.2}};
  const auto s = analyze(wall(1.0, -0.03, 0.03), curved, 1, c);
  ASSERT_EQ(s.obstacles.size(), 1u);
  EXPECT_EQ(s.obstacles[0].lanes, std::vector<int>({1}));   // 오른쪽 차선 통로는 −0.16 까지라 안 걸림
}

TEST(ObstacleLanes, OutsideOuterLineIsIgnored)
{
  // 감지 범위 = 3차선 바깥선까지 (edge_margin 0). 11-13 실차: 바깥선 2cm 밖에서 차 옆을 따라 걷던 사람이 장애물로 잡혔다
  const PerceptionConfig c = load_yaml();
  const double edge = 1.5 * c.lane_width + c.edge_margin;
  EXPECT_TRUE(analyze(wall(1.0, edge + 0.02, edge + 0.10), kStraight, 1, c).obstacles.empty());
  EXPECT_TRUE(analyze(wall(1.0, -edge - 0.10, -edge - 0.02), kStraight, 1, c).obstacles.empty());
  // 바깥선 안쪽 끝 차선의 LIMO 는 그대로 보인다
  EXPECT_EQ(analyze(wall(1.0, edge - 0.25, edge - 0.03), kStraight, 1, c).obstacles.size(), 1u);
}
