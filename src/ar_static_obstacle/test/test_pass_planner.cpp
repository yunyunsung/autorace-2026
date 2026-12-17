// pass_planner 테스트: 좌표·다항·상자·빈 구간·경로 선택·잠금·정지, 그리고 폐루프 시뮬레이션
// (시작 위치·각도를 바꿔 가며. 미끄러짐 없는 운동학 + 조향 지연·배율·곡률 포화. 실차 검증 아님)
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "ar_path_tracker/path_tracker.hpp"
#include "ar_static_obstacle/island_anchor.hpp"
#include "ar_static_obstacle/obstacle_lanes.hpp"
#include "ar_static_obstacle/pass_planner.hpp"

using namespace ar_static_obstacle;   // NOLINT

namespace
{
YAML::Node params()
{
  return YAML::LoadFile(std::string(TEST_DIR) + "/../config/static_obstacle.yaml")["/**"]["ros__parameters"];
}

PlannerConfig planner_cfg()
{
  const auto p = params();
  auto d = [&p](const char * n) {return p[n].as<double>();};
  PlannerConfig c;
  c.lane_width = d("lane_width");
  c.lane_count = p["lane_count"].as<int>();
  c.half_width = d("ego_half_width");
  c.body_front = d("bumper_x");
  c.body_rear = 0.065;
  c.hard_margin = d("hard_margin");
  c.soft_margin = d("soft_margin");
  c.kappa_max = d("kappa_max");
  c.island_s = 0.0;   // 단위 테스트는 섬 없이 (시뮬에서 따로)
  c.merge_dist = d("cluster_dist");
  c.horizon = d("x_max");
  return c;
}

PerceptionConfig perception_cfg()
{
  const auto p = params();
  return {p["x_max"].as<double>(), p["edge_margin"].as<double>(), p["cluster_dist"].as<double>(),
    p["min_pts"].as<int>(), p["lane_width"].as<double>(), p["ego_half_width"].as<double>(),
    p["side_clearance"].as<double>(), p["lane_count"].as<int>(), p["free_x_min"].as<double>()};
}

ar_path_tracker::TrackerConfig follow_cfg()
{
  const auto t = params()["path_tracker"];
  ar_path_tracker::TrackerConfig c;
  c.speed = t["speed"].as<double>();
  c.lookahead = t["lookahead"].as<double>();
  c.k_gain = t["k_gain"].as<double>();
  c.steer_scale = t["steer_scale"].as<double>();
  c.steer_max = t["steer_max"].as<double>();
  c.steer_rate = t["steer_rate"].as<double>();
  c.wheelbase = t["wheelbase"].as<double>();
  c.path_timeout = t["path_timeout"].as<double>();
  return c;
}

const Line kCenter{0.0, 0.0};   // 가운데 차선 중심 = d 0

Obstacle obs(double s0, double s1, double d0, double d1) {return {s0, s1, d0, d1, 10, {}};}

// 같은 덩어리를 두 스캔 보여 확정
PassPlanner with_boxes(const std::vector<Obstacle> & o)
{
  PassPlanner p(planner_cfg());
  p.observe(o);
  p.observe(o);
  return p;
}
}  // namespace

// ── 기본 조각 ──

TEST(PassPlanner, FrenetRoundTrip)
{
  const Frenet f{1.0, -2.0, 0.7};
  const Point2 w{2.3, -1.1};
  const Point2 sd = f.to_sd(w);
  const Point2 back = f.to_world(sd);
  EXPECT_NEAR(back.x, w.x, 1e-9);
  EXPECT_NEAR(back.y, w.y, 1e-9);
  EXPECT_NEAR(f.to_sd({1.0, -2.0}).x, 0.0, 1e-12);
}

TEST(PassPlanner, QuinticMatchesBothEnds)
{
  const DState a{0.1, 0.3, -0.5};
  SdPath p;
  p.pieces.push_back(quintic(1.0, 0.8, a, -0.3));
  const DState s = p.eval(1.0), e = p.eval(1.8);
  EXPECT_NEAR(s.d, a.d, 1e-9);
  EXPECT_NEAR(s.d1, a.d1, 1e-9);
  EXPECT_NEAR(s.d2, a.d2, 1e-9);
  EXPECT_NEAR(e.d, -0.3, 1e-9);
  EXPECT_NEAR(e.d1, 0.0, 1e-9);
  EXPECT_NEAR(e.d2, 0.0, 1e-9);
  EXPECT_NEAR(p.eval(5.0).d, -0.3, 1e-9);   // 끝 뒤는 d 유지
}

// ── 상자 ──

TEST(PassPlanner, BoxNeedsTwoScansAndNoiseIsDropped)
{
  PassPlanner p(planner_cfg());
  p.observe({obs(1.0, 1.02, 0.5, 0.52)});
  ASSERT_EQ(p.boxes().size(), 1u);
  EXPECT_FALSE(p.boxes()[0].confirmed());
  for (int i = 0; i < 5; ++i) {p.observe({});}
  EXPECT_TRUE(p.boxes().empty());   // 한 번 보이고 사라진 점은 지운다
}

TEST(PassPlanner, BoxOnlyGrowsAndStaysWhenUnseen)
{
  PassPlanner p = with_boxes({obs(1.0, 1.05, -0.1, 0.1)});
  p.observe({obs(1.03, 1.30, -0.12, 0.05)});   // 옆면이 보이며 길어짐, 일부만 보여도 줄지 않음
  ASSERT_EQ(p.boxes().size(), 1u);
  const Box b = p.boxes()[0];
  EXPECT_DOUBLE_EQ(b.s0, 1.0);
  EXPECT_DOUBLE_EQ(b.s1, 1.30);
  EXPECT_DOUBLE_EQ(b.d0, -0.12);
  EXPECT_DOUBLE_EQ(b.d1, 0.1);
  for (int i = 0; i < 20; ++i) {p.observe({});}   // 가려져 안 보여도 유지
  EXPECT_EQ(p.boxes().size(), 1u);
}

// ── 경로 ──

TEST(PassPlanner, ThinFirstSightingIsWidenedToLimo)
{
  // 11-13 실차: 왼쪽 차선 LIMO 와 가운데 차선 LIMO 가 나란히, 가운데 것은 앞면 일부(폭 4cm)만 보였다.
  // 실제 틈 0.43 − 0.22 = 0.21 은 차(0.22)가 못 지나가는데 틈으로 들어갔다 → 오른쪽으로 가야 한다
  PassPlanner p = with_boxes({obs(1.15, 1.17, 0.41, 0.63), obs(1.17, 1.19, -0.03, 0.01)});
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_LT(r.pass[0].d, 0.0);
}

TEST(PassPlanner, FreeRoadHoldsLane)
{
  PassPlanner p(planner_cfg());
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok);
  for (const auto & q : r.samples) {EXPECT_NEAR(q.y, 0.0, 1e-9);}
}

TEST(PassPlanner, PassesBesideObstacleWithSoftMarginNotLaneCenter)
{
  const auto c = planner_cfg();
  PassPlanner p = with_boxes({obs(1.2, 1.52, -0.11, 0.11)});   // 가운데 차선 LIMO
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  ASSERT_EQ(r.pass.size(), 1u);
  const double expect = 0.11 + c.half_width + c.soft_margin;   // 옆면 + 반폭 + soft
  EXPECT_NEAR(std::abs(r.pass[0].d), expect, 1e-9);
  EXPECT_LT(std::abs(r.pass[0].d), c.lane_width);   // 차선 중심(0.52)까지 통째로 옮기지 않는다
}

TEST(PassPlanner, StaysPutWhenAlreadyClearOfObstacle)
{
  PassPlanner p = with_boxes({obs(1.2, 1.52, 0.41, 0.63)});   // 왼쪽 차선 LIMO, 나는 가운데
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.pass[0].d, 0.0, 1e-9);   // 이미 soft 여유 밖이면 움직이지 않는다
}

TEST(PassPlanner, LockedSideIsReleasedWhenItOnlyHits)
{
  // 실차 so_1114_160406: 잠근 쪽이 상자가 커져 닿는 길밖에 없게 됐는데 잠금을 유지해 LIMO 에 박았다.
  // 반대쪽에 닿지 않는 길이 있으면 그쪽으로 다시 고른다
  PassPlanner p = with_boxes({obs(1.5, 1.82, -0.13, 0.11)});   // 살짝 오른쪽 → 왼쪽이 조금 싸다
  const auto r1 = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r1.ok);
  ASSERT_GT(r1.pass[0].d, 0.0);
  const double s_mid = r1.pass[0].s0 - 0.2;   // 옆 이동 중 → 왼쪽 잠금
  auto r2 = p.plan(s_mid, r1.path.eval(s_mid).d, 0.0, kCenter);
  ASSERT_TRUE(r2.locked);
  // 같은 줄 왼쪽이 거의 다 막혀 (차 폭이 안 들어감) 왼쪽은 닿는 길뿐, 오른쪽은 비어 있음
  p.observe({obs(1.5, 1.82, 0.20, 0.78)});
  p.observe({obs(1.5, 1.82, 0.20, 0.78)});
  const auto r3 = p.plan(s_mid + 0.02, r2.path.eval(s_mid + 0.02).d, 0.0, kCenter);
  ASSERT_TRUE(r3.ok) << r3.why;
  EXPECT_LT(r3.pass[0].d, 0.0) << r3.why;   // 오른쪽으로 다시 고름
  EXPECT_LT(r3.hit_cost, 1000.0 * 0.05);     // 닿지 않는 길 (급히 꺾는 비용은 뺀 값: 옆 이동 도중에 반대로 바꾸는 경우라 급하다)
}

TEST(PassPlanner, ForkDirectionWidensIslandToOtherSide)
{
  // 갈림길 방향이 정해지면 섬을 반대쪽 차선까지 넓혀 그 쪽 차선으로만 지나간다 (좌회전 → 왼쪽 차선, 우회전 → 오른쪽 차선)
  auto c = planner_cfg();
  c.island_s = 2.0;
  for (int dir : {1, -1}) {
    PassPlanner p(c);
    p.set_fork(dir);
    const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
    ASSERT_TRUE(r.ok) << r.why;
    ASSERT_FALSE(r.pass.empty());
    const double d_island = r.pass.back().d;
    if (dir > 0) {
      EXPECT_GT(d_island, c.lane_width / 2.0);    // 왼쪽 차선
    } else {
      EXPECT_LT(d_island, -c.lane_width / 2.0);   // 오른쪽 차선
    }
  }
}

TEST(PassPlanner, NarrowGapTakesMiddleAndCostsMore)
{
  const auto c = planner_cfg();
  // 가운데·오른쪽은 막히고 왼쪽 차선에 차 한 대 + hard 여유만큼 남은 틈 (soft 여유는 못 둔다).
  // 도로 끝 쪽은 hard 여유가 없으므로 틈 = 반폭 + hard + 반폭 + 4cm (soft − hard 보다 좁게). 여유값이 바뀌어도 같은 상황
  const double gap = 2 * c.half_width + c.hard_margin + 0.04;
  const double left = 0.78;
  const double lo = left - gap + c.half_width + c.hard_margin, hi = left - c.half_width;   // 차 중심이 갈 수 있는 구간
  PassPlanner p = with_boxes({obs(1.4, 1.72, -0.78, left - gap)});
  const auto r = p.plan(0.0, 0.5 * (lo + hi), 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_NEAR(r.pass[0].d, 0.5 * (lo + hi), 0.01);
  EXPECT_GT(r.cost, 0.0);   // soft 여유 부족이 비용에 들어간다
}

TEST(PassPlanner, NeverStopsEvenWhenEveryLaneBlocked)
{
  // 정지하지 않는다 (11-13 지시): 모든 차선이 막혀도 경로를 내고, 닿는다는 것은 비용으로 알린다
  PassPlanner p = with_boxes({obs(1.0, 1.32, -0.80, 0.80)});
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_GE(r.cost, 100.0);
  EXPECT_NE(r.why.find("HIT"), std::string::npos);
}

TEST(PassPlanner, TooSharpShiftStillDrivesWithCurvatureCost)
{
  // 바로 앞(앞범퍼 0.15m)에 가운데 막힘: kappa_max 로는 못 옮기지만 정지하지 않고 가장 덜 닿는/덜 급한 경로를 낸다
  PassPlanner p = with_boxes({obs(0.41, 0.73, -0.11, 0.11)});
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_GT(std::abs(r.pass[0].d), 0.2);   // 그래도 옆으로 피하려 한다
}

TEST(PassPlanner, ReplanStartsFromPreviousPathState)
{
  PassPlanner p = with_boxes({obs(1.5, 1.82, -0.11, 0.11)});
  const auto r1 = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r1.ok);
  // 옆 이동 도중의 s 로 다시 계획: 시작 d, d′, d″ 가 직전 경로와 같아야 한다 (조향이 튀지 않게)
  const double s_mid = r1.pass[0].s0 - 0.25;
  const DState before = r1.path.eval(s_mid);
  const auto r2 = p.plan(s_mid, before.d + 0.02, 0.1, kCenter);   // 차는 경로에서 조금 벗어나 있어도
  ASSERT_TRUE(r2.ok);
  const DState after = r2.path.eval(s_mid);
  EXPECT_NEAR(after.d, before.d, 1e-9);
  EXPECT_NEAR(after.d1, before.d1, 1e-9);
  EXPECT_NEAR(after.d2, before.d2, 1e-9);
}

TEST(PassPlanner, LockedSideIsKeptWhileShifting)
{
  const auto c = planner_cfg();
  PassPlanner p = with_boxes({obs(1.5, 1.82, -0.13, 0.11)});   // 살짝 오른쪽으로 치우침 → 왼쪽이 조금 싸다
  const auto r1 = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r1.ok);
  const double side = r1.pass[0].d;
  ASSERT_GT(side, 0.0);
  const double s_mid = r1.pass[0].s0 - 0.2;   // 옆 이동 중
  auto r2 = p.plan(s_mid, r1.path.eval(s_mid).d, 0.0, kCenter);
  ASSERT_TRUE(r2.ok);
  EXPECT_TRUE(r2.locked);
  // 같은 줄 왼쪽 끝에 새 상자가 보여 왼쪽이 비싸져도(좁아져도) 지나갈 수만 있으면 방향 유지.
  // 새 상자 위치는 hard 여유를 뺀 왼쪽 틈이 15cm 남게 (폭 0.18 상자는 LIMO 폭 0.22 로 늘어 왼쪽 끝이 2cm 당겨진다).
  // hard 0.05 일 때 0.60 (예전 고정값), 0.10 이면 0.70
  const double x_lo = 0.11 + 0.02 + 2 * (c.half_width + c.hard_margin) + 0.15;
  p.observe({obs(1.6, 1.7, x_lo, x_lo + 0.18)});
  p.observe({obs(1.6, 1.7, x_lo, x_lo + 0.18)});
  const auto r3 = p.plan(s_mid + 0.02, r2.path.eval(s_mid + 0.02).d, 0.0, kCenter);
  ASSERT_TRUE(r3.ok) << r3.why;
  EXPECT_GT(r3.pass[0].d, 0.0) << r3.why;
}

// ── 11-19: 좁은 틈·비스듬한 통과·표지판으로 섬 위치 잡기 ──

TEST(PassPlanner, GapNarrowerThanHardMarginIsStillARoute)
{
  // 차 폭 0.22 + 양쪽 4 cm = 0.30 m 틈 (hard_margin 0.05 를 못 둔다). 저녁 bag 에서 실제 차가 지난 틈.
  // 예전에는 '막힘' 이라 양쪽 다 닿는 경로로 쳤다 → 틈 한가운데로, 닿지 않는 경로로 낸다
  PassPlanner p = with_boxes({obs(1.2, 1.52, 0.15, 0.80), obs(1.2, 1.52, -0.80, -0.15)});
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_NEAR(r.pass[0].d, 0.0, 0.01);
  EXPECT_DOUBLE_EQ(r.hit_cost, 0.0);                        // 실제로 겹치지 않는다
  EXPECT_GT(r.cost, 10.0);                                  // 여유가 모자란 만큼은 비용에 들어간다
  EXPECT_EQ(r.why.find("HIT"), std::string::npos) << r.why;
}

TEST(PassPlanner, TightGapPrefersMoreClearanceNotLessHitLength)
{
  // 왼쪽 틈 0.26 m (양쪽 2 cm), 오른쪽 틈 0.30 m (양쪽 4 cm): 여유가 더 남는 오른쪽으로
  PassPlanner p = with_boxes({obs(1.2, 1.52, -0.11, 0.11), obs(1.2, 1.52, 0.37, 0.80), obs(1.2, 1.52, -0.80, -0.41)});
  const auto r = p.plan(0.0, 0.0, 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_LT(r.pass[0].d, 0.0) << r.why;
}

TEST(PassPlanner, StaggeredRowsArePassedOnASlant)
{
  // 줄 간격 0.4 m 로 엇갈린 두 줄 (오른쪽 차로 → 가운데): 두 줄 사이로 10 cm 를 옮겨야 한다. 줄마다 차로 방향으로 되돌아오면
  // 급한 S 자(닿거나 급한 경로)가 되고, 줄 가운데 한 점을 비스듬히 이으면 깨끗하게 지난다
  // (둘째 줄 왼쪽은 다른 장애물로 좁혀 둔다: 넓으면 첫 줄부터 왼쪽으로 맞춰 서서 곧게 지나는 길을 고른다)
  PassPlanner p = with_boxes({obs(1.2, 1.5, -0.80, -0.36), obs(1.9, 2.2, -0.14, 0.16), obs(1.9, 2.2, 0.42, 0.80)});
  const auto r = p.plan(0.0, -0.20, 0.0, kCenter);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_DOUBLE_EQ(r.hit_cost, 0.0) << r.why;
  EXPECT_LT(r.cost, 50.0) << r.why;                         // 닿는 길이 한 칸(50) 미만 = 깨끗한 길
  EXPECT_LT(r.pass[1].d, -0.25);                            // 둘째 줄(가운데 장애물)은 오른쪽으로
}

TEST(IslandAnchor, NeedsSmallClusterInPlaceSeenByCameraForThreeScans)
{
  IslandAnchorConfig c;
  const Line center{0.0, 0.0};
  const Point2 cam{1.0, 0.0};                               // 카메라가 표지판을 본 자리 (계획 좌표)
  const double ref = 4.6;                                   // 도면 거리로 놓은 섬 시작
  const auto sign = obs(4.30, 4.46, -0.08, 0.08);           // 표지판: 0.16 × 0.16, 섬보다 0.3 m 앞
  {
    IslandAnchor a(c);                                      // 카메라가 못 봤으면 안 잡는다
    for (int i = 0; i < 5; ++i) {EXPECT_FALSE(a.update({sign}, center, ref));}
  }
  {
    IslandAnchor a(c);
    a.on_camera(cam, 0.0);                                  // 멀리서 정면으로 표지판을 봤다 (라이다 덩어리는 아직 없다)
    EXPECT_FALSE(a.update({}, center, ref));
    EXPECT_FALSE(a.update({sign}, center, ref));            // 1 스캔
    EXPECT_FALSE(a.update({sign}, center, ref));            // 2 스캔
    const auto tip = a.update({sign}, center, ref);         // 3 스캔 연속 + 카메라가 본 반직선 위
    ASSERT_TRUE(tip);
    EXPECT_NEAR(*tip, 4.30 - (std::sqrt(2.0) - 1.0) * 0.08, 1e-9);   // 섬 끝 = 표지판 앞면 − (√2 − 1)·반지름
    EXPECT_TRUE(a.filter({sign, obs(3.0, 3.3, 0.4, 0.6)}).size() == 1u);   // 표지판 덩어리는 장애물 상자로 안 넣는다
  }
  {
    IslandAnchor a(c);                                      // 카메라가 본 방향이 다르면(20°) 안 잡는다
    a.on_camera(cam, 0.35);
    for (int i = 0; i < 5; ++i) {EXPECT_FALSE(a.update({sign}, center, ref));}
  }
  {
    IslandAnchor a(c);                                      // LIMO 앞면+옆면(0.30 × 0.20)은 크기에서 걸러진다
    a.on_camera(cam, 0.0);
    for (int i = 0; i < 5; ++i) {EXPECT_FALSE(a.update({obs(4.30, 4.60, -0.10, 0.10)}, center, ref));}
  }
  {
    IslandAnchor a(c);                                      // 차로 한 칸 넘게 옆에 있는 작은 덩어리·0.4 m 넘게 떨어진 것은 자리에서 걸러진다
    a.on_camera(cam, 0.0);
    for (int i = 0; i < 5; ++i) {
      EXPECT_FALSE(a.update({obs(4.30, 4.46, 0.56, 0.72), obs(3.90, 4.06, -0.08, 0.08)}, center, ref));
    }
  }
}

// ── 폐루프 시뮬레이션 ──
namespace
{
struct Rect
{
  double s0, s1, d0, d1;
};

struct SimCar
{
  double x = 0.0, y = 0.0, yaw = 0.0;
};

// 라이다 (뒷바퀴 축 앞 0.198): 보이는 면만, 0.5° 칸마다 가장 가까운 점 (가림 흉내). base_link 점
std::vector<Point2> lidar_scan(const SimCar & car, const std::vector<Rect> & obstacles)
{
  const double c = std::cos(car.yaw), s = std::sin(car.yaw);
  const double lx = car.x + 0.198 * c, ly = car.y + 0.198 * s;
  std::map<int, std::pair<double, Point2>> bins;
  for (const auto & r : obstacles) {
    const double xs[4] = {r.s0, r.s1, r.s1, r.s0}, ys[4] = {r.d0, r.d0, r.d1, r.d1};
    for (int e = 0; e < 4; ++e) {
      const double ax = xs[e], ay = ys[e], bx = xs[(e + 1) % 4], by = ys[(e + 1) % 4];
      const double len = std::hypot(bx - ax, by - ay);
      const double nx = (by - ay) / len, ny = -(bx - ax) / len;   // 바깥 법선 (반시계 순서)
      if (nx * (lx - 0.5 * (ax + bx)) + ny * (ly - 0.5 * (ay + by)) <= 0.0) {continue;}
      for (double t = 0.0; t <= len; t += 0.01) {
        const double wx = ax + (bx - ax) * t / len, wy = ay + (by - ay) * t / len;
        const double rx = wx - lx, ry = wy - ly, range = std::hypot(rx, ry);
        if (range > 8.0) {continue;}
        const double ang = std::atan2(ry, rx) - car.yaw;
        const int bin = static_cast<int>(std::floor(std::atan2(std::sin(ang), std::cos(ang)) / (0.5 * M_PI / 180.0)));
        auto it = bins.find(bin);
        if (it == bins.end() || range < it->second.first) {
          const double dx = wx - car.x, dy = wy - car.y;
          bins[bin] = {range, Point2{c * dx + s * dy, -s * dx + c * dy}};
        }
      }
    }
  }
  std::vector<Point2> out;
  for (const auto & [k, v] : bins) {out.push_back(v.second);}
  return out;
}

bool body_hits(const SimCar & car, const std::vector<Rect> & obstacles)
{
  const double c = std::cos(car.yaw), s = std::sin(car.yaw);
  const double lx[4] = {0.26, 0.26, -0.065, -0.065}, ly[4] = {0.11, -0.11, -0.11, 0.11};
  for (const auto & r : obstacles) {
    // 차체 둘레 점이 상자 안이거나 상자 모서리가 차체 안
    for (int e = 0; e < 4; ++e) {
      for (double t = 0.0; t <= 1.0; t += 0.05) {
        const double bx = lx[e] + (lx[(e + 1) % 4] - lx[e]) * t, by = ly[e] + (ly[(e + 1) % 4] - ly[e]) * t;
        const double wx = car.x + c * bx - s * by, wy = car.y + s * bx + c * by;
        if (wx >= r.s0 && wx <= r.s1 && wy >= r.d0 && wy <= r.d1) {return true;}
      }
    }
    for (const auto & [px, py] : {std::pair{r.s0, r.d0}, {r.s1, r.d0}, {r.s1, r.d1}, {r.s0, r.d1}}) {
      const double dx = px - car.x, dy = py - car.y, bx = c * dx + s * dy, by = -s * dx + c * dy;
      if (bx >= -0.065 && bx <= 0.26 && std::abs(by) <= 0.11) {return true;}
    }
  }
  return false;
}

bool g_real_cfg = false;      // true: 노드(static_obstacle.yaml)와 같은 상자 크기·바깥 선 여유로
double g_delay = 0.1;         // 조향 지연 [s]
double g_speed = 0.0;         // > 0 이면 주행 속도를 이 값으로 [m/s]
double g_soft = 0.0;          // > 0 이면 soft_margin 을 이 값으로 [m]
double g_plan_ms_max = 0.0;   // 시뮬 중 가장 오래 걸린 plan() [ms] (Jetson 10Hz 여유 확인용)

struct SimResult
{
  bool pass = false, contact = false, stuck = false, off_road = false;
  double min_clear = 1e9;
};

// world = 차선 좌표 (가운데 차선 중심 y 0, x 진행). 차는 (0, d0, yaw0) 에서 출발, x_goal 까지
SimResult simulate(
  const std::vector<Rect> & obstacles, double d0, double yaw0, double steer_true, double island_s, double x_goal)
{
  PlannerConfig pc = planner_cfg();
  pc.island_s = island_s;
  if (g_real_cfg) {
    const auto y = params();
    pc.obstacle_min_len = y["obstacle_min_len"].as<double>();
    pc.obstacle_len_seen = y["obstacle_len_seen"].as<double>();
    pc.obstacle_min_wid = y["obstacle_min_wid"].as<double>();
    pc.edge_clearance = y["edge_clearance"].as<double>();
    if (g_soft > 0.0) {pc.soft_margin = g_soft;}
  }
  PassPlanner planner(pc);
  const auto perc = perception_cfg();
  auto fc = follow_cfg();
  if (g_speed > 0.0) {fc.speed = g_speed;}
  ar_path_tracker::PathTracker follow(fc);
  const double L = 0.20, kappa_sat = 2.1, delay = g_delay, dt = 0.02;
  SimCar car{0.0, d0, yaw0};
  const Frenet frame{car.x, car.y, 0.0};   // 켜진 순간 차 위치, 차선 방향 (차선 추적이 맞다고 가정)
  const Line center{0.0, -d0};             // 그 좌표에서 가운데 차선 중심
  std::deque<double> steer_q(static_cast<size_t>(delay / dt), 0.0);
  double v = 0.0, stopped_for = 0.0;
  SimResult res;
  ar_path_tracker::TrackerOutput out;
  for (int k = 0; k < static_cast<int>(40.0 / dt); ++k) {
    const double t = k * dt;
    if (k % 5 == 0) {   // 라이다 10Hz
      std::vector<Point2> sd;
      const double s_lim = planner.s_limit(frame.to_sd({car.x, car.y}).x);   // 노드와 같이: 섬이 있으면 구간 끝까지
      for (const auto & p : lidar_scan(car, obstacles)) {
        if (p.x < -0.2) {continue;}
        const double wx = car.x + std::cos(car.yaw) * p.x - std::sin(car.yaw) * p.y;
        const double wy = car.y + std::sin(car.yaw) * p.x + std::cos(car.yaw) * p.y;
        const Point2 q = frame.to_sd({wx, wy});
        if (q.x <= s_lim && std::abs(q.y - center.offset) <= 0.78 + perc.edge_margin) {sd.push_back(q);}
      }
      planner.observe(cluster_points(sd, perc));
      const Point2 cs = frame.to_sd({car.x, car.y});
      const auto t0 = std::chrono::steady_clock::now();
      const auto r = planner.plan(cs.x, cs.y, car.yaw - frame.th, center);
      g_plan_ms_max = std::max(g_plan_ms_max,
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      if (r.ok) {
        std::vector<ar_path_tracker::Point2> wp;
        for (const auto & q : r.samples) {
          const Point2 w = frame.to_world(q);
          wp.push_back({w.x, w.y});
        }
        follow.set_world_path(wp, t, {false, false, 0.0});
      } else {
        follow.clear();
      }
    }
    out = follow.step(t, ar_path_tracker::Pose2D{car.x, car.y, car.yaw}, dt);
    steer_q.push_back(out.steering_angle);
    const double steer = steer_q.front();
    steer_q.pop_front();
    v = out.speed;
    const double kappa = std::clamp(std::tan(steer / steer_true) / L, -kappa_sat, kappa_sat);
    car.x += v * std::cos(car.yaw) * dt;
    car.y += v * std::sin(car.yaw) * dt;
    car.yaw += v * kappa * dt;
    stopped_for = std::abs(v) < 0.01 ? stopped_for + dt : 0.0;
    if (body_hits(car, obstacles)) {res.contact = true; return res;}
    {   // 차체 둘레 점과 장애물 사이 가장 가까운 거리
      const double cc = std::cos(car.yaw), ss = std::sin(car.yaw);
      const double lx[4] = {0.26, 0.26, -0.065, -0.065}, ly[4] = {0.11, -0.11, -0.11, 0.11};
      for (int e = 0; e < 4; ++e) {
        for (double u = 0.0; u <= 1.0; u += 0.1) {
          const double bx = lx[e] + (lx[(e + 1) % 4] - lx[e]) * u, by = ly[e] + (ly[(e + 1) % 4] - ly[e]) * u;
          const double wx = car.x + cc * bx - ss * by, wy = car.y + ss * bx + cc * by;
          for (const auto & r : obstacles) {
            if (r.s1 - r.s0 > 2.0) {continue;}   // 섬은 뺀다
            const double ex = std::max({r.s0 - wx, 0.0, wx - r.s1}), ey = std::max({r.d0 - wy, 0.0, wy - r.d1});
            res.min_clear = std::min(res.min_clear, std::hypot(ex, ey));
          }
        }
      }
    }
    const double c = std::cos(car.yaw), s = std::sin(car.yaw);
    for (const auto & [bx, by] : {std::pair{0.26, 0.11}, {0.26, -0.11}, {-0.065, 0.11}, {-0.065, -0.11}}) {
      const double wy = car.y + s * bx + c * by;
      if (std::abs(wy) > 0.78 + 0.02) {res.off_road = true; return res;}
    }
    if (stopped_for > 15.0) {res.stuck = true; return res;}   // 15초 규정
    if (car.x >= x_goal) {res.pass = true; return res;}
  }
  res.stuck = true;
  return res;
}

Rect limo(double s, double lane, double dy = 0.0)
{
  const double d = (1 - lane) * 0.52 + dy;
  return {s, s + 0.32, d - 0.11, d + 0.11};
}

const double kStartD[] = {-0.15, 0.0, 0.15};
const double kStartYaw[] = {-15.0, 0.0, 15.0};
}  // namespace

// 정해진 배치: 9 가지 시작 자세 × 조향 배율 1.2·1.6 모두 접촉 없이 통과
TEST(PassPlannerSim, FixedLayoutsFromVariedStarts)
{
  struct Case
  {
    const char * name;
    std::vector<Rect> obs;
  };
  const std::vector<Case> cases = {
    {"center one", {limo(1.4, 1)}},
    {"center then left", {limo(1.2, 1), limo(2.4, 0)}},
    // 두 칸 이동: 조향 한계로 줄 간격 약 1.5m 는 필요하다 (요청서). 1.6m.
    // 첫 줄은 1.5m: d −0.15·요 −15° 출발에서 왼쪽 0.42m 를 1.2m 앞까지 옮기는 건 κ 1.8 두 원호로도 1.03m 가 필요해 불가능
    {"two lanes then two lanes (L->R)", {limo(1.5, 1), limo(1.5, 2), limo(3.42, 0), limo(3.42, 1)}},
    {"staggered three", {limo(1.0, 1), limo(1.9, 2), limo(2.8, 0)}},
    // 11-13 실차 so_1113_170928: 왼쪽·가운데(조금 오른쪽) 나란히, 0.63m 뒤 오른쪽. 가운데 오른쪽(hard −0.34) → 오른쪽 LIMO 왼쪽(hard −0.29)
    // 으로 5cm 만 옮기면 되는데 soft 통과점(−0.44 → −0.19)만 만들어 0.25m 를 못 옮기고 정지했다
    {"real 11-13 L+C then R", {limo(1.5, 0, -0.01), limo(1.5, 1, -0.07), limo(2.45, 2, -0.04)}},
  };
  for (const auto & cs : cases) {
    for (double d0 : kStartD) {
      for (double yaw : kStartYaw) {
        for (double g : {1.2, 1.6}) {
          auto obs = cs.obs;
          obs.push_back({4.4, 7.0, -0.26, 0.26});   // 섬 (가운데 차선) → 구간 끝(4.7)까지 처음부터 본다
          const auto r = simulate(obs, d0, yaw * M_PI / 180.0, g, 4.4, 4.0);
          EXPECT_TRUE(r.pass) << cs.name << " d0 " << d0 << " yaw " << yaw << " g " << g << " contact " <<
            r.contact << " stuck " << r.stuck << " off " << r.off_road;
        }
      }
    }
  }
}

// 섬: 가운데 차선 s 4.36 부터 막힘 → 옆 차선으로 빠진다
TEST(PassPlannerSim, IslandSendsCarToSideLane)
{
  const std::vector<Rect> obs = {limo(1.4, 1), {4.36, 7.0, -0.26, 0.26}};
  for (double d0 : kStartD) {
    for (double yaw : kStartYaw) {
      const auto r = simulate(obs, d0, yaw * M_PI / 180.0, 1.4, 4.2, 5.5);
      EXPECT_TRUE(r.pass) << "d0 " << d0 << " yaw " << yaw << " contact " << r.contact << " stuck " << r.stuck;
    }
  }
}

// 무작위 배치 (LIMO 7대, 4m, 줄마다 1~2대): 정지하지 않아야 한다 (11-13 지시). 통과율·접촉은 출력만 한다
// (정지 대신 가장 덜 닿는 경로로 가므로, 예전에 섰을 배치에서 접촉이 생길 수 있다)
TEST(PassPlannerSim, RandomLayoutsNeverStop)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> gap(0.45, 1.0), jit(-0.06, 0.06);
  std::uniform_int_distribution<int> lane(0, 2), two(0, 1);
  int runs = 0, passed = 0, contact = 0, stuck = 0, off = 0;
  for (int layout = 0; layout < 40; ++layout) {
    std::vector<Rect> obs;
    double s = 0.9;
    while (static_cast<int>(obs.size()) < 7) {
      const int a = lane(rng);
      obs.push_back(limo(s, a, jit(rng)));
      if (two(rng) && obs.size() < 7) {obs.push_back(limo(s + jit(rng), (a + 1 + two(rng)) % 3, jit(rng)));}
      s += 0.32 + gap(rng);
    }
    for (double d0 : kStartD) {
      for (double yaw : kStartYaw) {
        const auto r = simulate(obs, d0, yaw * M_PI / 180.0, 1.4, 0.0, s + 0.5);
        ++runs;
        passed += r.pass;
        contact += r.contact;
        stuck += r.stuck;
        off += r.off_road;
      }
    }
  }
  std::printf("[sim] plan() 최대 %.1f ms\n", g_plan_ms_max);
  std::printf("[sim] random %d runs: pass %d (%.0f%%), contact %d, stuck %d, off-road %d\n", runs, passed,
    100.0 * passed / runs, contact, stuck, off);
  EXPECT_EQ(stuck, 0);
  EXPECT_EQ(off, 0);
}

// ── 11-18: 줄 간격이 짧은 배치 (대회장·연습장 실측, 붙인 것·돌린 것·기운 것). 결과는 출력만 한다 ──
namespace
{
struct Tally
{
  int runs = 0, pass = 0, contact = 0, stuck = 0, off = 0;
  std::vector<double> clear;
  void add(const SimResult & r)
  {
    ++runs;
    pass += r.pass;
    contact += r.contact;
    stuck += r.stuck;
    off += r.off_road;
    if (r.pass) {clear.push_back(r.min_clear);}
  }
  void print(const char * name)
  {
    std::sort(clear.begin(), clear.end());
    const double med = clear.empty() ? 0.0 : clear[clear.size() / 2], lo = clear.empty() ? 0.0 : clear.front();
    std::printf("[tight] %-28s %3d 회: 통과 %3d (%3.0f%%) 접촉 %3d 이탈 %3d 정지 %d | 통과한 주행 최소 간격 중앙 %.1f cm, 최저 %.1f cm\n",
      name, runs, pass, 100.0 * pass / std::max(1, runs), contact, off, stuck, med * 100.0, lo * 100.0);
  }
};

std::vector<Rect> venue_layout()   // arall_1118_135555 (대회장): 두 대 붙인 것 + 가로로 돌린 것
{
  return {{1.44, 2.14, -0.005, 0.26}, {2.53, 2.85, 0.40, 0.80}, {2.57, 2.91, -0.56, -0.28}, {3.27, 3.60, 0.55, 0.77},
    {3.30, 3.50, -0.02, 0.31}, {3.99, 4.34, -0.55, -0.26}, {4.90, 7.5, -0.26, 0.26}};
}
std::vector<Rect> practice_layout()   // arall_1118_165408 (연습장, 콘 두 개씩)
{
  return {{1.37, 1.63, -0.56, -0.39}, {1.45, 1.71, -0.16, 0.00}, {2.28, 2.56, -0.68, -0.50}, {2.31, 2.57, 0.34, 0.54},
    {3.01, 3.26, -0.24, 0.05}, {3.71, 3.95, -0.67, -0.55}, {3.77, 4.00, 0.38, 0.51}, {4.90, 7.5, -0.26, 0.26}};
}
// 차로 안에 놓인 장애물: kind 0 한 대, 1 두 대 붙임, 2 가로로 돌림, 3 기울임(외접 상자)
Rect obstacle(double s, int lane, int kind, double jit)
{
  const double len = kind == 1 ? 0.66 : kind == 2 ? 0.22 : kind == 3 ? 0.38 : 0.32;
  const double wid = kind == 2 ? 0.32 : kind == 3 ? 0.38 : 0.22;
  const double room = 0.5 * (0.50 - wid);   // 점선을 가리지 않는 범위에서 옆으로
  const double d = (1 - lane) * 0.52 + std::clamp(jit, -room, room);
  return {s, s + len, d - 0.5 * wid, d + 0.5 * wid};
}
}  // namespace

TEST(PassPlannerSim, TightLayoutsReport)
{
  g_real_cfg = true;
  for (double spd : {0.4, 0.3}) {
  g_speed = spd;
  for (double delay : {0.10, 0.26}) {
    g_delay = delay;
    for (const char * mode : {"지금", "덜 움직이기"}) {
      if (std::string(mode) == "지금") {unsetenv("M7_MINMOVE");} else {setenv("M7_MINMOVE", "1", 1);}
      Tally venue, practice, rnd;
      for (double d0 : {-0.15, -0.08, 0.0, 0.08, 0.15}) {
        for (double yaw : {-15.0, -7.0, 0.0, 7.0, 15.0}) {
          for (double g : {1.1, 1.2, 1.4}) {
            venue.add(simulate(venue_layout(), d0, yaw * M_PI / 180.0, g, 4.90, 4.6));
            practice.add(simulate(practice_layout(), d0, yaw * M_PI / 180.0, g, 4.90, 4.6));
          }
        }
      }
      std::mt19937 rng(11);
      std::uniform_real_distribution<double> gap(0.35, 0.60), jit(-0.14, 0.14);
      std::uniform_int_distribution<int> lane(0, 2), two(0, 1), kind(0, 5);
      for (int layout = 0; layout < 30; ++layout) {
        std::vector<Rect> obs;
        double s = 1.2;
        while (static_cast<int>(obs.size()) < 7) {
          const int a = lane(rng), k1 = std::min(3, std::max(0, kind(rng) - 2));
          const Rect r1 = obstacle(s, a, k1, jit(rng));
          obs.push_back(r1);
          double s_end = r1.s1;
          if (two(rng) && obs.size() < 7) {
            const Rect r2 = obstacle(s + 0.5 * jit(rng), (a + 1 + two(rng)) % 3, std::min(3, std::max(0, kind(rng) - 2)), jit(rng));
            obs.push_back(r2);
            s_end = std::max(s_end, r2.s1);
          }
          s = s_end + gap(rng);
        }
        for (double d0 : {-0.15, 0.0, 0.15}) {
          for (double yaw : {-15.0, 0.0, 15.0}) {
            rnd.add(simulate(obs, d0, yaw * M_PI / 180.0, 1.2, 0.0, s + 0.3));
          }
        }
      }
      char name[96];
      std::printf("--- 속도 %.1f, 조향 지연 %.2f s, 계획 방식: %s (plan 최대 %.1f ms)\n", spd, delay, mode, g_plan_ms_max);
      std::snprintf(name, sizeof(name), "대회장 배치");
      venue.print(name);
      practice.print("연습장 배치");
      rnd.print("무작위(간격 0.35~0.6, 특수 섞음)");
      g_plan_ms_max = 0.0;
    }
  }
  }
  unsetenv("M7_MINMOVE");
  g_real_cfg = false;
  g_delay = 0.1;
  g_speed = 0.0;
}

TEST(PassPlannerSim, SoftMarginReport)
{
  g_real_cfg = true;
  unsetenv("M7_MINMOVE");
  for (double spd : {0.4, 0.3}) {
    g_speed = spd;
    for (double delay : {0.10, 0.26}) {
      g_delay = delay;
      for (double soft : {0.10, 0.07, 0.05}) {
        g_soft = soft;
        Tally venue, practice, rnd;
        for (double d0 : {-0.15, -0.08, 0.0, 0.08, 0.15}) {
          for (double yaw : {-15.0, -7.0, 0.0, 7.0, 15.0}) {
            for (double g : {1.1, 1.2, 1.4}) {
              venue.add(simulate(venue_layout(), d0, yaw * M_PI / 180.0, g, 4.90, 4.6));
              practice.add(simulate(practice_layout(), d0, yaw * M_PI / 180.0, g, 4.90, 4.6));
            }
          }
        }
        std::mt19937 rng(11);
        std::uniform_real_distribution<double> gap(0.35, 0.60), jit(-0.14, 0.14);
        std::uniform_int_distribution<int> lane(0, 2), two(0, 1), kind(0, 5);
        for (int layout = 0; layout < 30; ++layout) {
          std::vector<Rect> obs;
          double s = 1.2;
          while (static_cast<int>(obs.size()) < 7) {
            const int a = lane(rng), k1 = std::min(3, std::max(0, kind(rng) - 2));
            const Rect r1 = obstacle(s, a, k1, jit(rng));
            obs.push_back(r1);
            double s_end = r1.s1;
            if (two(rng) && obs.size() < 7) {
              const Rect r2 = obstacle(s + 0.5 * jit(rng), (a + 1 + two(rng)) % 3, std::min(3, std::max(0, kind(rng) - 2)), jit(rng));
              obs.push_back(r2);
              s_end = std::max(s_end, r2.s1);
            }
            s = s_end + gap(rng);
          }
          for (double d0 : {-0.15, 0.0, 0.15}) {
            for (double yaw : {-15.0, 0.0, 15.0}) {
              rnd.add(simulate(obs, d0, yaw * M_PI / 180.0, 1.2, 0.0, s + 0.3));
            }
          }
        }
        std::printf("--- 속도 %.1f, 조향 지연 %.2f s, 옆 여유 %.2f (지금 계획기, plan 최대 %.1f ms)\n", spd, delay, soft, g_plan_ms_max);
        venue.print("대회장 배치");
        practice.print("연습장 배치");
        rnd.print("무작위");
        g_plan_ms_max = 0.0;
      }
    }
  }
  g_real_cfg = false;
  g_delay = 0.1;
  g_speed = 0.0;
  g_soft = 0.0;
}
