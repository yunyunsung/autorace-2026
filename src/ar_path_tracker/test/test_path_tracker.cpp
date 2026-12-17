// PathTracker 시험: 점 하나 조향 부호, 폐루프(뒷바퀴 축 자전거 모델)로 직선·차선 변경·끝 정지·후진·라바콘식 갱신
#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <vector>

#include "ar_path_tracker/path_tracker.hpp"

using namespace ar_path_tracker;

namespace
{
constexpr double kDt = 0.05;   // 20Hz

// 뒷바퀴 축 기준 자전거 모델. 명령은 delay 틱 늦게 들어간다
struct Car
{
  Pose2D pose;
  double v = 0.0;
  std::deque<std::pair<double, double>> q;   // (속도, 조향각)
  int delay = 2;

  void apply(const TrackerOutput & o, const TrackerConfig & cfg)
  {
    q.push_back({o.speed, o.steering_angle});
    if (static_cast<int>(q.size()) <= delay) {return;}
    const auto [sp, st] = q.front();
    q.pop_front();
    v = sp;
    const double delta = st / cfg.steer_scale;   // 배율은 실차가 덜 꺾는 만큼이라고 본다
    pose.x += v * std::cos(pose.yaw) * kDt;
    pose.y += v * std::sin(pose.yaw) * kDt;
    pose.yaw += v / cfg.wheelbase * std::tan(delta) * kDt;
  }
};

std::vector<Point2> line(Point2 a, Point2 b, double step = 0.05)
{
  std::vector<Point2> out;
  const double l = std::hypot(b.x - a.x, b.y - a.y);
  const int n = std::max(1, static_cast<int>(std::ceil(l / step)));
  for (int i = 0; i <= n; ++i) {out.push_back({a.x + (b.x - a.x) * i / n, a.y + (b.y - a.y) * i / n});}
  return out;
}

// x0 까지 직선 → 길이 len 동안 코사인으로 offset 만큼 옆으로 → 직선 x_end 까지 (world)
std::vector<Point2> lane_change(double x0, double len, double offset, double x_end)
{
  std::vector<Point2> out;
  for (double x = 0.0; x <= x_end + 1e-9; x += 0.05) {
    double y = 0.0;
    if (x >= x0 + len) {y = offset;} else if (x > x0) {y = offset * 0.5 * (1.0 - std::cos(M_PI * (x - x0) / len));}
    out.push_back({x, y});
  }
  return out;
}

// 경로 점과 차 사이 최소 거리
double dist_to_path(const std::vector<Point2> & path, const Pose2D & p)
{
  double best = 1e9;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const Point2 a = path[i], b = path[i + 1];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double u = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
    best = std::min(best, std::hypot(a.x + u * dx - p.x, a.y + u * dy - p.y));
  }
  return best;
}
}  // namespace

TEST(SteerToPoint, Sign)
{
  TrackerConfig cfg;
  EXPECT_GT(steer_to_point({0.5, 0.1}, cfg), 0.0);    // 왼쪽 점 → 왼쪽 조향 (+)
  EXPECT_LT(steer_to_point({0.5, -0.1}, cfg), 0.0);
  EXPECT_NEAR(steer_to_point({0.5, 0.0}, cfg), 0.0, 1e-12);
  EXPECT_NEAR(curvature_to_point({1.0, 1.0}), 1.0, 1e-12);   // (1,1) 을 지나는 원: 반경 1
  EXPECT_LE(std::abs(steer_to_point({0.1, 0.5}, cfg)), cfg.steer_max + 1e-12);
}

TEST(PathTracker, NoPathStops)
{
  PathTracker tr;
  const TrackerOutput o = tr.step(0.0, Pose2D{}, kDt);
  EXPECT_EQ(o.state, TrackerState::kIdle);
  EXPECT_EQ(o.speed, 0.0);
}

TEST(PathTracker, StraightConvergesFromOffset)
{
  TrackerConfig cfg;
  PathTracker tr(cfg);
  Car car;
  car.pose = {0.0, 0.12, 0.0};                 // 12cm 왼쪽에서 출발
  const auto path = line({0.0, 0.0}, {4.0, 0.0});
  tr.set_world_path(path, 0.0, {false, true, 0.0});
  double t = 0.0, v_peak = 0.0;
  TrackerOutput o;
  for (int i = 0; i < 400 && o.state != TrackerState::kReached; ++i, t += kDt) {
    o = tr.step(t, car.pose, kDt);
    car.apply(o, cfg);
    v_peak = std::max(v_peak, o.speed);
    if (car.pose.x > 2.0) {EXPECT_LT(std::abs(car.pose.y), 0.01) << "x=" << car.pose.x;}
  }
  EXPECT_EQ(o.state, TrackerState::kReached);
  EXPECT_NEAR(v_peak, 0.4, 1e-9);
  EXPECT_NEAR(car.pose.x, 4.0, 0.05);
}

TEST(PathTracker, LaneChangeOneLane)
{
  // 3차선: 1m 직진 → 1.2m 동안 왼쪽 차로로 0.55m → 1.8m 직진
  TrackerConfig cfg;
  PathTracker tr(cfg);
  Car car;
  const auto path = lane_change(1.0, 1.2, 0.55, 4.0);
  tr.set_world_path(path, 0.0, {false, true, 0.0});
  double t = 0.0, worst = 0.0, worst_after = 0.0, y_max = 0.0;
  TrackerOutput o;
  for (int i = 0; i < 500 && o.state != TrackerState::kReached; ++i, t += kDt) {
    o = tr.step(t, car.pose, kDt);
    car.apply(o, cfg);
    worst = std::max(worst, dist_to_path(path, car.pose));
    y_max = std::max(y_max, car.pose.y);
    if (car.pose.x > 3.2) {worst_after = std::max(worst_after, std::abs(car.pose.y - 0.55));}
  }
  EXPECT_EQ(o.state, TrackerState::kReached);
  EXPECT_LT(worst, 0.13);              // 기본값(Ld 0.80, k_gain 2.9)은 변경 시작을 일찍 꺾어 경로보다 최대 11cm 앞서 감
  EXPECT_LT(y_max, 0.55 + 0.03);       // 목표 차로를 3cm 넘게 넘어가지 않음
  EXPECT_LT(worst_after, 0.02);        // 변경 끝나고 1m 뒤 2cm 안
}

TEST(PathTracker, StopsAtEndPrecisely)
{
  TrackerConfig cfg;
  PathTracker tr(cfg);
  Car car;
  tr.set_world_path(line({0.0, 0.0}, {1.5, 0.0}), 0.0, {false, true, 0.0});
  double t = 0.0;
  TrackerOutput o;
  int i = 0;
  for (; i < 400; ++i, t += kDt) {
    o = tr.step(t, car.pose, kDt);
    car.apply(o, cfg);
    if (o.state == TrackerState::kReached && car.v == 0.0) {break;}
  }
  EXPECT_EQ(o.state, TrackerState::kReached);
  EXPECT_NEAR(car.pose.x, 1.5, 0.03);   // 지연 2틱 포함 ±3cm
  // 도착 뒤에는 계속 정지
  for (int k = 0; k < 20; ++k, t += kDt) {
    o = tr.step(t, car.pose, kDt);
    EXPECT_EQ(o.speed, 0.0);
  }
}

TEST(PathTracker, ReverseIntoSlot)
{
  // 주차식 후진: 차는 +x 를 보고 있고, 경로는 뒤로 1.2m, 5cm 옆·5° 틀어진 채 출발
  TrackerConfig cfg;
  PathTracker tr(cfg);
  Car car;
  car.pose = {0.0, 0.05, 5.0 * M_PI / 180.0};
  const auto path = line({0.0, 0.0}, {-1.2, 0.0});
  tr.set_world_path(path, 0.0, {true, true, 0.2});
  double t = 0.0;
  TrackerOutput o;
  bool went_back = false;
  for (int i = 0; i < 600; ++i, t += kDt) {
    o = tr.step(t, car.pose, kDt);
    EXPECT_LE(o.speed, 1e-12);          // 후진 경로에서 앞으로 가지 않음
    EXPECT_GE(o.speed, -0.2 - 1e-9);
    went_back |= o.speed < -0.1;
    car.apply(o, cfg);
    if (o.state == TrackerState::kReached && car.v == 0.0) {break;}
  }
  EXPECT_TRUE(went_back);
  EXPECT_EQ(o.state, TrackerState::kReached);
  EXPECT_NEAR(car.pose.x, -1.2, 0.03);
  EXPECT_LT(std::abs(car.pose.y), 0.02);
  EXPECT_LT(std::abs(car.pose.yaw), 3.0 * M_PI / 180.0);
}

TEST(PathTracker, ForwardToReverseGoesThroughZero)
{
  TrackerConfig cfg;
  PathTracker tr(cfg);
  Car car;
  car.delay = 0;
  tr.set_world_path(line({0.0, 0.0}, {5.0, 0.0}), 0.0, {false, true, 0.0});
  double t = 0.0;
  for (int i = 0; i < 30; ++i, t += kDt) {car.apply(tr.step(t, car.pose, kDt), cfg);}
  ASSERT_NEAR(car.v, 0.4, 1e-9);
  const Pose2D p = car.pose;
  tr.set_world_path(line({p.x, 0.0}, {p.x - 1.0, 0.0}), t, {true, true, 0.0});
  double prev = car.v;
  bool zero = false;
  for (int i = 0; i < 40; ++i, t += kDt) {
    const TrackerOutput o = tr.step(t, car.pose, kDt);
    EXPECT_LE(std::abs(o.speed - prev), cfg.d_max * kDt + 1e-9);   // 한 번에 튀지 않음
    zero |= o.speed == 0.0;
    prev = o.speed;
    car.apply(o, cfg);
  }
  EXPECT_TRUE(zero);
  EXPECT_LT(prev, -0.3);
}

TEST(PathTracker, LocalPathRefreshedEveryTick)
{
  // 라바콘식: 포즈 없이 차 기준 경로를 매 틱 새로 준다 (콘 사이 중점이 왼쪽 0.3m 로 옮겨가는 통로)
  TrackerConfig cfg;
  PathTracker tr(cfg);
  Car car;
  double t = 0.0;
  for (int i = 0; i < 200; ++i, t += kDt) {
    std::vector<Point2> world;
    for (double x = car.pose.x; x < car.pose.x + 1.2; x += 0.1) {world.push_back({x, x < 1.0 ? 0.0 : 0.3});}
    std::vector<Point2> base;
    for (const auto & w : world) {base.push_back(car.pose.to_base(w));}
    tr.set_path(base, std::nullopt, t, {false, false, 0.0});
    const TrackerOutput o = tr.step(t, car.pose, kDt);
    EXPECT_NE(o.state, TrackerState::kReached);
    car.apply(o, cfg);
  }
  EXPECT_GT(car.pose.x, 3.0);
  EXPECT_NEAR(car.pose.y, 0.3, 0.03);
}

TEST(PathTracker, StaleLocalPathStops)
{
  TrackerConfig cfg;
  PathTracker tr(cfg);
  tr.set_path(line({0.0, 0.0}, {1.0, 0.0}), std::nullopt, 0.0, {false, false, 0.0});
  TrackerOutput o;
  double t = 0.0;
  for (int i = 0; i < 8; ++i, t += kDt) {o = tr.step(t, std::nullopt, kDt);}
  EXPECT_EQ(o.state, TrackerState::kTracking);
  EXPECT_GT(o.speed, 0.0);
  for (int i = 0; i < 30; ++i, t += kDt) {o = tr.step(t, std::nullopt, kDt);}
  EXPECT_EQ(o.state, TrackerState::kStale);
  EXPECT_EQ(o.speed, 0.0);
}

TEST(PathTracker, WorldPathNeedsPose)
{
  PathTracker tr;
  tr.set_world_path(line({0.0, 0.0}, {1.0, 0.0}), 0.0);
  EXPECT_EQ(tr.step(0.05, std::nullopt, kDt).state, TrackerState::kStale);
}

TEST(PathTracker, PathFixedInWorldWithLatency)
{
  // 0.2초 전 포즈에서 만든 경로를 받아도 world 에 고정되어 지금 차 기준으로 옮겨진다
  PathTracker tr;
  const Pose2D old_pose{0.0, 0.0, 0.0}, now{0.08, 0.0, 0.0};
  tr.set_path({{0.0, 0.1}, {1.0, 0.1}}, old_pose, 0.0);
  const TrackerOutput o = tr.step(0.0, now, kDt);
  EXPECT_NEAR(o.cross_track, -0.1, 1e-9);   // 차는 경로 오른쪽 10cm
  EXPECT_NEAR(o.remaining, 0.92, 1e-9);
}

TEST(PathTracker, StatusValues)
{
  PathTracker tr;
  // 차가 경로보다 오른쪽 5cm, 경로가 왼쪽으로 10° 틀어짐
  const double a = 10.0 * M_PI / 180.0;
  tr.set_path({{0.0, 0.05}, {std::cos(a), 0.05 + std::sin(a)}}, std::nullopt, 0.0);
  const TrackerOutput o = tr.step(0.0, std::nullopt, kDt);
  EXPECT_LT(o.cross_track, 0.0);
  EXPECT_NEAR(o.heading_error, -a, 1e-9);
  EXPECT_GT(o.steering_angle, 0.0);
}

// 경로 끝을 지나 연장선 위에 있을 때 목표점은 차 앞 (끝점이 lookahead 보다 뒤에 있어도 뒤를 보지 않음)
TEST(PathTracker, PastEndTargetsAhead)
{
  TrackerConfig cfg;
  cfg.lookahead = 0.25;
  PathTracker tr(cfg);
  PathOptions opt;
  opt.stop_at_end = false;
  tr.set_world_path({{0.0, 0.0}, {1.0, 0.0}}, 0.0, opt);
  const Pose2D car{1.5, 0.02, 0.0};   // 끝점보다 0.5m 앞
  const TrackerOutput o = tr.step(0.1, car, 0.05);
  EXPECT_GT(o.target.x, 0.2);
  EXPECT_NEAR(o.target.y, -0.02, 0.01);
}

// 출처가 바뀌어 이 추종기가 이어받을 때 (control: 차선 → 미션 경로): 직전 출력에서 시작해 급정지·급조향이 없다.
// seed 없이 시작하면 0 에서 가속하므로 첫 틱 속도는 a_max·dt 이하다
TEST(PathTracker, SeedMotionContinuesFromPreviousOutput)
{
  TrackerConfig cfg;
  PathTracker tr(cfg);
  tr.set_world_path(line({0.0, 0.0}, {4.0, 0.0}), 0.0, {false, false, 0.4});
  tr.seed_motion(0.4, 0.1);
  const TrackerOutput o = tr.step(0.0, Pose2D{}, kDt);
  EXPECT_NEAR(o.speed, 0.4, 1e-9);                                  // 같은 속도를 이어감
  EXPECT_NEAR(o.steering_angle, 0.1, cfg.steer_rate * kDt + 1e-9);   // 조향은 변화율 안에서만 움직임

  PathTracker fresh(cfg);
  fresh.set_world_path(line({0.0, 0.0}, {4.0, 0.0}), 0.0, {false, false, 0.4});
  EXPECT_LE(fresh.step(0.0, Pose2D{}, kDt).speed, cfg.a_max * kDt + 1e-9);
}
