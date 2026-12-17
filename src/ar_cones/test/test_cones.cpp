#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "ar_cones/cone_mission.hpp"
#include "ar_cones/cone_view.hpp"
#include "ar_cones/midline.hpp"

using namespace ar_cones;

namespace
{
constexpr double kLidarX = 0.198;     // lidar_points.yaml lidar_x

struct Obstacle
{
  Pt c;
  double r_lidar;   // 라이다 높이 반지름 [m] (점이 찍히는 곳)
  double r_base;    // 바닥 반지름 [m] (부딪힘 판정)
};

// 차(뒷바퀴 축 포즈)에서 0.5° 간격 광선으로 원을 맞힌 점 (base_link). 가림 포함, 3m 밖은 없음
std::vector<Pt> fake_scan(const Pose2D & car, const std::vector<Obstacle> & obs)
{
  std::vector<Pt> out;
  const double c = std::cos(car.yaw), s = std::sin(car.yaw);
  const Pt L{car.x + c * kLidarX, car.y + s * kLidarX};
  for (double a = -M_PI; a < M_PI; a += 0.5 * M_PI / 180.0) {
    const double dx = std::cos(car.yaw + a), dy = std::sin(car.yaw + a);
    double best = 3.0;
    for (const auto & k : obs) {
      const double ox = L.x - k.c.x, oy = L.y - k.c.y;
      const double b = ox * dx + oy * dy, cc = ox * ox + oy * oy - k.r_lidar * k.r_lidar;
      const double disc = b * b - cc;
      if (disc < 0) {continue;}
      const double t = -b - std::sqrt(disc);
      if (t > 0.05 && t < best) {best = t;}
    }
    if (best < 3.0) {
      const Pt w{L.x + best * dx, L.y + best * dy};
      const double wx = w.x - car.x, wy = w.y - car.y;
      out.push_back({c * wx + s * wy, -s * wx + c * wy});
    }
  }
  return out;
}

// 원 중심 → 차체 사각형 거리 − 바닥 반지름 (음수 = 부딪힘)
double clearance(const Pose2D & car, const Obstacle & k)
{
  const double dx = k.c.x - car.x, dy = k.c.y - car.y;
  const double c = std::cos(car.yaw), s = std::sin(car.yaw);
  const double bx = c * dx + s * dy, by = -s * dx + c * dy;
  const double ex = std::max({-kBodyRear - bx, 0.0, bx - kBodyFront});
  const double ey = std::max({-kBodyHalfWidth - by, 0.0, by - kBodyHalfWidth});
  return std::hypot(ex, ey) - k.r_base;
}

// 콘 (라이다 높이 반지름 3.5cm, 바닥 4.5cm)
Obstacle cone(double x, double y) {return {{x, y}, 0.035, 0.045};}

double straight(double) {return 0.0;}
double weave(double x) {return 0.20 * std::sin(2.0 * M_PI * (x - 0.6) / 2.0);}
double shift(double x) {return x < 1.0 ? 0.0 : x > 2.0 ? 0.30 : 0.30 * (1 - std::cos(M_PI * (x - 1.0))) / 2.0;}
double bend(double x) {return x < 1.0 ? 0.0 : 0.35 * (x - 1.0) * (x - 1.0) / 2.0;}   // 점점 왼쪽으로 휘는 협로

// 협로: 가운데 선 yc(x), 반폭 hw, x0~x1 에 간격 dx 로 좌우 콘. stagger: 오른쪽 줄 어긋남, jitter: 콘 위치 흔들기 [m]
struct Layout
{
  std::string name;
  std::function<double(double)> yc;
  double hw, x0, x1, dx, stagger = 0.0, jitter = 0.0;
  std::vector<Obstacle> extra = {};   // 협로 밖 다른 물체
  bool normal = false;                // true: 콘을 중심선에 수직으로 반폭만큼 (무작위 배치). false: y 로만 ±hw
  unsigned seed = 7;                  // 콘 흔들기 난수

  std::vector<Obstacle> obstacles() const
  {
    std::vector<Obstacle> out = extra;
    unsigned seed = this->seed;
    auto rnd = [&]() {seed = seed * 1103515245u + 12345u; return ((seed >> 8) % 10000) / 10000.0 * 2.0 - 1.0;};
    auto side = [&](double x, double sgn) {
      if (!normal) {return Pt{x, yc(x) + sgn * hw};}
      const double th = std::atan((yc(x + 0.01) - yc(x - 0.01)) / 0.02);
      return Pt{x - sgn * hw * std::sin(th), yc(x) + sgn * hw * std::cos(th)};
    };
    for (double x = x0; x <= x1 + 1e-9; x += dx) {
      const Pt l = side(x, 1.0), r = side(x + stagger, -1.0);
      out.push_back(cone(l.x + jitter * rnd(), l.y + jitter * rnd()));
      out.push_back(cone(r.x + jitter * rnd(), r.y + jitter * rnd()));
    }
    return out;
  }
};

std::vector<Layout> layouts()
{
  std::vector<Layout> l{
    {"straight w0.60", straight, 0.30, 0.6, 2.6, 0.4},
    {"straight w0.50", straight, 0.25, 0.6, 2.6, 0.4},
    {"straight w0.44", straight, 0.22, 0.6, 2.6, 0.3},
    {"weave A0.20", weave, 0.28, 0.6, 3.4, 0.35},
    {"shift 0.30", shift, 0.28, 0.6, 3.0, 0.35},
    {"bend", bend, 0.28, 0.6, 2.6, 0.3},
    {"stagger", straight, 0.28, 0.6, 2.6, 0.5, 0.25},
    {"jitter 4cm", straight, 0.28, 0.6, 2.8, 0.35, 0.0, 0.04},
    {"sparse 0.8m", straight, 0.28, 0.6, 3.0, 0.8},
  };
  Layout w{"wall outside", straight, 0.28, 0.6, 2.6, 0.4};
  for (double x = 0.0; x <= 3.0; x += 0.04) {w.extra.push_back({{x, 0.62}, 0.02, 0.02});}   // 협로 옆 벽
  l.push_back(w);
  return l;
}


// 무작위 배치 (작년 대회 기준): 폭 0.50~1.0m, 콘 간격 0.25~0.50m, 엇갈림 0~간격/2, 흔들림 0~3cm.
// 중심선 = 사인파 2개 합 (입구 0.5m 동안 서서히 시작), 가장 급한 곳 반경이 kRandRmin 이상이 되게 진폭을 줄인다
constexpr double kRandRmin = 0.80;
std::vector<Layout> random_layouts(int n)
{
  std::vector<Layout> out;
  unsigned seed = 2026;
  auto u = [&](double a, double b) {seed = seed * 1103515245u + 12345u; return a + (b - a) * ((seed >> 8) % 10000) / 10000.0;};
  for (int k = 0; k < n; ++k) {
    const double a1 = u(-0.4, 0.4), p1 = u(1.2, 4.0), f1 = u(0, 2 * M_PI);
    const double a2 = u(-0.2, 0.2), p2 = u(0.8, 2.0), f2 = u(0, 2 * M_PI);
    const double x0 = 0.6;
    auto shape = [=](double x) {
      const double t = std::clamp((x - x0 + 0.3) / 0.5, 0.0, 1.0), ramp = t * t * (3 - 2 * t);
      return ramp * (a1 * (std::sin(2 * M_PI * x / p1 + f1) - std::sin(2 * M_PI * (x0 - 0.3) / p1 + f1)) +
        a2 * (std::sin(2 * M_PI * x / p2 + f2) - std::sin(2 * M_PI * (x0 - 0.3) / p2 + f2)));
    };
    double kmax = 1e-9;
    for (double x = 0.0; x <= 4.5; x += 0.01) {
      const double d1 = (shape(x + 0.01) - shape(x - 0.01)) / 0.02;
      const double d2 = (shape(x + 0.01) - 2 * shape(x) + shape(x - 0.01)) / 1e-4;
      kmax = std::max(kmax, std::abs(d2) / std::pow(1 + d1 * d1, 1.5));
    }
    const double sc = std::min(1.0, 1.0 / (kRandRmin * kmax));   // 반경이 kRandRmin 보다 작으면 줄임 (근사)
    Layout l;
    l.yc = [=](double x) {return sc * shape(x);};
    l.hw = u(0.25, 0.50);
    l.dx = u(0.25, 0.50);
    l.stagger = u(0.0, 0.5) * l.dx;
    l.jitter = u(0.0, 0.03);
    l.x0 = x0;
    l.x1 = 3.6;
    l.normal = true;
    l.seed = 7 + k;
    char nm[80];
    std::snprintf(nm, sizeof(nm), "rand%03d w%.2f dx%.2f", k, 2 * l.hw, l.dx);
    l.name = nm;
    out.push_back(l);
  }
  return out;
}

// 곡률 구간 [(길이, 곡률)] → 중심선 y(x). 차(원점) 앞 x0 까지 직선, 구간들, 끝나고 1.5m 직선.
// 방향이 ±90° 안이라 x 가 늘기만 한다. x_end: 마지막 구간이 끝나는 x
std::function<double(double)> centerline(const std::vector<std::pair<double, double>> & segs, double x0, double & x_end)
{
  auto xs = std::make_shared<std::vector<double>>(), ys = std::make_shared<std::vector<double>>();
  double x = -1.0, y = 0.0, th = 0.0;
  const double ds = 0.005;
  auto run = [&](double len, double k) {
    for (double t = 0.0; t < len; t += ds) {
      xs->push_back(x); ys->push_back(y);
      th += k * ds;
      x += std::cos(th) * ds;
      y += std::sin(th) * ds;
    }
  };
  run(x0 + 1.0, 0.0);
  for (const auto & sg : segs) {run(sg.first, sg.second);}
  x_end = x;
  run(1.5, 0.0);
  xs->push_back(x); ys->push_back(y);
  return [xs, ys](double q) {
    const auto & X = *xs; const auto & Y = *ys;
    if (q <= X.front()) {return Y.front();}
    if (q >= X.back()) {   // 끝 너머는 마지막 방향으로 연장
      const size_t n = X.size();
      return Y[n - 1] + (q - X[n - 1]) * (Y[n - 1] - Y[n - 2]) / std::max(X[n - 1] - X[n - 2], 1e-9);
    }
    const size_t i = static_cast<size_t>(std::upper_bound(X.begin(), X.end(), q) - X.begin());
    const double u = (q - X[i - 1]) / std::max(X[i] - X[i - 1], 1e-9);
    return Y[i - 1] + u * (Y[i] - Y[i - 1]);
  };
}

// 종류별 무작위 배치. 협로 길이 3~8m, 폭 0.50~1.0m, 콘 간격 0.25~0.50m, 엇갈림 0~간격/2, 흔들림 0~3cm, 방향 ±60° 안
//   straight: 직선
//   arc:      직선 진입 → 한 방향 원호 (반경 0.8~3.0m, 15~60°) → 직선. 변곡점 없음
//   s:        방향이 번갈아 바뀌는 원호 2~3개 (반경 0.8~2.5m, 15~40°), 절반은 원호 사이 직선 없이 곡률이 바로 뒤집힌다
std::vector<Layout> family_layouts(const std::string & fam, int n)
{
  std::vector<Layout> out;
  unsigned seed = 4242u + static_cast<unsigned>(fam.size()) * 977u + static_cast<unsigned>(fam[0]);
  auto u = [&](double a, double b) {seed = seed * 1103515245u + 12345u; return a + (b - a) * ((seed >> 8) % 10000) / 10000.0;};
  const double x0 = 0.6, lim = 60.0 * M_PI / 180.0;
  for (int k = 0; k < n; ++k) {
    const double L = u(3.0, 8.0);
    std::vector<std::pair<double, double>> segs;
    char desc[64] = "";
    double used = 0.0;
    if (fam == "arc") {
      const double lead = u(0.3, 1.5), R = u(0.8, 3.0), th = u(15.0, 60.0) * M_PI / 180.0, sg = u(0, 1) < 0.5 ? 1 : -1;
      segs = {{lead, 0.0}, {R * th, sg / R}};
      used = lead + R * th;
      std::snprintf(desc, sizeof(desc), " R%.1f %+.0f°", R, sg * th * 180 / M_PI);
    } else if (fam == "s") {
      const int na = u(0, 1) < 0.5 ? 2 : 3;
      const bool gap = u(0, 1) < 0.5;
      double sg = u(0, 1) < 0.5 ? 1 : -1, head = 0.0, rmin = 9.0;
      const double lead = u(0.3, 1.0);
      segs.push_back({lead, 0.0});
      used = lead;
      for (int a = 0; a < na; ++a) {
        const double R = u(0.8, 2.5);
        double th = u(15.0, 40.0) * M_PI / 180.0;
        if (a > 0) {th = std::max(th, std::abs(head) + 10.0 * M_PI / 180.0);}   // 반대쪽으로 실제로 꺾이게
        th = std::min(th, lim - sg * head);   // 꺾은 뒤 방향이 ±60° 안
        segs.push_back({R * th, sg / R});
        used += R * th;
        head += sg * th;
        rmin = std::min(rmin, R);
        if (gap && a + 1 < na) {const double g = u(0.1, 0.4); segs.push_back({g, 0.0}); used += g;}
        sg = -sg;
      }
      std::snprintf(desc, sizeof(desc), " %d호 R≥%.1f%s", na, rmin, gap ? "" : " 바로반전");
    }
    if (L > used) {segs.push_back({L - used, 0.0});}
    Layout l;
    double x_end = 0.0;
    l.yc = centerline(segs, x0, x_end);
    l.hw = u(0.25, 0.50);
    l.dx = u(0.25, 0.50);
    l.stagger = u(0.0, 0.5) * l.dx;
    l.jitter = u(0.0, 0.03);
    l.x0 = x0;
    l.x1 = x_end;
    l.normal = true;
    l.seed = 11 + k;
    char nm[120];
    std::snprintf(nm, sizeof(nm), "%s%03d w%.2f dx%.2f L%.1f%s", fam.c_str(), k, 2 * l.hw, l.dx, L, desc);
    l.name = nm;
    out.push_back(l);
  }
  return out;
}

// 시작 자세 (협로 입구 0.6m 앞): 옆으로 y [m], 틀어짐 yaw [deg]
struct Start
{
  double y, yaw;
};
const std::vector<Start> kStarts{{0, 0}, {0.08, 0}, {-0.08, 0}, {0, 15}, {0, -15}, {0.06, -12}, {-0.06, 12}, {0, 25},
  {0, -25}};

struct SimOpt
{
  double lookahead = 0.35;   // 시험 최소값 (실차 cones.yaml 0.35)
  double steer_scale = 1.2;  // 명령 조향 배율 (시험 최소 1.2, 실차 1.4)
  double speed = 0.2;
  double plant_gain = 1.0;   // 실제 조향 = 명령 × 이 값 (1 보다 작으면 차가 덜 꺾임)
  double delay = 0.0;        // 지연 보정에 쓰는 값 [s] (시뮬 실제 지연은 0.1)
  double plant_rate = 0.0;   // 실제 서보 조향 변화율 한계 [rad/s] (0 = 없음). bag 추정 약 1.5
  double odom_yaw_scale = 1.0;   // 노드가 받는 odom 요 변화 = 실제 × 이 값 (bag: 0.84~1.16, 자이로 대비)
  double k_gain = 1.0;       // path_tracker.k_gain
  double steer_rate = 1.6;   // path_tracker.steer_rate [rad/s]
  double noise = 0.01;       // 라이다 점 잡음 [m] (균일 ±)
  MidlineConfig box;
};

struct SimResult
{
  double min_clear = 1e9;
  bool escaped = false;      // 협로 구간에서 차(뒷바퀴 축)가 콘 줄 밖으로 나감
  bool reached = false;      // 협로 끝 + 0.4m 까지 감
  Pose2D car;
  bool ok() const {return min_clear > 0.0 && !escaped && reached;}
};

// 20Hz 제어, 10Hz 스캔, 명령 지연 2틱(100ms), 뒷바퀴 축 자전거 모델 (wheelbase 0.20), k_gain 1, steer_scale 1
SimResult simulate(const Layout & l, const Start & st, const SimOpt & so = SimOpt(), bool trace = false)
{
  const auto obs = l.obstacles();
  TrackerConfig tc;
  tc.speed = so.speed;
  tc.lookahead = so.lookahead;
  tc.k_gain = so.k_gain;
  tc.steer_rate = so.steer_rate;
  tc.steer_scale = so.steer_scale;
  ConeMission m(8, so.speed, so.box, tc);
  m.set_delay(so.delay);
  m.on_state(8, true);
  unsigned seed = 1;
  auto rnd = [&]() {seed = seed * 1103515245u + 12345u; return ((seed >> 8) % 10000) / 10000.0 * 2.0 - 1.0;};
  Pose2D car{0.0, st.y, st.yaw * M_PI / 180.0};
  SimResult r;
  std::deque<std::pair<double, double>> q(2, {0.0, 0.0});
  Pose2D odo = car;      // 노드가 받는 odom 포즈
  double wheel = 0.0;    // 실제 바퀴 조향각
  const double dt = 0.05, x_end = l.x1 + 0.4;
  for (int i = 0; i * dt < 40.0; ++i) {
    const double t = i * dt;
    if (i % 2 == 0) {
      auto pts = fake_scan(car, obs);
      for (auto & p : pts) {p.x += so.noise * rnd(); p.y += so.noise * rnd();}
      const Midline ml = m.on_scan(pts, odo, t);
      if (trace) {
        std::printf("t=%.2f car=(%.2f,%.2f,%.0f°) phase=%d pts=%zu path_end=(%.2f,%.2f) width=%.2f\n", t, car.x,
          car.y, car.yaw * 180 / M_PI, static_cast<int>(m.phase()), ml.points.size(),
          ml.path.empty() ? 0.0 : ml.path.back().x, ml.path.empty() ? 0.0 : ml.path.back().y, ml.width);
      }
    }
    const MissionOutput o = m.step(t, odo, dt);
    q.push_back({o.cmd.speed, o.cmd.steering_angle});
    const auto [v, d] = q.front();
    q.pop_front();
    const double ds = so.plant_rate > 0.0 ? so.plant_rate * dt : 1e9;
    wheel = std::clamp(d * so.plant_gain, wheel - ds, wheel + ds);   // 서보
    const double w = v * std::tan(wheel) / 0.20;
    car.x += v * std::cos(car.yaw) * dt;
    car.y += v * std::sin(car.yaw) * dt;
    car.yaw += w * dt;
    odo.yaw += w * so.odom_yaw_scale * dt;                            // 노드가 받는 odom (요 오차)
    odo.x += v * std::cos(odo.yaw) * dt;
    odo.y += v * std::sin(odo.yaw) * dt;
    for (const auto & k : obs) {r.min_clear = std::min(r.min_clear, clearance(car, k));}
    if (car.x >= l.x0 && car.x <= l.x1) {
      // 수직 배치면 y 방향 반폭은 hw / cos(기울기)
      const double sl = l.normal ? (l.yc(car.x + 0.01) - l.yc(car.x - 0.01)) / 0.02 : 0.0;
      if (std::abs(car.y - l.yc(car.x)) > l.hw * std::sqrt(1.0 + sl * sl) + l.jitter) {r.escaped = true;}
    }
    if (trace && (r.min_clear < 0 || r.escaped)) {
      std::printf("FAIL t=%.2f car=(%.2f,%.2f,%.0f°) clear=%.3f escaped=%d\n", t, car.x, car.y,
        car.yaw * 180 / M_PI, r.min_clear, r.escaped);
      trace = false;
    }
    if (car.x > x_end) {r.reached = true; break;}
  }
  r.car = car;
  return r;
}

// 시뮬 설정을 환경 변수로 (SIM_GAIN 차 조향 배율, SIM_V, SIM_LD, SIM_SS, SIM_DELAY, SIM_SMOOTH, SIM_SPLINE, SIM_STR*, SIM_GATE)
void env_opts(SimOpt & so)
{
  if (std::getenv("SIM_GAIN")) {so.plant_gain = std::atof(std::getenv("SIM_GAIN"));}   // 실제 조향 배율 바꿔 보기
  if (std::getenv("SIM_V")) {so.speed = std::atof(std::getenv("SIM_V"));}
  if (std::getenv("SIM_LD")) {so.lookahead = std::atof(std::getenv("SIM_LD"));}
  if (std::getenv("SIM_SS")) {so.steer_scale = std::atof(std::getenv("SIM_SS"));}
  if (std::getenv("SIM_PSR")) {so.plant_rate = std::atof(std::getenv("SIM_PSR"));}
  if (std::getenv("SIM_OYS")) {so.odom_yaw_scale = std::atof(std::getenv("SIM_OYS"));}
  if (std::getenv("SIM_KG")) {so.k_gain = std::atof(std::getenv("SIM_KG"));}
  if (std::getenv("SIM_SR")) {so.steer_rate = std::atof(std::getenv("SIM_SR"));}
  if (std::getenv("SIM_DELAY")) {so.delay = std::atof(std::getenv("SIM_DELAY"));}
  if (std::getenv("SIM_SMOOTH")) {so.box.gate_smooth = std::atof(std::getenv("SIM_SMOOTH"));}
  if (std::getenv("SIM_SPLINE")) {so.box.spline_step = std::atof(std::getenv("SIM_SPLINE"));}
  if (std::getenv("SIM_STR")) {so.box.straighten = std::atof(std::getenv("SIM_STR"));}
  if (std::getenv("SIM_STR_M")) {so.box.straighten_margin = std::atof(std::getenv("SIM_STR_M"));}
  if (std::getenv("SIM_STR_D")) {so.box.straighten_max_dev = std::atof(std::getenv("SIM_STR_D"));}
  if (std::getenv("SIM_GMAX")) {so.box.gate_max_w = std::atof(std::getenv("SIM_GMAX"));}
  if (std::getenv("SIM_GATE")) {so.box.use_gate = std::atoi(std::getenv("SIM_GATE")) != 0;}
}

// 콘 하나를 점 5개(폭 4cm)로
void add_cone_points(std::vector<Pt> & raw, double x, double y)
{
  for (int i = -2; i <= 2; ++i) {raw.push_back({x, y + 0.01 * i});}
}
}  // namespace

TEST(Points, BoxAndBody)
{
  // 상자 밖 2개, 차체 안 2개 버림
  const auto f = filter_points({{0.5, 0.0}, {2.0, 0.0}, {0.5, -0.9}, {0.1, 0.0}, {0.2, -0.1}, {0.1, 0.15}},
    MidlineConfig());
  EXPECT_EQ(f.size(), 2u);
}

// 협로 안에 튄 점 1~2개: 장애물로 안 쓰고 중심선도 안 밀린다
TEST(Midline, ClusterDropsIsolatedNoise)
{
  std::vector<Pt> raw;
  for (double x : {0.4, 0.8, 1.2}) {
    add_cone_points(raw, x, 0.28);
    add_cone_points(raw, x, -0.28);
  }
  raw.push_back({0.6, 0.12});                     // 튄 점 1개 (중심에서 12cm 왼쪽)
  raw.push_back({1.0, -0.10});                    // 튄 점 1개
  const auto m = plan_midline(raw, MidlineConfig());
  EXPECT_EQ(m.clusters.size(), 6u);
  EXPECT_EQ(m.noise.size(), 2u);
  EXPECT_EQ(m.points.size(), 30u);
  for (const auto & p : m.path) {EXPECT_NEAR(p.y, 0.0, 0.02);}

  MidlineConfig off;
  off.cluster_min = 1;                            // 끄면 튄 점이 중심을 민다 (예전 동작)
  const auto m0 = plan_midline(raw, off);
  EXPECT_TRUE(m0.noise.empty());
  double worst = 0.0;
  for (const auto & p : m0.path) {worst = std::max(worst, std::abs(p.y));}
  EXPECT_GT(worst, 0.05);
}

// 상자 끝에 걸친 콘 (점 2개만 상자 안): 덩어리는 상자 밖까지 보고 판단하므로 노이즈로 버리지 않는다
TEST(Midline, ClusterKeepsConeOnBoxEdge)
{
  std::vector<Pt> raw;
  for (int i = 0; i < 5; ++i) {raw.push_back({0.6, 0.48 + 0.01 * i});}   // y 0.48~0.52, 상자(0.50) 안은 3개
  for (int i = 0; i < 5; ++i) {raw.push_back({0.8, 0.49 + 0.01 * i});}   // 상자 안 2개
  const auto m = plan_midline(raw, MidlineConfig());
  EXPECT_TRUE(m.noise.empty());
  EXPECT_EQ(m.points.size(), 5u);
  EXPECT_EQ(m.clusters.size(), 2u);
}

// 차 옆 콘 (점 1~2개만 찍힘): 점이 적어도 장애물로 남긴다
TEST(Midline, ClusterKeepsSparseConeBesideCar)
{
  std::vector<Pt> raw{{0.10, 0.30}, {0.11, 0.31}, {0.12, -0.30}};
  const auto m = plan_midline(raw, MidlineConfig());
  EXPECT_TRUE(m.noise.empty());
  EXPECT_EQ(m.points.size(), 3u);
}

TEST(Midline, NoPointsNoPath)
{
  const auto m = plan_midline({}, MidlineConfig());
  EXPECT_TRUE(m.path.empty());
}

TEST(Midline, CenterOfShiftedCorridor)
{
  std::vector<Pt> raw;
  for (double x : {0.4, 0.8, 1.2}) {
    add_cone_points(raw, x, 0.38);
    add_cone_points(raw, x, -0.18);
  }
  const auto m = plan_midline(raw, MidlineConfig());
  ASSERT_GE(m.path.size(), 5u);
  EXPECT_NEAR(m.path.back().y, 0.10, 0.01);   // (0.36 + −0.16) / 2 쯤 (콘 점 안쪽 끝 기준)
  // 폭은 협로를 가로지르는 콘 짝(대각선 짝 포함, gate_max_w 까지)의 평균이라, 콘 간격 0.4m 에서는 직각 폭 0.52 보다
  // 크게 나온다 (현재 코드 기준 0.633). 의도한 동작: 대각선 짝까지 넣어 곡선에서 넓어지는 폭을 반영한다.
  // 직각 폭만 쓰면 곡선에서 오히려 불안했다 (실차). 이 값은 한 줄만 보일 때 반 폭으로만 쓴다 (PR #8)
  EXPECT_NEAR(m.width, 0.63, 0.03);
}

TEST(Midline, OneSideUsesLastWidth)
{
  std::vector<Pt> raw;
  add_cone_points(raw, 0.4, 0.28);
  add_cone_points(raw, 0.4, -0.28);
  add_cone_points(raw, 1.0, 0.28);   // 앞쪽은 왼쪽 줄만 보임
  const auto m = plan_midline(raw, MidlineConfig());
  EXPECT_NEAR(m.path.back().y, 0.0, 0.02);
}

// 정면 한가운데 콘 (cones_1110_195108 19.8초) 이나 앞을 가로지른 점: 서지 않고 경로가 끝까지 이어진다
TEST(Midline, NeverStopsAlwaysPath)
{
  std::vector<Pt> raw;
  add_cone_points(raw, 0.10, 0.25);
  add_cone_points(raw, 0.10, -0.25);
  add_cone_points(raw, 0.45, 0.00);    // 정면
  add_cone_points(raw, 0.70, -0.20);
  const auto m = plan_midline(raw, MidlineConfig());
  ASSERT_GE(m.path.size(), 2u);
  // 정면 콘(0.45)과 마지막 콘(0.70) 너머까지. 짧은 경로 늘이기를 extend_max_len 0.6m 까지로 줄여 끝은 x≈0.79 (PR #8 리뷰 #9,
  // 예전 1.5m 일 때는 0.85 를 넘었다)
  EXPECT_GT(m.path.back().x, 0.75);

  std::vector<Pt> across;              // 앞을 가로지른 점 줄 (예전엔 벽으로 보고 정지)
  for (double y = -0.4; y <= 0.4; y += 0.02) {across.push_back({0.30, y});}
  add_cone_points(across, 0.6, 0.28);
  add_cone_points(across, 0.6, -0.28);
  const auto w = plan_midline(across, MidlineConfig());
  ASSERT_GE(w.path.size(), 2u);
  EXPECT_GT(w.path.back().x, 0.6);
}

// 콘쌍이 없고 한 줄만 보일 때: 줄 방향에 수직으로, 차가 있는 쪽(협로 안쪽)으로 반 폭. 반 폭은 최근에 잰 폭
// 심한 곡선에서 바깥(왼쪽) 줄이 차 앞을 오른쪽으로 가로질러도, y 부호가 아니라 줄 방향 기준이라 콘을 관통하지 않는다
TEST(Midline, OneRowOffsetsPerpendicularTowardCar)
{
  std::vector<Pt> raw;
  // 오른쪽으로 휘는 왼쪽 줄 (같은 줄 콘끼리는 콘쌍 조건에 안 걸리는 배치). 맨 앞 콘은 y 가 음수
  const std::vector<Pt> row{{0.30, 0.30}, {0.60, 0.24}, {0.88, 0.12}, {1.12, -0.04}};
  for (const auto & c : row) {add_cone_points(raw, c.x, c.y);}
  MidlineConfig cfg;
  cfg.gate_smooth = 0.0;
  cfg.spline_step = 0.0;
  const auto m = plan_midline(raw, cfg, {}, 0.56);   // 최근에 잰 협로 폭 0.56 → 반 폭 0.28
  ASSERT_EQ(m.gates.size(), row.size());
  for (size_t i = 0; i < row.size(); ++i) {
    // 각 점은 자기 콘에서 반 폭만큼, 그리고 모든 콘에서 0.2m 이상 떨어져야 한다 (콘 위로 경로가 지나가지 않게)
    EXPECT_NEAR(std::hypot(m.gates[i].x - row[i].x, m.gates[i].y - row[i].y), 0.28, 0.02);
    for (const auto & c : row) {EXPECT_GT(std::hypot(m.gates[i].x - c.x, m.gates[i].y - c.y), 0.20);}
  }
  // 줄 맨 앞 (1.12, −0.04) 은 y 가 음수지만 왼쪽 줄이다: 예전처럼 y 부호로 옮기면 왼쪽(+y)으로 가 줄 바깥이 된다
  EXPECT_LT(m.gates.back().y, -0.15);
}

// 콘 하나만 보이면 차 정면 방향을 줄 방향으로 보고, 차가 있는 쪽으로 반 폭
TEST(Midline, OneConeOffsetsTowardCar)
{
  std::vector<Pt> raw;
  add_cone_points(raw, 0.6, 0.20);
  MidlineConfig cfg;
  cfg.gate_smooth = 0.0;
  cfg.spline_step = 0.0;
  const auto m = plan_midline(raw, cfg, {}, 0.50);
  ASSERT_EQ(m.gates.size(), 1u);
  EXPECT_NEAR(m.gates[0].x, 0.6, 0.01);
  EXPECT_NEAR(m.gates[0].y, -0.05, 0.01);
}

// 콘쌍을 만들면 그 폭을 잰다 (ConeMission 이 기억해 한 줄만 보일 때 쓴다)
TEST(Midline, MeasuresPairWidth)
{
  std::vector<Pt> raw;
  add_cone_points(raw, 0.4, 0.28);
  add_cone_points(raw, 0.4, -0.28);
  EXPECT_NEAR(plan_midline(raw, MidlineConfig()).width, 0.56, 0.01);   // 콘 덩어리 중심 사이
}

// 심한 곡선: 왼쪽(바깥) 줄이 차 앞을 오른쪽으로 가로질러 같은 줄 이웃 콘이 좌우로 벌어져 보인다.
// 가까운 콘에서 시작해 줄을 이으면 같은 줄로 판정돼 쌍이 되지 않는다 (같은 줄 콘 사이 게이트로 경로가 콘을 관통하지 않게)
TEST(Midline, DoesNotPairConesOfSameRow)
{
  std::vector<Pt> raw;
  const std::vector<Pt> left{{0.10, 0.32}, {0.42, 0.30}, {0.70, 0.15}, {0.90, -0.12}};   // 오른쪽으로 휘며 앞을 가로지름
  const std::vector<Pt> right{{0.10, -0.30}, {0.38, -0.36}};                             // 안쪽 줄은 가까운 것만 보임
  for (const auto & c : left) {add_cone_points(raw, c.x, c.y);}
  for (const auto & c : right) {add_cone_points(raw, c.x, c.y);}
  MidlineConfig on;
  on.gate_smooth = 0.0;
  MidlineConfig off = on;
  off.pair_rows = false;
  auto same_row_gate = [&](const Midline & m) {   // 왼쪽 줄 이웃 콘 (0.70,0.15)-(0.90,-0.12) 사이 게이트가 있나 (폭 0.34)
    for (const auto & g : m.gates) {if (std::abs(g.x - 0.80) < 0.03 && std::abs(g.y - 0.015) < 0.03) {return true;}}
    return false;
  };
  EXPECT_TRUE(same_row_gate(plan_midline(raw, off)));    // 예전 규칙: 같은 줄 콘을 쌍으로 묶는다
  const auto m = plan_midline(raw, on);
  EXPECT_FALSE(same_row_gate(m));
  ASSERT_FALSE(m.gates.empty());
  for (const auto & g : m.gates) {   // 남은 게이트는 모두 콘에서 떨어져 있다
    for (const auto & c : left) {EXPECT_GT(std::hypot(g.x - c.x, g.y - c.y), 0.15);}
  }
}

// 실패 bag 1112_172213 6.37초: 콘 2개(왼쪽 가까이, 오른쪽 앞)로 짧은 경로가 생기고, 그 너머 직선 연장이 오른쪽 앞 콘을
// 15cm 옆으로 지나가 차가 걸렸다. 경로를 상자 끝까지 늘인 뒤 펴기를 하면 그 콘에서도 간격을 둔다
TEST(Midline, ExtendedPathKeepsClearanceBeyondEnd)
{
  std::vector<Pt> raw;
  add_cone_points(raw, 0.45, 0.28);
  add_cone_points(raw, 0.85, -0.15);
  MidlineConfig cfg;   // 실차 yaml 과 같게
  cfg.gate_max_w = 1.2; cfg.gate_smooth = 0.0; cfg.straighten = 0.01; cfg.straighten_margin = 0.10;
  cfg.pair_rows = false;   // 실차 그 장면은 콘쌍이 생겼다 (폭 0.54). 여기선 경로 연장만 본다
  const auto m = plan_midline(raw, cfg);
  ASSERT_GE(m.path.size(), 2u);
  EXPECT_GT(m.path.back().x, 1.1);   // 상자 끝(1.2m) 근처까지 이어진다
  double near = 1e9;
  for (const auto & p : m.path) {near = std::min(near, std::hypot(p.x - 0.85, p.y + 0.15));}
  EXPECT_GT(near, 0.18);             // 오른쪽 앞 콘에서 차 반폭 + 콘 반지름 이상
}

TEST(ConeMission, IdleUnlessMyMissionAndDriving)
{
  ConeMission m(8, 0.2, MidlineConfig(), TrackerConfig());
  m.on_state(7, true);
  EXPECT_FALSE(m.step(0.0, Pose2D{}, 0.05).active);
  m.on_state(8, false);
  EXPECT_FALSE(m.step(0.0, Pose2D{}, 0.05).active);
  m.on_state(8, true);
  EXPECT_TRUE(m.step(0.0, Pose2D{}, 0.05).active);
}

TEST(ConeMission, StopsWhenScansStop)
{
  ConeMission m(8, 0.2, MidlineConfig(), TrackerConfig());
  m.on_state(8, true);
  m.on_scan({}, Pose2D{}, 0.0);
  double v = 0.0;
  for (int i = 0; i < 10; ++i) {v = m.step(0.05 * i, Pose2D{}, 0.05).cmd.speed;}
  EXPECT_GT(v, 0.1);                     // 직진 출발
  for (int i = 10; i < 40; ++i) {v = m.step(0.05 * i, Pose2D{}, 0.05).cmd.speed;}
  EXPECT_DOUBLE_EQ(v, 0.0);              // 스캔 끊김 → 정지
}

// 폐루프: 배치 10 × 시작 자세 9 (옆 ±8cm, 틀어짐 ±25°까지). 부딪힘·협로 이탈 없이 끝까지 가야 성공.
// 알려진 실패 1: stagger + 25° 왼쪽으로 틀어진 시작 (아래 Known 참고)
//
// 배포 설정(cones.yaml)·실측 조향(명령의 0.9 배)·대회 속도 0.8 m/s 로 돈다 (PR #8). 값을 바꿔 볼 때는 환경 변수 (env_opts)
// (11-13 기준 'stagger' yaw −25° 1회 실패, 최소 여유 +4.8cm)
TEST(ConeSim, AllLayoutsAllStarts)
{
  SimOpt so;
  so.speed = 0.8;
  so.lookahead = 0.4;          // cones.yaml path_tracker
  so.k_gain = 1.0;
  so.steer_scale = 1.6;
  so.plant_gain = 0.9;         // bag 로 잰 실제 조향 = 명령 × 0.85~0.94
  so.box.gate_max_w = 1.2;     // cones.yaml
  so.box.straighten = 0.01;
  so.box.straighten_margin = 0.10;
  so.box.straighten_max_dev = 0.20;
  env_opts(so);
  int fails = 0;
  double mn = 1e9;
  for (const auto & l : layouts()) {
    for (const auto & st : kStarts) {
      const SimResult r = simulate(l, st, so);
      mn = std::min(mn, r.min_clear);
      if (!r.ok()) {
        ++fails;
        std::printf("실패: %-15s 시작 y%+.2f yaw%+3.0f → 여유 %.1fcm 이탈 %d 도착 %d\n", l.name.c_str(), st.y, st.yaw,
          r.min_clear * 100, r.escaped, r.reached);
      }
    }
  }
  std::printf("배치 %zu × 시작 %zu: 실패 %d, 최소 여유 %.1fcm\n", layouts().size(), kStarts.size(), fails, mn * 100);
  EXPECT_LE(fails, 1);
}

// 무작위 배치 (SIM_RAND=개수): 실제 배치를 모르므로 폭·간격·휨을 범위 안에서 뽑아 실패율을 본다.
// 노란 상자는 현장처럼 배치마다 반폭 + 0.15m. 다른 설정은 env_opts (SIM_V, SIM_SS, SIM_STR ...)
TEST(ConeSim, Random)
{
  const char * e = std::getenv("SIM_RAND");
  if (!e) {GTEST_SKIP();}
  SimOpt base;
  env_opts(base);
  const bool verbose = std::getenv("SIM_VERBOSE") != nullptr;
  // SIM_FAMILY: 쉼표로 (straight, arc, s, sine). 비우면 straight,arc,s. sine = 예전 사인파 합 배치
  std::string fams = std::getenv("SIM_FAMILY") ? std::getenv("SIM_FAMILY") : "straight,arc,s";
  int all_f15 = 0, all_n15 = 0;
  for (size_t p = 0; p <= fams.size(); ) {
    const size_t q = std::min(fams.find(',', p), fams.size());
    const std::string fam = fams.substr(p, q - p);
    p = q + 1;
    if (fam.empty()) {continue;}
    const auto ls = fam == "sine" ? random_layouts(std::atoi(e)) : family_layouts(fam, std::atoi(e));
    int fails = 0, n = 0, f15 = 0, n15 = 0;
    std::vector<double> clear15;   // ±15° 이내 시작의 콘 최소 여유 (실패는 -1m)
    for (const auto & l : ls) {
      SimOpt so = base;
      const double extra = std::getenv("SIM_BOXM") ? std::atof(std::getenv("SIM_BOXM")) : 0.15;   // 상자 = 반폭 + 이 값
      so.box.y_left = so.box.y_right = l.hw + extra;
      for (const auto & st : kStarts) {
        const SimResult r = simulate(l, st, so);
        ++n;
        fails += !r.ok();
        if (std::abs(st.yaw) <= 15.0) {++n15; f15 += !r.ok(); clear15.push_back(r.ok() ? r.min_clear : -1.0);}
        if (!r.ok() && verbose) {
          std::printf("실패: %s 시작 y%+.2f yaw%+3.0f → 여유 %.1fcm 이탈 %d 도착 %d\n", l.name.c_str(), st.y, st.yaw,
            r.min_clear * 100, r.escaped, r.reached);
        }
      }
    }
    std::sort(clear15.begin(), clear15.end());
    const auto pct = [&](double qq) {return clear15.empty() ? 0.0 : clear15[static_cast<size_t>(qq * (clear15.size() - 1))];};
    std::printf("[%-8s] ±15° 이내 %d회 중 실패 %d, 콘 여유 하위5%% %.1fcm 중앙값 %.1fcm (±25° 포함 %d회 중 실패 %d)\n",
      fam.c_str(), n15, f15, pct(0.05) * 100, pct(0.5) * 100, n, fails);
    all_f15 += f15; all_n15 += n15;
  }
  std::printf("합계 ±15° 이내 %d회 중 실패 %d\n", all_n15, all_f15);
}

// 실제 콘 배치 (bag 에서 복원한 지도 파일: 첫 줄 "시작x 시작y 시작yaw 목표거리", 다음 줄부터 "콘x 콘y").
// 협로 경계를 모르므로 성공 = 콘에 안 닿고 목표 거리만큼 감. 시작 자세는 실제 시작에서 옆 ±5cm, 틀어짐 ±8°
struct MapRun {double min_clear = 1e9; bool reached = false; bool ok() const {return min_clear > 0.0 && reached;}};
MapRun simulate_map(const std::string & file, double dy, double dyaw, const SimOpt & so)
{
  std::FILE * f = std::fopen(file.c_str(), "r");
  if (!f) {return {};}
  double sx, sy, syaw, goal;
  if (std::fscanf(f, "%lf %lf %lf %lf", &sx, &sy, &syaw, &goal) != 4) {std::fclose(f); return {};}
  std::vector<Obstacle> obs;
  double cx, cy;
  while (std::fscanf(f, "%lf %lf", &cx, &cy) == 2) {obs.push_back(cone(cx, cy));}
  std::fclose(f);
  TrackerConfig tc;
  tc.speed = so.speed; tc.lookahead = so.lookahead; tc.k_gain = so.k_gain; tc.steer_rate = so.steer_rate;
  tc.steer_scale = so.steer_scale;
  ConeMission m(8, so.speed, so.box, tc);
  m.set_delay(so.delay);
  m.on_state(8, true);
  unsigned seed = 3;
  auto rnd = [&]() {seed = seed * 1103515245u + 12345u; return ((seed >> 8) % 10000) / 10000.0 * 2.0 - 1.0;};
  Pose2D car{sx - std::sin(syaw) * dy, sy + std::cos(syaw) * dy, syaw + dyaw * M_PI / 180.0};
  Pose2D odo = car;
  double wheel = 0.0, travel = 0.0;
  std::deque<std::pair<double, double>> q(2, {0.0, 0.0});
  MapRun r;
  const double dt = 0.05;
  for (int i = 0; i * dt < 30.0; ++i) {
    const double t = i * dt;
    if (i % 2 == 0) {
      auto pts = fake_scan(car, obs);
      for (auto & p : pts) {p.x += so.noise * rnd(); p.y += so.noise * rnd();}
      m.on_scan(pts, odo, t);
    }
    const MissionOutput o = m.step(t, odo, dt);
    q.push_back({o.cmd.speed, o.cmd.steering_angle});
    const auto [v, d] = q.front();
    q.pop_front();
    const double ds = so.plant_rate > 0.0 ? so.plant_rate * dt : 1e9;
    wheel = std::clamp(d * so.plant_gain, wheel - ds, wheel + ds);
    const double w = v * std::tan(wheel) / 0.20;
    car.x += v * std::cos(car.yaw) * dt; car.y += v * std::sin(car.yaw) * dt; car.yaw += w * dt;
    odo.yaw += w * so.odom_yaw_scale * dt; odo.x += v * std::cos(odo.yaw) * dt; odo.y += v * std::sin(odo.yaw) * dt;
    travel += std::abs(v) * dt;
    for (const auto & k : obs) {
      const double c = clearance(car, k);
      if (c < 0.0 && r.min_clear >= 0.0 && std::getenv("SIM_TRACE")) {
        std::printf("    부딪힘 t=%.2f 이동 %.2fm 차=(%.2f,%.2f,%.0f°) 콘=(%.2f,%.2f) 단계=%d 명령조향=%+.3f 바퀴=%+.3f\n", t, travel,
          car.x, car.y, car.yaw * 180 / M_PI, k.c.x, k.c.y, static_cast<int>(o.phase), d, wheel);
      }
      r.min_clear = std::min(r.min_clear, c);
    }
    if (travel >= goal) {r.reached = true; break;}
  }
  return r;
}

// SIM_MAPS="지도1,지도2,..." : 실제 배치마다 시작 자세 9개 (옆 0·±5cm × 틀어짐 0·±8°)
TEST(ConeSim, RealMap)
{
  const char * e = std::getenv("SIM_MAPS");
  if (!e) {GTEST_SKIP();}
  SimOpt so;
  env_opts(so);
  const bool verbose = std::getenv("SIM_VERBOSE") != nullptr;
  std::string maps(e);
  int fails = 0, n = 0;
  double mn = 1e9;
  for (size_t p = 0; p <= maps.size(); ) {
    const size_t q = std::min(maps.find(',', p), maps.size());
    const std::string file = maps.substr(p, q - p);
    p = q + 1;
    if (file.empty()) {continue;}
    int ff = 0;
    double fm = 1e9;
    for (double dy : {0.0, 0.05, -0.05}) {
      for (double dyaw : {0.0, 8.0, -8.0}) {
        const MapRun r = simulate_map(file, dy, dyaw, so);
        ++n; ff += !r.ok(); fm = std::min(fm, r.min_clear);
      }
    }
    fails += ff; mn = std::min(mn, fm);
    if (verbose) {std::printf("  %s: 9회 중 실패 %d, 최소 여유 %.1fcm\n", file.c_str(), ff, fm * 100);}
  }
  std::printf("실제 배치 %d회 중 실패 %d, 최소 여유 %.1fcm\n", n, fails, mn * 100);
}

// 민감도 (SIM_SWEEP=1): Ld·속도·실제 조향 배율마다 배치 × 시작 자세 전부
TEST(ConeSim, Sweep)
{
  if (!std::getenv("SIM_SWEEP")) {GTEST_SKIP();}
  auto list = [](const char * env, std::vector<double> def) {
    const char * e = std::getenv(env);
    if (!e) {return def;}
    std::vector<double> out;
    for (const char * p = e; *p; ) {char * end; out.push_back(std::strtod(p, &end)); p = *end ? end + 1 : end;}
    return out;
  };
  for (double ld : list("SIM_LDS", {0.35, 0.50})) {
    for (double v : list("SIM_VS", {0.6, 0.8})) {
      for (double g : list("SIM_GS", {0.7, 1.0})) {
       for (double ss : list("SIM_SSS", {1.2, 1.4, 1.6})) {
        SimOpt so;
        so.lookahead = ld;
        so.steer_scale = ss;
        so.speed = v;
        so.plant_gain = g;
        int fails = 0, n = 0;
        double mn = 1e9;
        for (const auto & l : layouts()) {
          for (const auto & st : kStarts) {
            const SimResult r = simulate(l, st, so);
            fails += !r.ok();
            mn = std::min(mn, r.min_clear);
            ++n;
          }
        }
        std::printf("Ld %.2f v %.2f steer_scale %.1f 차 조향 %.1f배 : %d회 중 실패 %d, 최소 여유 %.1fcm\n", ld, v, ss, g,
          n, fails, mn * 100);
       }
      }
    }
  }
}

// 한 경우 추적: SIM_ONE="배치 이름|y|yaw|조향 배율"
TEST(ConeSim, One)
{
  const char * e = std::getenv("SIM_ONE");
  if (!e) {GTEST_SKIP();}
  const std::string s(e);
  const auto p1 = s.find('|'), p2 = s.find('|', p1 + 1), p3 = s.find('|', p2 + 1);
  auto all = layouts();
  for (const char * f : {"straight", "arc", "s"}) {for (auto & l : family_layouts(f, 150)) {all.push_back(l);}}
  for (const auto & l : all) {
    if (s.substr(0, p1) != l.name && s.substr(0, p1) != l.name.substr(0, l.name.find(' '))) {continue;}
    SimOpt so;
    env_opts(so);
    so.plant_gain = std::stod(s.substr(p3 + 1));
    simulate(l, {std::stod(s.substr(p1 + 1, p2 - p1 - 1)), std::stod(s.substr(p2 + 1, p3 - p2 - 1))}, so, true);
  }
}

// bag 다시 넣기 (BAG_SCANS=파일: 줄 "시각 점수" 다음 점수 줄 "x y"). ConeMission 으로 스캔 순서대로 경로를 만들어
// 경로가 콘을 관통한 스캔 수, 차 앞 0.4m 경로 y 의 스캔 간 변화(흔들림), 게이트 수를 낸다. BAG_SHOT=시각들 이면 그림 저장
TEST(ConeSim, BagReplay)
{
  const char * f = std::getenv("BAG_SCANS");
  if (!f) {GTEST_SKIP();}
  MidlineConfig cfg;   // 실차 yaml 과 같게
  cfg.gate_max_w = 1.2; cfg.gate_smooth = 0.5; cfg.spline_step = 0.05; cfg.straighten = 0.01;
  cfg.straighten_margin = 0.10; cfg.straighten_max_dev = 0.20;
  if (std::getenv("BAG_PAIR_ROWS")) {cfg.pair_rows = std::atoi(std::getenv("BAG_PAIR_ROWS")) != 0;}
  ConeMission mission(8, 0.8, cfg, TrackerConfig());
  std::FILE * fp = std::fopen(f, "r");
  ASSERT_TRUE(fp);
  int scans = 0, through = 0, empty = 0, onerow = 0;
  double gsum = 0.0, jit_sum = 0.0, jit_max = 0.0, last_y = NAN;
  int jn = 0, n;
  double t;
  while (std::fscanf(fp, "%lf %d", &t, &n) == 2) {
    std::vector<Pt> raw(n);
    for (auto & p : raw) {if (std::fscanf(fp, "%lf %lf", &p.x, &p.y) != 2) {break;}}
    const Midline m = mission.on_scan(raw, std::nullopt, t);
    ++scans;
    gsum += m.gates.size();
    onerow += m.width == 0.0 && !m.gates.empty();
    if (m.path.size() < 2) {++empty; last_y = NAN; continue;}
    bool thr = false;
    for (const auto & p : m.path) {
      if (p.x < 0.1) {continue;}
      for (const auto & k : m.clusters) {thr = thr || std::hypot(p.x - k.c.x, p.y - k.c.y) < 0.12;}
    }
    through += thr;
    if (thr && std::getenv("BAG_VERBOSE")) {std::printf("  관통 t=%.2f\n", t);}
    double y = NAN;
    for (size_t i = 1; i < m.path.size(); ++i) {
      const Pt & a = m.path[i - 1], & b = m.path[i];
      if (a.x <= 0.4 && b.x >= 0.4 && b.x > a.x) {y = a.y + (0.4 - a.x) / (b.x - a.x) * (b.y - a.y); break;}
    }
    if (!std::isnan(y) && !std::isnan(last_y)) {
      jit_sum += std::abs(y - last_y); jit_max = std::max(jit_max, std::abs(y - last_y)); ++jn;
    }
    last_y = y;
    if (const char * sh = std::getenv("BAG_SHOT")) {
      for (const char * q = sh; *q; ) {
        char * e; const double want = std::strtod(q, &e); q = *e ? e + 1 : e;
        if (std::abs(want - t) < 0.05) {
          char cap[120], fn[200];
          std::snprintf(cap, sizeof(cap), "t=%.2f gates=%zu width=%.2f", t, m.gates.size(), m.width);
          std::snprintf(fn, sizeof(fn), "%s_%.2f.png", f, t);
          cv::imwrite(fn, draw_cone_bev(raw, m, cfg, nullptr, cap));
        }
      }
    }
  }
  std::fclose(fp);
  std::printf("스캔 %d (한 줄만 %d), 경로가 콘 관통 %d, 경로 없음 %d, 게이트 평균 %.1f, 0.4m 경로 y 흔들림 평균 %.1fcm 최대 %.1fcm\n",
    scans, onerow, through, empty, gsum / std::max(scans, 1), 100 * jit_sum / std::max(jn, 1), 100 * jit_max);
}

TEST(ConeView, Draws)
{
  std::vector<Pt> raw;
  add_cone_points(raw, 0.5, 0.3);
  add_cone_points(raw, 0.5, -0.3);
  const auto m = plan_midline(raw, MidlineConfig());
  const Pt tgt{0.25, 0.0};
  const cv::Mat img = draw_cone_bev(raw, m, MidlineConfig(), &tgt, "test");
  EXPECT_EQ(img.cols, 320);
  EXPECT_EQ(img.rows, 400);
}
