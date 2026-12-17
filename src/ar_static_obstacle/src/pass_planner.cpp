#include "ar_static_obstacle/pass_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <optional>

namespace ar_static_obstacle
{

namespace
{
constexpr double kIslandLen = 3.0;      // 섬 가상 상자 길이 [m] (계획 범위보다 길게)
constexpr int kPendingScans = 3;        // 확정 전 상자는 이 스캔 넘게 안 보이면 지운다
constexpr double kComfort = 0.4;        // 옆 이동 길이는 kappa_max 의 이 비율로 잡는다 (자리가 모자라면 1.0 까지)
                                        // 11-18 0.6 → 0.4: 옆 이동을 더 일찍·길게 (길이 약 1.22 배). arall_1118_105824 재생: 줄 바로 앞까지
                                        //   미뤘다가 급하게 꺾어 차선에 대해 45~50° 틀어지고 조향이 끝에 붙었다
constexpr double kMinTransition = 0.3;  // 옆 이동 최소 길이 [m]
constexpr double kStep = 0.05;          // 경로 검사 간격 [m]
constexpr double kResync = 0.2;         // 직전 경로와 차가 이보다 벌어지면 차 자세에서 다시 시작 [m]
constexpr double kWSoft = 10.0;         // 비용: soft 여유 부족 [m] 의 가중치 (옆 이동 1m = 1)
constexpr double kWKappa = 20.0;        // 비용: kappa_max 를 넘는 곡률의 적분 [1/m × m]. 탈락 대신 비용 (차가 따라갈 수 있는 만큼 간다)
                                        // 11-18 5 → 20 (사용자 요청: 적당히): 양쪽 다 닿는 배치에서 '조금 무리한 쪽'과 '못 가는 쪽'이
                                        //   거의 동점이라 처음 고르는 쪽이 갈렸다 (대회장 bag: 왼쪽은 0.3 m 안에 0.45 m, 오른쪽은 0.2 m 옮기기).
                                        //   bag 6개 재생: 10 은 134729 만, 20 은 135555 까지 실제 통과한 쪽으로. 40 은 134536 도 바뀌지만 과함
constexpr double kWHit = 1000.0;        // 비용: (상자 + hard_margin)·도로 밖에 닿는 길이 [m]. 탈락 대신 아주 큰 비용 (정지하지 않는다)
constexpr double kKappaHard = 1.4;     // 곡률이 kappa_max 의 이 배(1.5 → 2.1 = 실측 최대 곡률)를 넘는 구간은 닿는 것과 같이 센다.
                                        // 11-18 arall_1118_165408: 0.45 m 안에 0.58 m 를 옮기는 경로(곡률 7 이상)가 비용 30 으로
                                        //   '안 닿는 경로'(50 미만)가 돼 뽑혔고, 차는 못 따라가 오른쪽 바깥 선을 밟았다
constexpr double kWKink = 500.0;       // 비용: 위 구간의 길이 [m] (닿는 길이 kWHit 의 절반). 무작위 배치 폐루프 시뮬 360 회:
                                        //   0 → 통과 94 %·접촉 23, 500·700 → 97 %·11, 닿는 것과 똑같이(1000) 세면 도로 이탈 43
constexpr double kWOver = 100.0;        // 비용: 줄 옆을 다 지나도록 옆 이동이 안 끝남
constexpr size_t kMaxRows = 4;       // 한 번에 조합하는 줄 (가까운 순). 지나가면 다음 줄이 들어온다
constexpr double kSectionTail = 0.3;  // 3차선 구간 끝 = 섬 시작 + 이만큼 (이 뒤 라이다 점·상자는 안 본다)
constexpr double kHoldExt = 0.15;       // 통과점 유지 구간을 앞뒤로 늘리는 선택지 [m] (0 또는 이만큼)
constexpr double kDedupe = 0.03;   // 통과점 후보를 같은 것으로 보는 거리 [m]. 11-19 0.01 → 0.03 (라이다 잡음 수준): 통과율 그대로(79.2 → 79.0 %, 897 회),
                                    //   계획이 오래 걸리는 경우가 준다 (주행별 최대가 5 ms 를 넘는 주행 32 → 17 %)
constexpr double kInf = std::numeric_limits<double>::infinity();

double dc_at(const Line & c, double s) {return c.slope * s + c.offset;}

bool settled(const DState & a) {return std::abs(a.d1) < 0.02 && std::abs(a.d2) < 0.1;}
}  // namespace

Point2 Frenet::to_sd(const Point2 & w) const
{
  const double c = std::cos(th), s = std::sin(th);
  const double dx = w.x - ox, dy = w.y - oy;
  return {c * dx + s * dy, -s * dx + c * dy};
}

Point2 Frenet::to_world(const Point2 & p) const
{
  const double c = std::cos(th), s = std::sin(th);
  return {ox + c * p.x - s * p.y, oy + s * p.x + c * p.y};
}

DState SdPath::eval(double s) const
{
  if (pieces.empty()) {
    return {0.0, 0.0, 0.0};
  }
  const Piece * p = &pieces.front();
  for (const auto & q : pieces) {
    if (s >= q.s0) {p = &q;}
  }
  const double L = p->s1 - p->s0;
  if (s > p->s1 && &pieces.back() == p) {
    // 끝 뒤: d 유지
    const double u = L;
    const double * c = p->c;
    return {c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5])))), 0.0, 0.0};
  }
  const double u = std::clamp(s - p->s0, 0.0, L);
  const double * c = p->c;
  const double d = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5]))));
  const double d1 = c[1] + u * (2 * c[2] + u * (3 * c[3] + u * (4 * c[4] + u * 5 * c[5])));
  const double d2 = 2 * c[2] + u * (6 * c[3] + u * (12 * c[4] + u * 20 * c[5]));
  return {d, d1, d2};
}

Piece quintic(double s0, double L, const DState & a, double d1)
{
  const double T = std::max(L, 1e-3);
  const double D = d1 - a.d, v = a.d1, A = a.d2;
  Piece p{s0, s0 + T, {a.d, v, A / 2.0, 0.0, 0.0, 0.0}};
  p.c[3] = (20 * D - 12 * v * T - 3 * A * T * T) / (2 * std::pow(T, 3));
  p.c[4] = (-30 * D + 16 * v * T + 3 * A * T * T) / (2 * std::pow(T, 4));
  p.c[5] = (12 * D - 6 * v * T - A * T * T) / (2 * std::pow(T, 5));
  return p;
}

Piece hold(double s0, double s1, double d)
{
  return {s0, s1, {d, 0.0, 0.0, 0.0, 0.0, 0.0}};
}

namespace
{
constexpr double kMaxSlope = 1.0;   // 비스듬히 곧게 가는 선택지의 기울기 상한 (45°: 도면의 입구·섬 사선과 같은 각)

// (d0, d0′, d0″) → (d1, m1, 0) 을 길이 L 로 잇는 5차 다항 조각 (끝에서 기울기 m1 로 곧게 나간다)
Piece quintic_slope(double s0, double L, const DState & a, double d1, double m1)
{
  const double T = std::max(L, 1e-3);
  const double D = d1 - (a.d + a.d1 * T + 0.5 * a.d2 * T * T), V = m1 - (a.d1 + a.d2 * T), W = -a.d2;
  Piece p{s0, s0 + T, {a.d, a.d1, a.d2 / 2.0, 0.0, 0.0, 0.0}};
  p.c[3] = (10 * D - 4 * V * T + 0.5 * W * T * T) / std::pow(T, 3);
  p.c[4] = (-15 * D + 7 * V * T - W * T * T) / std::pow(T, 4);
  p.c[5] = (6 * D - 3 * V * T + 0.5 * W * T * T) / std::pow(T, 5);
  return p;
}
}  // namespace

namespace
{
// a → (target, 0, 0) 5차 다항의 곡률이 kappa_lim 안에 드는 가장 짧은 길이 [m] (5cm 단위, 최대 3m).
// 옆 이동량만 보면 시작 헤딩(d′)·곡률(d″)이 있을 때(비스듬히 출발, 꺾는 도중) 너무 짧게 잡혀 곡률이 넘친다
double fit_length(const DState & a, double target, double kappa_lim)
{
  if (std::abs(a.d1) < 1e-9 && std::abs(a.d2) < 1e-9) {
    // 곧게 가다 옮기는 경우: 5차 다항 최대 d″ = 5.77·Δ/L² (곡률은 이보다 작아 보수적). 반복 탐색보다 훨씬 빠르다
    return std::max(kMinTransition, std::sqrt(5.7735 * std::abs(target - a.d) / kappa_lim));
  }
  for (double L = kMinTransition; L < 3.0; L += kStep) {
    const Piece p = quintic(0.0, L, a, target);
    SdPath one;
    one.pieces.push_back(p);
    bool ok = true;
    for (int k = 0; k <= 20 && ok; ++k) {
      const DState e = one.eval(L * k / 20.0);
      ok = std::abs(e.d2) / std::pow(1.0 + e.d1 * e.d1, 1.5) <= kappa_lim;
    }
    if (ok) {return L;}
  }
  return 3.0;
}
}  // namespace

namespace
{
struct Corners
{
  double s[4], d[4];
};

Corners body(double s, double d, double h, const PlannerConfig & cfg)
{
  const double c = std::cos(h), n = std::sin(h);
  const double lx[4] = {cfg.body_front, cfg.body_front, -cfg.body_rear, -cfg.body_rear};
  const double ly[4] = {cfg.half_width, -cfg.half_width, -cfg.half_width, cfg.half_width};
  Corners k;
  for (int i = 0; i < 4; ++i) {
    k.s[i] = s + lx[i] * c - ly[i] * n;
    k.d[i] = d + lx[i] * n + ly[i] * c;
  }
  return k;
}

// 차체 사각형 vs 축 정렬 상자 (분리축)
bool overlaps(const Corners & k, double h, double s0, double s1, double d0, double d1)
{
  const auto mm = [](const double * v, double & lo, double & hi) {
      lo = *std::min_element(v, v + 4);
      hi = *std::max_element(v, v + 4);
    };
  double lo, hi;
  mm(k.s, lo, hi);
  if (hi < s0 || lo > s1) {return false;}
  mm(k.d, lo, hi);
  if (hi < d0 || lo > d1) {return false;}
  const double bs[4] = {s0, s1, s1, s0}, bd[4] = {d0, d0, d1, d1};
  const double ax[2][2] = {{std::cos(h), std::sin(h)}, {-std::sin(h), std::cos(h)}};
  for (const auto & a : ax) {
    double kp[4], bp[4];
    for (int i = 0; i < 4; ++i) {
      kp[i] = k.s[i] * a[0] + k.d[i] * a[1];
      bp[i] = bs[i] * a[0] + bd[i] * a[1];
    }
    double klo, khi, blo, bhi;
    mm(kp, klo, khi);
    mm(bp, blo, bhi);
    if (khi < blo || klo > bhi) {return false;}
  }
  return true;
}
}  // namespace

namespace
{
// 차체 사각형과 축 정렬 상자 사이 간격 [m]: 분리축(상자 2축 + 차체 2축)마다 투영 간격을 구해 가장 큰 값.
// 겹치면 음수. 모서리끼리 마주 보는 경우에는 실제 거리보다 조금 작게 나온다 (안전한 쪽)
double separation(const Corners & k, double h, const Box & b)
{
  const auto mm = [](const double * v, double & lo, double & hi) {
      lo = *std::min_element(v, v + 4);
      hi = *std::max_element(v, v + 4);
    };
  double lo, hi;
  mm(k.s, lo, hi);
  double sep = std::max(b.s0 - hi, lo - b.s1);
  mm(k.d, lo, hi);
  sep = std::max(sep, std::max(b.d0 - hi, lo - b.d1));
  const double bs[4] = {b.s0, b.s1, b.s1, b.s0}, bd[4] = {b.d0, b.d0, b.d1, b.d1};
  const double ax[2][2] = {{std::cos(h), std::sin(h)}, {-std::sin(h), std::cos(h)}};
  for (const auto & a : ax) {
    double kp[4], bp[4];
    for (int i = 0; i < 4; ++i) {
      kp[i] = k.s[i] * a[0] + k.d[i] * a[1];
      bp[i] = bs[i] * a[0] + bd[i] * a[1];
    }
    double klo, khi, blo, bhi;
    mm(kp, klo, khi);
    mm(bp, blo, bhi);
    sep = std::max(sep, std::max(blo - khi, klo - bhi));
  }
  return sep;
}
}  // namespace

double lateral_clearance(double s, double d, double heading, const Box & b, const PlannerConfig & cfg)
{
  const Corners k = body(s, d, heading, cfg);
  const double slo = *std::min_element(k.s, k.s + 4), shi = *std::max_element(k.s, k.s + 4);
  if (shi < b.s0 || slo > b.s1) {
    return kInf;
  }
  const double dlo = *std::min_element(k.d, k.d + 4), dhi = *std::max_element(k.d, k.d + 4);
  return std::max(b.d0 - dhi, dlo - b.d1);
}

void PassPlanner::reset()
{
  boxes_.clear();
  scan_ = 0;
  prev_ = SdPath{};
  locks_.clear();
  fork_dir_ = 0;
}

double PassPlanner::lock_keep_dist() const
{
  return std::sqrt(5.7735 * 0.5 * cfg_.lane_width / cfg_.kappa_max);   // fit_length 와 같은 식 (5차 다항 최대 d″)
}

void PassPlanner::set_fork(int dir)
{
  if (dir != fork_dir_) {
    const double near = s_now_ + cfg_.body_front + lock_keep_dist();
    locks_.erase(std::remove_if(locks_.begin(), locks_.end(), [near](const Lock & l) {return l.s0 >= near;}),
      locks_.end());
  }
  fork_dir_ = dir;
}

void PassPlanner::observe(const std::vector<Obstacle> & clusters)
{
  ++scan_;
  const double m = cfg_.merge_dist;
  for (const auto & c : clusters) {
    Box nb{c.x_min, c.x_max, c.y_min, c.y_max, 1, scan_, false};
    int seen = 0;
    bool seen_now = false;
    for (auto it = boxes_.begin(); it != boxes_.end();) {
      const bool touch = nb.s0 - m <= it->s1 && it->s0 <= nb.s1 + m && nb.d0 - m <= it->d1 && it->d0 <= nb.d1 + m;
      if (!touch) {
        ++it;
        continue;
      }
      nb.s0 = std::min(nb.s0, it->s0);
      nb.s1 = std::max(nb.s1, it->s1);
      nb.d0 = std::min(nb.d0, it->d0);
      nb.d1 = std::max(nb.d1, it->d1);
      seen = std::max(seen, it->seen);
      seen_now = seen_now || it->last_scan == scan_;
      it = boxes_.erase(it);
    }
    nb.seen = seen_now ? seen : seen + 1;   // 한 스캔에 여러 덩어리가 같은 상자로 들어와도 한 번
    boxes_.push_back(nb);
  }
  boxes_.erase(std::remove_if(boxes_.begin(), boxes_.end(), [this](const Box & b) {
      return !b.confirmed() && scan_ - b.last_scan > kPendingScans;
    }), boxes_.end());
}

double PassPlanner::half_road(double s) const
{
  // 차체가 들어가도 되는 반폭: 선 중심까지의 도로 반폭 − edge_clearance
  const double full = 0.5 * cfg_.lane_count * cfg_.lane_width;
  double h = full;
  if (cfg_.entry_s > 0.0) {
    const double u = s - cfg_.entry_s;   // 시작선부터
    if (u >= 0.0 && u < cfg_.taper_s1) {   // 선 앞(입구 커브)은 막지 않는다
      h = u < cfg_.taper_s0 ? cfg_.entry_half :
        cfg_.entry_half + (full - cfg_.entry_half) * (u - cfg_.taper_s0) / (cfg_.taper_s1 - cfg_.taper_s0);
      h -= cfg_.entry_clearance;   // 입구에서만 더 띄운다 (섬 옆은 그대로)
    }
  }
  return h - cfg_.edge_clearance;
}

double PassPlanner::s_limit(double s_car) const
{
  // 섬이 있으면 3차선 구간 끝까지 (차에서 거리로 자르지 않는다), 없으면 차 앞 horizon
  return cfg_.island_s > 0.0 ? std::max(cfg_.island_s + kSectionTail, s_car + 0.5) : s_car + cfg_.horizon;
}

std::vector<PassPlanner::Row> PassPlanner::rows(double s_car, const Line & center) const
{
  std::vector<Box> bx;
  for (const auto & b : boxes_) {
    if (b.confirmed()) {
      Box e = b;
      if (e.s1 - e.s0 < cfg_.obstacle_len_seen) {   // 앞면만 보인(짧은) 상자만 최소 길이까지
        e.s1 = std::max(e.s1, e.s0 + cfg_.obstacle_min_len);
      }
      if (e.d1 - e.d0 < cfg_.obstacle_min_wid) {   // 보인 부분 가운데를 기준으로 최소 폭까지 (어느 쪽이 가려졌는지 모른다)
        const double mid = 0.5 * (e.d0 + e.d1);
        e.d0 = mid - 0.5 * cfg_.obstacle_min_wid;
        e.d1 = mid + 0.5 * cfg_.obstacle_min_wid;
      }
      bx.push_back(e);
    }
  }
  if (cfg_.island_s > 0.0) {
    const double dc = dc_at(center, cfg_.island_s);
    // 갈림길 방향이 정해졌으면 반대쪽 차선까지 넓힌다 (+d = 왼쪽): 좌회전 → 오른쪽으로, 우회전 → 왼쪽으로 한 차선
    const double w = cfg_.lane_width;
    // 섬 옆은 섬 선에서 hard_margin + island_clearance 만큼 띄운다 (섬 상자를 양옆으로 넓힘)
    const double ie = cfg_.island_clearance;
    const double s0 = cfg_.island_s, dr = dc - w / 2.0 - (fork_dir_ > 0 ? w : 0.0) - ie,
      dl = dc + w / 2.0 + (fork_dir_ < 0 ? w : 0.0) + ie;
    // 11-16 섬 모양 (도면 docs/2026Track 도면 시트1.dxf): 폭 = 가운데 차로 폭, 들어가는 쪽 끝이 45° 로 뾰족 (길이 island_tip_len,
    //   끝점 = 차로 한가운데). 지나가는 쪽만 뾰족하게 계단 상자로 넓히고, 갈림길로 막은 반대쪽 차로(가상)는 처음부터 직사각형.
    //   방향이 안 정해졌으면 양쪽 다 뾰족. tip 0 이면 예전 직사각형
    const double tip = std::max(0.0, cfg_.island_tip_len);
    const int n = tip > 0.0 ? std::max(1, cfg_.island_tip_steps) : 0;
    const bool taper_l = fork_dir_ >= 0, taper_r = fork_dir_ <= 0;   // 왼쪽(+d)으로 지나감 = 좌회전
    for (int k = 0; k < n; ++k) {
      const double f = static_cast<double>(k + 1) / n;   // 계단 끝 폭 (안전하게 계단 바깥쪽 값)
      Box b{s0 + tip * k / n, s0 + tip * (k + 1) / n,
        taper_r ? dc - (w / 2.0) * f - ie : dr, taper_l ? dc + (w / 2.0) * f + ie : dl};
      b.virt = true;
      bx.push_back(b);
    }
    Box isl{s0 + tip, s0 + kIslandLen, dr, dl};
    isl.virt = true;
    bx.push_back(isl);
  }
  std::vector<Row> out;
  std::sort(bx.begin(), bx.end(), [](const Box & a, const Box & b) {return a.s0 < b.s0;});
  for (const auto & b : bx) {
    if (b.s1 + cfg_.body_rear < s_car - 1e-9 || b.s0 > s_limit(s_car)) {
      continue;   // 이미 지났거나 계획 범위 밖
    }
    if (!out.empty() && b.s0 <= out.back().s1) {
      out.back().s1 = std::max(out.back().s1, b.s1);
      out.back().boxes.push_back(b);
    } else {
      out.push_back({b.s0, b.s1, {b}});
    }
  }
  if (out.size() > kMaxRows) {
    if (cfg_.island_always) {   // 섬이 든 줄은 멀어도 남긴다
      std::vector<Row> keep(out.begin(), out.begin() + kMaxRows);
      for (size_t i = kMaxRows; i < out.size(); ++i) {
        const bool isl = std::any_of(out[i].boxes.begin(), out[i].boxes.end(), [](const Box & b) {return b.virt;});
        if (isl) {keep.push_back(out[i]);}
      }
      out = keep;
    } else {
      out.resize(kMaxRows);
    }
  }
  return out;
}

std::vector<PassPlanner::Gap> PassPlanner::gaps(const Row & row, const Line & center) const
{
  const double dc = dc_at(center, row.s0);
  const double edge = half_road(row.s0);   // 입구에서는 좁다 (도면)
  // 11-19: 빈 구간 = 차 폭이 들어가는 틈. 예전에는 차 폭 + hard_margin × 2 (0.32 m) 가 안 되면 '막힘' 이라, 실제 차가 4 cm 씩
  //   남기고 지난 0.30 m 틈을 길로 보지 못해 양쪽 다 '닿는 경로' 로 치고 좌우를 오가다 박았다 (시뮬: 접촉의 96 %).
  //   hard_margin 을 둘 수 있으면 예전과 같고(lo·hi = hard 기준), 못 두는 좁은 틈만 차 폭 기준으로 남긴다. 여유는 비용이 본다
  const double hw = cfg_.half_width, hard = cfg_.hard_margin, soft = std::max(cfg_.soft_margin, hard);
  std::vector<std::pair<double, double>> blk;
  for (const auto & b : row.boxes) {
    blk.push_back({b.d0 - hw, b.d1 + hw});
  }
  std::sort(blk.begin(), blk.end());
  std::vector<Gap> out;
  const double road_lo = dc - edge + hw, road_hi = dc + edge - hw;
  const auto add = [&](double lo, bool lo_obst, double hi, bool hi_obst) {
      if (hi < lo) {return;}
      const double lo_h = lo + (lo_obst ? hard : 0.0), hi_h = hi - (hi_obst ? hard : 0.0);
      const bool fits = lo_h <= hi_h;   // hard_margin 을 둘 수 있다
      out.push_back({fits ? lo_h : lo, fits ? hi_h : hi, lo + (lo_obst ? soft : 0.0), hi - (hi_obst ? soft : 0.0)});
    };
  double lo = road_lo;
  bool lo_obst = false;
  for (const auto & [a, b] : blk) {
    if (a > lo) {
      add(lo, lo_obst, std::min(a, road_hi), a < road_hi);
    }
    if (b > lo) {
      lo = b;
      lo_obst = true;
    }
  }
  if (road_hi >= lo) {
    add(lo, lo_obst, road_hi, false);
  }
  return out;
}

bool PassPlanner::collides(
  double s, double d, double heading, const std::vector<Box> & bx, const Line & center) const
{
  const Corners k = body(s, d, heading, cfg_);
  for (int i = 0; i < 4; ++i) {
    const double dc = dc_at(center, k.s[i]);
    // 입구의 좁은 폭은 지금 차 자리 0.3 m 앞부터만 본다 (비스듬히 들어오는 차가 처음부터 '경로 없음'이 되지 않게)
    const double edge = k.s[i] < s_now_ + 0.3 ? 0.5 * cfg_.lane_count * cfg_.lane_width - cfg_.edge_clearance :
      half_road(k.s[i]);
    if (k.d[i] > dc + edge || k.d[i] < dc - edge) {
      return true;
    }
  }
  for (const auto & b : bx) {   // 실제로 겹침 (hard_margin 안으로 들어온 깊이는 plan() 이 비용으로 센다)
    if (overlaps(k, heading, b.s0, b.s1, b.d0, b.d1)) {
      return true;
    }
  }
  return false;
}

PlanResult PassPlanner::plan(double s_car, double d_car, double yaw_rel, const Line & center)
{
  PlanResult res;
  s_now_ = s_car;
  // 시작 상태: 직전 경로 위 지금 s (없거나 차가 크게 벗어났으면 차 자세)
  DState st{d_car, std::tan(std::clamp(yaw_rel, -1.2, 1.2)), 0.0};
  if (!prev_.empty()) {
    const DState p = prev_.eval(s_car);
    if (std::abs(p.d - d_car) < kResync) {
      st = p;
    }
  }
  locks_.erase(std::remove_if(locks_.begin(), locks_.end(), [&](const Lock & l) {
      return s_car - cfg_.body_rear > l.s1;   // 잠근 줄을 다 지났다
    }), locks_.end());
  auto rw = rows(s_car, center);
  std::vector<Box> all;   // 충돌 검사: 차 뒤끝이 다 지날 때까지
  for (const auto & r : rw) {
    all.insert(all.end(), r.boxes.begin(), r.boxes.end());
  }
  // 통과점: 차체 가운데가 이미 지나간 줄은 뺀다 (그 줄에서 "지금 d 유지" 를 다시 잡으면 다음 줄로 가는 옆 이동이 되돌려진다)
  const double mid = 0.5 * (cfg_.body_front - cfg_.body_rear);
  rw.erase(std::remove_if(rw.begin(), rw.end(), [&](const Row & r) {return r.s1 - mid <= s_car;}), rw.end());
  std::vector<std::vector<Gap>> gp;
  for (const auto & r : rw) {
    gp.push_back(gaps(r, center));
  }
  const double s_end = s_limit(s_car);

  // ── 통과점 후보 (줄마다): 빈 구간의 soft 양 끝 + 앞 줄 후보(첫 줄은 시작 d)를 그 구간에 맞춘 값 (필요한 만큼만 옮기기).
  //    좁으면(soft 구간이 비면) 가운데. 유지 구간은 그대로 / 앞뒤 kHoldExt 늘림 두 가지.
  //    빈 구간마다 하나만(들어오는 d 에 가장 가까운 점) 두면 다음 줄·섬 때문에 같은 구간 다른 끝으로 가야 할 때 후보가 없었다
  struct Node
  {
    double d, sa, sb;
    int gap;
  };
  const auto dedupe = [](std::vector<double> & v) {
      std::sort(v.begin(), v.end());
      std::vector<double> o;
      for (double x : v) {
        if (o.empty() || x - o.back() > kDedupe) {o.push_back(x);}
      }
      v = o;
    };
  std::vector<std::vector<Node>> nodes(rw.size());
  {
    // 줄·빈 구간마다 통과점 d 후보. 앞에서 뒤로: 앞 줄 후보(첫 줄은 시작 d)를 그 구간에 맞춘 값 (필요한 만큼만 옮기기)
    std::vector<std::vector<std::vector<double>>> tg(rw.size());
    std::vector<std::vector<double>> row_ds(rw.size());   // 줄의 모든 후보 (다음 줄로 넘길 것)
    std::vector<double> prev_ds{st.d};
    for (size_t i = 0; i < rw.size(); ++i) {
      tg[i].resize(gp[i].size());
      std::vector<double> next_ds;
      for (size_t g = 0; g < gp[i].size(); ++g) {
        const Gap & q = gp[i][g];
        std::vector<double> & ts = tg[i][g];
        if (q.lo_soft <= q.hi_soft) {
          ts = {q.lo_soft, q.hi_soft};
          for (double d : prev_ds) {ts.push_back(std::clamp(d, q.lo_soft, q.hi_soft));}
        } else {
          ts = {0.5 * (q.lo + q.hi)};
        }
        dedupe(ts);
        next_ds.insert(next_ds.end(), ts.begin(), ts.end());
      }
      if (gp[i].empty()) {next_ds = prev_ds;}
      dedupe(next_ds);
      row_ds[i] = next_ds;
      prev_ds = next_ds;
    }
    // 11-19: 뒤에서 앞으로도 한 번: 뒤 줄 후보를 앞 줄 구간에 맞춘 값. 앞에서 뒤로만 넘기면 '뒤 줄의 좁은 틈에 미리 맞춰 서서 곧게 지나는'
    //   후보가 없어, 넓은 앞 줄에서는 가장자리나 지금 자리만 고르고 뒤 줄 바로 앞에서 급히 옮겼다 (배치를 다 알려 줘도 닿는 경로뿐이던 경우)
    for (size_t i = rw.size(); i-- > 1;) {
      for (size_t g = 0; g < gp[i - 1].size(); ++g) {
        const Gap & q = gp[i - 1][g];
        if (q.lo_soft > q.hi_soft) {continue;}
        std::vector<double> & ts = tg[i - 1][g];
        for (double d : row_ds[i]) {ts.push_back(std::clamp(d, q.lo_soft, q.hi_soft));}
        dedupe(ts);
      }
      if (!gp[i - 1].empty()) {
        row_ds[i - 1].clear();
        for (const auto & ts : tg[i - 1]) {row_ds[i - 1].insert(row_ds[i - 1].end(), ts.begin(), ts.end());}
        dedupe(row_ds[i - 1]);
      }
    }
    prev_ds = {st.d};
    for (size_t i = 0; i < rw.size(); ++i) {
      for (size_t g = 0; g < gp[i].size(); ++g) {
        for (double t : tg[i][g]) {
          // 유지 구간 두 가지: 줄 옆 전체 + 앞으로 kHoldExt (옆 이동을 줄 앞에서 일찍 끝낸다) / 줄 가운데 한 점 (줄 옆을 비스듬히 지난다).
          // 11-19: 예전에는 '줄 옆 전체' 와 '앞뒤로 kHoldExt 늘린 것' 이었다. 줄 옆 내내(늘리면 뒤로도 0.15 m 더) d 를 고정하면
          //   줄 간격 0.35~0.6 m 에서 옆으로 옮길 자리가 줄 사이뿐이라, 실제 차가 비스듬히 지나간 틈을 '닿는 경로' 로 봤다.
          //   뒤로 늘리는 것은 뺐고(다음 줄로 옮길 자리를 줄인다), '한 점' 을 넣었다
          const double sc = 0.5 * (rw[i].s0 + rw[i].s1) - mid;
          nodes[i].push_back({t, rw[i].s0 - mid - kHoldExt, rw[i].s1 - mid, static_cast<int>(g)});
          nodes[i].push_back({t, sc, sc, static_cast<int>(g)});
        }
      }
      if (gp[i].empty()) {   // 모든 차선이 막힘: 정지하지 않고 지금 d 그대로 (충돌 비용이 가장 덜 닿는 쪽을 고른다)
        for (double t : prev_ds) {
          for (double e : {0.0, kHoldExt}) {nodes[i].push_back({t, rw[i].s0 - mid - e, rw[i].s1 - mid + e, -1});}
        }
      } else {
        prev_ds = row_ds[i];
      }
    }
  }

  // ── 구간 하나: s0 의 상태 a 에서 다음 통과점 q 까지 (q 가 없으면 끝까지 유지) ──
  struct Seg
  {
    std::vector<Piece> pieces;
    double cost = kInf;
    double bad = 0.0;        // 그중 실제로 닿는 몫 (상자·도로 밖 + 옆 이동 초과). PlanResult::hit_cost 로 나간다
    double t_start = kInf;   // 옆 이동 시작 s
  };
  int n_seg = 0, n_col = 0, n_over = 0;
  const auto segment = [&](double s0, const DState & a, const Node * q, bool first) {
      const double target = q ? q->d : a.d + a.d1 * 0.3;
      const double sa = q ? q->sa : s0, sb = q ? q->sb : s_end;
      std::vector<std::pair<std::vector<Piece>, double>> variants;   // (조각들, 옆 이동 시작 s)
      if ((q && std::abs(target - a.d) <= 1e-3 && settled(a)) || (!q && settled(a))) {
        variants.push_back({{}, sa});   // 그대로 유지
      } else {
        // 옆 이동 도중(직전 경로가 같은 통과점으로 가는 중)이면 그 조각을 그대로 잇는다: 남은 거리로 새로 뽑으면 곡률이 튄다
        if (first && q && !settled(a)) {
          for (const auto & pc : prev_.pieces) {
            const double u = pc.s1 - pc.s0;
            const double end = pc.c[0] + u * (pc.c[1] + u * (pc.c[2] + u * (pc.c[3] + u * (pc.c[4] + u * pc.c[5]))));
            if (s0 >= pc.s0 && s0 < pc.s1 && std::abs(end - target) < 1e-3) {variants.push_back({{pc}, pc.s0});}
          }
        }
        const double l_min = fit_length(a, target, cfg_.kappa_max);
        const double l_pref = fit_length(a, target, kComfort * cfg_.kappa_max);
        const double room = q ? sa - s0 : kInf;
        if (!q) {
          variants.push_back({{quintic(s0, l_pref, a, target)}, s0});
        } else if (settled(a) && room > l_pref) {
          variants.push_back({{hold(s0, sa - l_pref, a.d), quintic(sa - l_pref, l_pref, a, target)}, sa - l_pref});   // 늦게 시작
        } else {
          // kappa_max 를 지키며 줄 옆으로 늘어나는 것, 그리고 자리가 모자라면 줄 앞에서 끝내는 급한 것 (곡률 초과는 비용)
          variants.push_back({{quintic(s0, std::max(l_min, std::min(room, l_pref)), a, target)}, s0});
          if (room < l_min) {variants.push_back({{quintic(s0, std::max(kMinTransition, room), a, target)}, s0});}
        }
      }
      // 11-19: 비스듬히 곧게 가는 선택지 (통과점이 줄 가운데 한 점일 때). 지금까지는 줄마다 차로 방향으로 되돌아와(끝 기울기 0)
      //   줄 간격 0.35~0.6 m 에서 옆으로 10 cm 만 옮겨도 급한 S 자가 됐다. 실제로 통과한 주행은 줄 사이를 10~40° 로 곧게 지났다
      //   (bag 184410·192030·193518). 꺾이는 점에서의 방향 변화는 추종기의 전방주시(0.4 m)가 둥글린다
      double slant = 0.0;   // 이 선택지의 기울기 (0 이면 없음)
      size_t slant_idx = variants.size();
      if (q && sa == sb && sa - s0 >= kMinTransition && std::abs(target - a.d) > 1e-3) {
        const double m = (target - a.d) / (sa - s0);
        if (std::abs(m) <= kMaxSlope) {
          slant = m;
          if (settled(a)) {
            variants.push_back({{Piece{s0, sa, {a.d, m, 0.0, 0.0, 0.0, 0.0}}}, s0});
          } else {
            variants.push_back({{quintic_slope(s0, sa - s0, a, target, m)}, s0});   // 지금 상태에서 그 기울기로 도착
          }
        }
      }
      Seg best;
      size_t v_idx = 0;
      std::vector<Box> near;   // 이 구간(s0 ~ 끝) 근처 상자만 충돌 검사
      for (const auto & b : all) {
        if (b.s1 >= s0 - 0.5 && b.s0 <= std::max(sb, s0) + 3.5) {near.push_back(b);}
      }
      for (auto & [pieces, t_start] : variants) {
        ++n_seg;
        double s = pieces.empty() ? s0 : pieces.back().s1;
        const bool over = q && s > q->sb + 1e-9;   // 줄 옆을 다 지나도록 옆 이동이 안 끝남 (탈락 대신 비용)
        n_over += over;
        const double d_hold = pieces.empty() ? a.d : target;
        std::vector<Piece> ps = pieces;
        if (s < sb || ps.empty()) {ps.push_back(hold(s, std::max(sb, s + kStep), d_hold));}
        SdPath path;
        path.pieces = ps;
        std::vector<double> clear(all.size(), kInf), gap(all.size(), kInf);
        double excess = 0.0, hit_len = 0.0, fork_dev = 0.0, kink_len = 0.0;
        const double s_last = std::max(sb, s);
        const double reach = std::hypot(cfg_.body_front, cfg_.half_width) + cfg_.soft_margin;   // 차체가 닿을 수 있는 s 범위
        for (double qs = s0; qs <= s_last + 1e-9; qs += kStep) {
          const DState e = path.eval(qs);
          const double kap = std::abs(e.d2) / std::pow(1.0 + e.d1 * e.d1, 1.5);
          excess += std::max(0.0, kap - cfg_.kappa_max) * kStep;
          const double h = std::atan(e.d1);
          if (collides(qs, e.d, h, near, center)) {hit_len += kStep;}
          if (kap > kKappaHard * cfg_.kappa_max) {kink_len += kStep;}
          if (cfg_.fork_lane_weight > 0.0 && fork_dir_ != 0) {   // 갈림길 쪽 차로 중심에서 먼 만큼
            const double rel = e.d - (center.slope * qs + center.offset);
            fork_dev += std::abs(rel - fork_dir_ * cfg_.lane_width) * kStep;
          }
          const Corners kc = body(qs, e.d, h, cfg_);
          for (size_t k = 0; k < all.size(); ++k) {
            if (all[k].s1 < qs - reach || all[k].s0 > qs + reach) {continue;}   // 먼 상자는 안 본다 (계산 시간)
            clear[k] = std::min(clear[k], lateral_clearance(qs, e.d, h, all[k], cfg_));
            gap[k] = std::min(gap[k], separation(kc, h, all[k]));
          }
        }
        n_col += hit_len > 0.0;
        double short_sum = 0.0, hard_sum = 0.0;
        for (size_t k = 0; k < all.size(); ++k) {
          if (std::isfinite(clear[k])) {short_sum += std::max(0.0, cfg_.soft_margin - clear[k]);}
          // 꼭 지킬 여유(hard_margin) 안으로 들어온 깊이 [m]. 겹친 뒤로는 hit_len 이 센다
          if (std::isfinite(gap[k])) {hard_sum += std::clamp(cfg_.hard_margin - gap[k], 0.0, cfg_.hard_margin);}
        }
        // 11-19: hard_margin 을 '안 되는 경로' 로 딱 자르지 않고 들어온 깊이만큼 (1 cm = 10, 닿으면 50 = 닿는 길이 5 cm 와 같다).
        //   틈이 차 폭 + 0.10 m 보다 좁을 때 '덜 닿는 길이' 가 아니라 '여유가 가장 많이 남는 쪽·한가운데' 를 고르게 된다
        // 비스듬한 선택지: 꺾이는 두 점에서 방향을 atan(기울기) 만큼 바꿔야 한다. 반경 1/kappa_max 로 둥글릴 때 모서리에서
        //   벗어나는 거리 ≈ Δθ²/(8·kappa_max) 를 soft 여유가 그만큼 모자란 것으로 센다
        const double th_s = v_idx == slant_idx ? std::atan(std::abs(slant)) : 0.0;
        const double turn = 2.0 * th_s * th_s / (8.0 * cfg_.kappa_max);
        ++v_idx;
        const double cost = kWSoft * (short_sum + turn) + (q ? std::abs(target - a.d) : 0.0) + kWKappa * excess +
          kWHit * (hit_len + hard_sum) + kWKink * kink_len + (over ? kWOver : 0.0) + cfg_.fork_lane_weight * fork_dev;
        if (cost < best.cost) {best = {ps, cost, kWHit * hit_len + (over ? kWOver : 0.0), t_start};}
      }
      return best;
    };

  // ── 줄 단위 최적화: 구간은 앞뒤 통과점에만 달려 있어 줄마다 가장 싼 이어짐만 남긴다 ──
  struct Chain
  {
    double cost = kInf;
    double bad() const   // 고른 구간들의 '실제로 닿는 몫' 합
    {
      double b = 0.0;
      for (const auto & sg : segs) {b += sg.bad;}
      return b;
    }
    std::vector<int> pick;   // 줄마다 고른 후보 번호
    std::vector<Seg> segs;   // 구간들 (마지막은 끝까지 유지)
  };
  // 구간 계산 기억 (11-19): 잠근 쪽이 닿아 다시 고를 때 solve 를 두 번 부르는데, 같은 (앞 후보, 이 후보) 구간은 한 번만 계산한다.
  //   다시 고르는 때가 계획이 가장 오래 걸리는 때다 (줄 5개·닿는 경로)
  std::vector<std::optional<Seg>> memo_first(nodes.empty() ? 0 : nodes[0].size()), memo_fin(nodes.empty() ? 0 : nodes.back().size());
  std::vector<std::vector<std::optional<Seg>>> memo(nodes.size());
  for (size_t i = 1; i < nodes.size(); ++i) {memo[i].resize(nodes[i - 1].size() * nodes[i].size());}
  // allow[i]: 줄 i 에서 고를 수 있는 빈 구간 번호 (비어 있으면 모두). -1("그대로" 후보)은 늘 된다
  const auto solve = [&](const std::vector<std::vector<int>> & allow) {
      const auto allowed = [&](size_t i, int gap) {
          return gap < 0 || allow[i].empty() || std::find(allow[i].begin(), allow[i].end(), gap) != allow[i].end();
        };
      const size_t n = rw.size();
      std::vector<std::vector<double>> cost(n);
      std::vector<std::vector<int>> from(n);
      std::vector<std::vector<Seg>> in(n);
      for (size_t i = 0; i < n; ++i) {
        cost[i].assign(nodes[i].size(), kInf);
        from[i].assign(nodes[i].size(), -1);
        in[i].resize(nodes[i].size());
        for (size_t j = 0; j < nodes[i].size(); ++j) {
          const Node & q = nodes[i][j];
          if (!allowed(i, q.gap)) {continue;}
          if (i == 0) {
            if (!memo_first[j]) {memo_first[j] = segment(s_car, st, &q, true);}
            const Seg & sg = *memo_first[j];
            if (std::isfinite(sg.cost)) {cost[0][j] = sg.cost; in[0][j] = sg;}
            continue;
          }
          for (size_t k = 0; k < nodes[i - 1].size(); ++k) {
            if (!std::isfinite(cost[i - 1][k])) {continue;}
            const Node & p = nodes[i - 1][k];
            auto & m = memo[i][k * nodes[i].size() + j];
            if (!m) {m = segment(p.sb, {p.d, 0.0, 0.0}, &q, false);}
            const Seg & sg = *m;
            if (std::isfinite(sg.cost) && cost[i - 1][k] + sg.cost < cost[i][j]) {
              cost[i][j] = cost[i - 1][k] + sg.cost;
              from[i][j] = static_cast<int>(k);
              in[i][j] = sg;
            }
          }
        }
      }
      Chain best;
      if (n == 0) {
        Seg sg = segment(s_car, st, nullptr, true);
        if (std::isfinite(sg.cost)) {best.cost = sg.cost; best.segs = {sg};}
        return best;
      }
      for (size_t j = 0; j < nodes[n - 1].size(); ++j) {
        if (!std::isfinite(cost[n - 1][j])) {continue;}
        const Node & p = nodes[n - 1][j];
        if (!memo_fin[j]) {memo_fin[j] = segment(p.sb, {p.d, 0.0, 0.0}, nullptr, false);}
        const Seg & fin = *memo_fin[j];
        if (!std::isfinite(fin.cost) || cost[n - 1][j] + fin.cost >= best.cost) {continue;}
        best.cost = cost[n - 1][j] + fin.cost;
        best.pick.assign(n, 0);
        best.segs.assign(n + 1, Seg{});
        best.segs[n] = fin;
        int cur = static_cast<int>(j);
        for (size_t i = n; i-- > 0;) {
          best.pick[i] = cur;
          best.segs[i] = in[i][static_cast<size_t>(cur)];
          cur = from[i][static_cast<size_t>(cur)];
        }
      }
      return best;
    };

  // 잠금: 전에 고른 쪽이 있는 줄은 그 통과점에 가장 가까운 빈 구간만 (상자가 커져 구간 끝이 조금 움직여도 같은 쪽)
  const std::vector<std::vector<int>> free_all(rw.size());
  std::vector<std::vector<int>> keep(rw.size());
  bool any_lock = false;
  for (size_t i = 0; i < rw.size(); ++i) {
    const auto l = std::find_if(locks_.begin(), locks_.end(), [&](const Lock & k) {
        return rw[i].s0 <= k.s1 && k.s0 <= rw[i].s1;
      });
    if (l == locks_.end() || gp[i].empty()) {continue;}
    int g_best = 0;
    double off_best = kInf;
    for (int g = 0; g < static_cast<int>(gp[i].size()); ++g) {
      const Gap & q = gp[i][static_cast<size_t>(g)];
      const double off = std::max({q.lo - l->d, l->d - q.hi, 0.0});
      if (off < off_best) {off_best = off; g_best = g;}
    }
    keep[i] = {g_best};
    any_lock = true;
  }
  const bool first_locked = !keep.empty() && !keep[0].empty();
  Chain best = solve(any_lock ? keep : free_all);
  if (any_lock) {
    // 잠근 쪽이 닿는(상자·도로 밖) 경로뿐인데 다시 고르면 훨씬 나은 길이 있으면 그쪽으로.
    // 닿는 경로도 탈락 대신 큰 비용이라 '길 없음' 이 되지 않아, 상자가 커져 잠근 쪽이 막혀도 묶여 있다가 LIMO 에 박았다
    // (실차 so_1114_160406: 잠근 오른쪽 통과점이 도로 밖 d −0.90 이 됐는데 유지, 왼쪽은 지날 수 있었다).
    // 11-19: 다시 고르는 것은 먼 줄만. 가까운 줄(앞범퍼에서 lock_keep_dist 안 = 반 차로를 옮길 거리도 안 남은 줄)은 고른 쪽을 끝까지
    //   유지한다 (갈림길 방향이 정해질 때와 같은 규칙). 줄 바로 앞에서 반대쪽으로 바꾸면 피할 거리가 없어 정면으로 박는다
    //   (시뮬: 접촉의 대부분이 줄 0.5~1 m 앞에서 좌우를 바꾼 뒤였다. 대회장 bag 134843 과 같은 모양).
    //   그리고 '훨씬 나은' = 닿는 길이 한 칸(kWHit·kStep) 넘게 싼 것: 여유가 1~2 cm 모자란 정도로는 바꾸지 않는다
    std::vector<std::vector<int>> keep_near(rw.size());
    const double near = s_car + cfg_.body_front + lock_keep_dist();
    bool any_far = false;
    for (size_t i = 0; i < rw.size(); ++i) {
      if (rw[i].s0 < near) {keep_near[i] = keep[i];} else if (!keep[i].empty()) {any_far = true;}
    }
    if (!std::isfinite(best.cost)) {
      res.why = "locked side blocked, re-choose; ";
      best = solve(free_all);
      any_lock = false;
    } else if (best.bad() >= kWHit * kStep) {
      // 잠근 쪽이 실제로 닿는다(상자와 겹침·도로 밖): 가까운 줄이라도 잠금 없이 '깨끗한 길'(급한 곡률 비용까지 쳐서 닿는 길이
      //   한 칸 미만)이 있으면 그쪽으로 (실차 so_1114_160406). 급한 곡률 비용(kWKink)도 함께 견준다: 못 따라갈 만큼 급한 길은
      //   '안 닿는 길'로 치지 않는다 (실제로 닿는 몫만 견주면 시뮬 통과 97 → 94 %, 접촉 11 → 21)
      const Chain alt = solve(free_all);
      if (alt.cost < kWHit * kStep) {
        best = alt;
        res.why = "locked side hits, re-choose; ";
        any_lock = false;
      }
    } else if (any_far && best.cost >= kWHit * kStep) {
      const Chain alt = solve(keep_near);
      if (alt.cost < best.cost - kWHit * kStep) {
        best = alt;
        res.why = "re-choose far rows; ";
      }
    }
  }

  if (viz_on_) {   // 분석용 출력 (주행 계산과 무관): 이번 계획에서 견준 통과점 후보와 구간 후보(비용·닿는 몫)를 글로
    std::string & js = viz_cand_;
    js = "{\"nodes\":[";
    char vb[96];
    bool f1 = true;
    for (const auto & row : nodes) {
      for (const auto & q : row) {
        std::snprintf(vb, sizeof(vb), "%s[%.3f,%.3f,%.3f]", f1 ? "" : ",", q.sa, q.sb, q.d);
        js += vb;
        f1 = false;
      }
    }
    js += "],\"segs\":[";
    f1 = true;
    const auto add = [&](const std::optional<Seg> & m) {
        if (!m || !std::isfinite(m->cost) || m->pieces.empty()) {return;}
        std::snprintf(vb, sizeof(vb), "%s{\"c\":%.2f,\"b\":%.2f,\"p\":[", f1 ? "" : ",", m->cost, m->bad);
        js += vb;
        f1 = false;
        SdPath sp;
        sp.pieces = m->pieces;
        const double a = m->pieces.front().s0, b = m->pieces.back().s1;
        bool f2 = true;
        for (double s = a;; s += 0.1) {
          const double ss = std::min(s, b);
          std::snprintf(vb, sizeof(vb), "%s[%.3f,%.3f]", f2 ? "" : ",", ss, sp.eval(ss).d);
          js += vb;
          f2 = false;
          if (s >= b) {break;}
        }
        js += "]}";
      };
    for (const auto & m : memo_first) {add(m);}
    for (const auto & row : memo) {
      for (const auto & m : row) {add(m);}
    }
    for (const auto & m : memo_fin) {add(m);}
    js += "]}";
  }
  res.locked = any_lock && first_locked;
  res.candidates = n_seg;
  res.feasible = n_seg - n_col - n_over;   // 닿지 않고 줄 옆에서 옆 이동이 끝나는 구간 수
  char buf[128];
  if (!std::isfinite(best.cost)) {
    // 곡률·충돌·옆 이동 초과가 모두 비용이라 사실상 오지 않는다 (후보가 하나도 없을 때만)
    std::snprintf(buf, sizeof(buf), "no candidate (%d seg)", n_seg);
    res.why += buf;
    return res;   // prev_ 는 그대로: 다시 길이 나면 이어서 뽑는다
  }
  SdPath path;
  for (const auto & sg : best.segs) {
    path.pieces.insert(path.pieces.end(), sg.pieces.begin(), sg.pieces.end());
  }
  for (size_t i = 0; i < rw.size(); ++i) {
    const Node & q = nodes[i][static_cast<size_t>(best.pick[i])];
    res.pass.push_back({q.sa, q.sb, q.d});
  }
  // 이번에 고른 쪽을 줄마다 기억한다 (그 줄을 다 지날 때까지 유지)
  locks_.clear();
  for (size_t i = 0; i < rw.size(); ++i) {
    locks_.push_back({rw[i].s0, rw[i].s1, res.pass[i].d});
  }
  res.ok = true;
  res.path = path;
  res.cost = best.cost;
  res.hit_cost = best.bad();
  for (double q = s_car; q <= s_end + 1e-9; q += kStep) {
    res.samples.push_back({q, path.eval(q).d});
  }
  std::snprintf(buf, sizeof(buf), "rows %zu, seg %d/%d clean, cost %.3f%s", rw.size(), res.feasible, res.candidates,
    best.cost, best.cost >= kWOver ? " (HIT/OVER: 닿거나 급한 경로밖에 없음)" : "");
  res.why += buf;
  prev_ = path;
  return res;
}

}  // namespace ar_static_obstacle
