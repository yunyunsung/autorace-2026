#include "ar_cones/midline.hpp"

#include <algorithm>
#include <cmath>

namespace ar_cones
{

namespace
{
constexpr double kSliceStep = 0.10;    // 띠 간격 [m]
constexpr double kSliceHalf = 0.20;    // 띠마다 앞뒤로 보는 범위 [m] (콘 간격이 넓어도 양쪽이 잡히게)
constexpr double kWidthInit = 0.50;    // 폭을 아직 못 쟀을 때 [m] (규정 차로 폭 0.55)
constexpr double kMaxShift = 0.10;     // 띠 하나에 중심이 옮겨 갈 수 있는 거리 [m] (10cm 에 10cm = 45°)
constexpr double kMinWidth = 0.30;     // 이보다 좁은 띠는 건너뜀 [m] (차 폭 0.22 + 여유)
constexpr double kPairRowLink = 0.60;  // 콘 줄 정하기(pair_rows)에서 이을 콘 간격 한계 [m]
constexpr double kRowTurn = 50.0 * M_PI / 180.0;   // 줄을 이을 때 진행 방향이 이보다 꺾이면 다른 줄 [rad]
constexpr double kSeedY = 0.05;        // 줄 시작 콘: 왼쪽은 y > 이 값, 오른쪽은 y < −이 값 [m] (정면 콘은 시작으로 안 씀)
// 줄 시작 콘은 차 정면에서 18°~144° 옆에 있어야 한다 (ft-fsd-path-planning 의 색 모르는 콘 시작 조건 π/10 ~ π−π/5).
// 곡선으로 들어갈 때 바깥 줄이 차 앞을 가로지르면, 그 줄의 정면 콘(y 는 조금 양수)이 왼쪽 줄 시작으로 뽑혀 바깥 줄 콘끼리
// 게이트가 생기고 경로가 바깥 줄로 갔다. 직선 진입에서는 0.8m 안 콘이 다 18° 밖이라 예전과 같다
constexpr double kSeedAngMin = M_PI / 10.0;
constexpr double kSeedAngMax = M_PI - M_PI / 5.0;
constexpr double kExtendStep = 0.10;   // 짧은 경로를 상자 끝까지 늘일 때 점 간격 [m]
constexpr double kClusterMargin = 0.15;   // 클러스터링은 상자보다 이만큼 넓게 한다 [m] (콘 지름 + 여유)
// 콘이 맞붙어 늘어서면(틈 < cluster_tol) 줄 전체가 덩어리 하나로 묶여, 그 평균점이 휜 줄·비스듬한 줄에서는 콘에서 떨어진
// 곳에 찍힌다 (게이트가 콘 위로 지나감). 콘 하나보다 긴 덩어리는 kPieceStep 간격 조각으로 나눠 "붙은 콘 여러 개"로 본다.
// 콘 하나는 폭 5~12cm (cones_1110_190303) 라 대각선이 cone_max_len 을 넘지 않아 예전과 같다
constexpr double kPieceStep = 0.10;    // 조각 간격 [m]
}  // namespace

std::vector<Pt> filter_points(const std::vector<Pt> & raw, const MidlineConfig & cfg, double margin)
{
  std::vector<Pt> out;
  out.reserve(raw.size());
  for (const auto & p : raw) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < -kBodyRear - margin || p.x > cfg.x_max + margin ||
      p.y > cfg.y_left + margin || p.y < -cfg.y_right - margin)
    {
      continue;
    }
    // 차체 안의 점은 차를 든 손·발이다 (콘이면 이미 부딪힌 것)
    if (p.x <= kBodyFront && std::abs(p.y) <= kBodyHalfWidth) {continue;}
    out.push_back(p);
  }
  return out;
}

namespace
{
// 덩어리 하나 → Cluster. 콘 하나보다 길면(점 범위 대각선 > cone_max_len) 붙은 콘 줄로 보고 kPieceStep 간격 조각으로 나눈다.
// 조각 중심: 차에서 가까운 점부터 보며, 이미 정한 중심들에서 kPieceStep 넘게 떨어진 점을 새 중심으로 (휜 줄도 줄을 따라 놓인다).
// 점은 가장 가까운 중심의 조각에 넣고, 조각의 점 평균을 콘 위치로 쓴다.
// (라이다 덩어리를 콘 크기 기준으로 다시 나누는 것: FS 라이다 콘 검출에서 크기 밖 덩어리를 그대로 콘으로 쓰지 않는 것과 같은 취지)
void split_cluster(const std::vector<Pt> & pts, const std::vector<size_t> & members, double piece_max_y,
  double cone_max_len, std::vector<Cluster> & clusters)
{
  double x0 = INFINITY, x1 = -INFINITY, y0 = INFINITY, y1 = -INFINITY;
  for (size_t j : members) {
    x0 = std::min(x0, pts[j].x); x1 = std::max(x1, pts[j].x);
    y0 = std::min(y0, pts[j].y); y1 = std::max(y1, pts[j].y);
  }
  if (std::hypot(x1 - x0, y1 - y0) <= cone_max_len) {   // 콘 하나 (예전과 같다)
    Cluster c;
    c.n = static_cast<int>(members.size());
    for (size_t j : members) {c.c.x += pts[j].x / c.n; c.c.y += pts[j].y / c.n;}
    clusters.push_back(c);
    return;
  }
  std::vector<size_t> order = members;
  std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    return std::hypot(pts[a].x, pts[a].y) < std::hypot(pts[b].x, pts[b].y);
  });
  std::vector<Pt> seeds;
  for (size_t j : order) {
    bool far = true;
    for (const auto & s : seeds) {far = far && std::hypot(pts[j].x - s.x, pts[j].y - s.y) > kPieceStep;}
    if (far) {seeds.push_back(pts[j]);}
  }
  std::vector<Cluster> piece(seeds.size());
  for (size_t j : members) {
    size_t b = 0;
    for (size_t s = 1; s < seeds.size(); ++s) {
      if (std::hypot(pts[j].x - seeds[s].x, pts[j].y - seeds[s].y) <
        std::hypot(pts[j].x - seeds[b].x, pts[j].y - seeds[b].y)) {b = s;}
    }
    piece[b].c.x += pts[j].x;
    piece[b].c.y += pts[j].y;
    ++piece[b].n;
  }
  for (auto & c : piece) {
    if (c.n == 0) {continue;}
    c.c.x /= c.n;
    c.c.y /= c.n;
    // 차 옆 piece_max_y 밖 조각은 콘으로 쓰지 않는다 (점은 장애물로 남아 펴기에서 피한다). 협로 바깥 벽·긴 물체가
    // 가짜 콘 줄이 되어 진짜 콘 줄과 짝지어지던 것 (PR #8 리뷰 #9: 'wall outside' 배치, 벽이 차 옆 0.62m)
    if (std::abs(c.c.y) > piece_max_y) {continue;}
    clusters.push_back(c);
  }
}
}  // namespace

void cluster_points(
  const std::vector<Pt> & pts, const MidlineConfig & cfg, std::vector<Pt> & keep, std::vector<Pt> & noise,
  std::vector<Cluster> & clusters)
{
  // 상자 안 점은 100개 안팎이라 전부 비교한다 (O(n²))
  const double tol2 = cfg.cluster_tol * cfg.cluster_tol;
  std::vector<int> label(pts.size(), -1);
  std::vector<size_t> members, stack;
  for (size_t i = 0; i < pts.size(); ++i) {
    if (label[i] >= 0) {continue;}
    members.clear();
    stack.assign(1, i);
    label[i] = static_cast<int>(i);
    while (!stack.empty()) {
      const size_t j = stack.back();
      stack.pop_back();
      members.push_back(j);
      for (size_t k = 0; k < pts.size(); ++k) {
        if (label[k] >= 0) {continue;}
        const double dx = pts[k].x - pts[j].x, dy = pts[k].y - pts[j].y;
        if (dx * dx + dy * dy <= tol2) {
          label[k] = static_cast<int>(i);
          stack.push_back(k);
        }
      }
    }
    if (static_cast<int>(members.size()) < cfg.cluster_min) {
      // 차 바로 옆·앞(x ≤ cluster_near_x)은 노이즈 판정을 하지 않는다: 차 옆 콘은 비스듬히·차체에 가려 점이 1~2개만 찍힌다
      // (cones_1110_190303: x≈0.1, y≈±0.3 의 2점 덩어리가 실제 콘이었고, 버리면 부딪혔다)
      bool near = false;
      for (size_t j : members) {near = near || pts[j].x <= cfg.cluster_near_x;}
      if (!near) {
        for (size_t j : members) {noise.push_back(pts[j]);}
        continue;
      }
    }
    for (size_t j : members) {keep.push_back(pts[j]);}
    split_cluster(pts, members, cfg.piece_max_y, cfg.cone_max_len, clusters);
  }
}

Midline plan_midline(const std::vector<Pt> & raw, const MidlineConfig & cfg)
{
  return plan_midline(raw, cfg, {});
}

namespace
{
// 게이트(콘쌍 중점) 경로. 클러스터 중심들에서 "서로 마주보고 폭이 협로 범위인 콘쌍"의 중점을 모아
// 차 앞쪽으로 정렬해 잇는다. 한쪽 콘만 보여도(쌍이 없어도) 단일 콘 회피로 경로를 만든다.
// 콘 줄 정하기 (pair_rows): 차에 가까운 왼쪽(y>0)·오른쪽(y<0) 콘에서 시작해, 각 줄 끝 콘에서 kPairRowLink 안이고
// 진행 방향이 kRowTurn 넘게 꺾이지 않는 가장 가까운 콘을 번갈아 (더 가까운 쪽부터) 잇는다. +1 왼쪽, −1 오른쪽, 0 모름
// dirs (있으면): 콘마다 줄 방향 단위 벡터 (줄에서 앞뒤 콘을 이은 방향, 줄에 콘이 하나뿐이거나 줄이 없으면 차 정면 (1, 0))
std::vector<int> label_rows(const std::vector<Pt> & cones, double seed_max, std::vector<Pt> * dirs = nullptr)
{
  std::vector<int> row(cones.size(), 0);
  // 줄 끝 4개: 0 왼쪽 앞, 1 오른쪽 앞, 2 왼쪽 뒤, 3 오른쪽 뒤. 시작 콘에서 앞(차 정면 방향)으로도, 차 쪽(뒤)으로도 잇는다.
  // 뒤로 잇기: 시작 콘이 18° 조건으로 정면 쪽 가까운 콘을 건너뛰었을 때 그 콘을 같은 줄로 붙인다 (ft-fsd-path-planning 이
  // 차 앞·뒤 시작 콘 두 개로 줄을 시작하는 것과 같은 취지). 직선 진입에서는 시작 콘이 차 옆 콘이라 뒤로 이을 콘이 없다
  struct End {int idx = -1; Pt dir{1.0, 0.0};};
  End ends[4];
  std::vector<int> chain[4];   // 끝마다 이은 순서 (시작 콘은 앞 끝에만)
  for (int s = 0; s < 2; ++s) {
    double best = seed_max;
    for (size_t i = 0; i < cones.size(); ++i) {
      const double ang = std::abs(std::atan2(cones[i].y, cones[i].x));
      const bool ok = (s == 0 ? cones[i].y > kSeedY : cones[i].y < -kSeedY) && ang > kSeedAngMin && ang < kSeedAngMax;
      const double d = std::hypot(cones[i].x, cones[i].y);
      if (ok && row[i] == 0 && d < best) {best = d; ends[s].idx = static_cast<int>(i);}
    }
    if (ends[s].idx >= 0) {
      row[ends[s].idx] = s == 0 ? 1 : -1;
      chain[s].push_back(ends[s].idx);
      ends[s + 2].idx = ends[s].idx;
      ends[s + 2].dir = {-1.0, 0.0};
    }
  }
  const double cos_turn = std::cos(kRowTurn);
  for (;;) {
    int bs = -1, bj = -1;
    double bd = kPairRowLink;
    for (int s = 0; s < 4; ++s) {
      if (ends[s].idx < 0) {continue;}
      const Pt & a = cones[ends[s].idx];
      for (size_t j = 0; j < cones.size(); ++j) {
        if (row[j] != 0) {continue;}
        const double dx = cones[j].x - a.x, dy = cones[j].y - a.y, d = std::hypot(dx, dy);
        if (d >= bd || d < 1e-6) {continue;}
        if ((dx * ends[s].dir.x + dy * ends[s].dir.y) / d < cos_turn) {continue;}   // 너무 꺾임
        bd = d; bs = s; bj = static_cast<int>(j);
      }
    }
    if (bs < 0) {break;}
    const Pt & a = cones[ends[bs].idx];
    ends[bs].dir = {(cones[bj].x - a.x) / bd, (cones[bj].y - a.y) / bd};
    ends[bs].idx = bj;
    row[bj] = bs % 2 == 0 ? 1 : -1;
    chain[bs].push_back(bj);
  }
  if (dirs) {
    dirs->assign(cones.size(), Pt{1.0, 0.0});
    for (int side = 0; side < 2; ++side) {
      // 줄 순서 = 뒤로 이은 것(거꾸로) + 시작 콘부터 앞으로 이은 것. 방향은 앞뒤 이웃 콘을 이은 방향 (차 정면 쪽)
      std::vector<int> ch(chain[side + 2].rbegin(), chain[side + 2].rend());
      ch.insert(ch.end(), chain[side].begin(), chain[side].end());
      for (size_t k = 0; k < ch.size() && ch.size() >= 2; ++k) {
        const Pt & a = cones[ch[k > 0 ? k - 1 : 0]], & b = cones[ch[k + 1 < ch.size() ? k + 1 : k]];
        const double l = std::hypot(b.x - a.x, b.y - a.y);
        if (l > 1e-6) {(*dirs)[ch[k]] = {(b.x - a.x) / l, (b.y - a.y) / l};}
      }
    }
  }
  return row;
}

std::vector<Pt> gate_path(const std::vector<Cluster> & clusters, const MidlineConfig & cfg,
  std::vector<Pt> & out_gates, double width_hint, double & width_out)
{
  std::vector<Pt> cones;
  for (const auto & c : clusters) {cones.push_back(c.c);}
  std::vector<Pt> rdir(cones.size(), Pt{1.0, 0.0});   // 콘마다 줄 방향 (pair_rows 가 아니면 차 정면)
  const std::vector<int> row = cfg.pair_rows ? label_rows(cones, cfg.seed_max, &rdir) : std::vector<int>(cones.size(), 0);
  std::vector<Pt> gates;
  double wsum = 0.0;

  // 1) 마주보는 콘쌍의 중점: 두 콘의 y 부호가 다르거나(좌우) 폭이 협로 범위면 게이트
  const double w2min = cfg.gate_min_w, w2max = cfg.gate_max_w;
  for (size_t i = 0; i < cones.size(); ++i) {
    for (size_t j = i + 1; j < cones.size(); ++j) {
      const double dx = cones[i].x - cones[j].x, dy = cones[i].y - cones[j].y;
      const double w = std::sqrt(dx * dx + dy * dy);
      if (w < w2min || w > w2max) {continue;}
      // 두 콘이 진행축(x)을 사이에 두고 벌어져야 협로를 가로지르는 게이트다 (같은 쪽 줄의 앞뒤 콘 제외)
      // 주로 협로를 가로질러 벌어진 쌍만: 두 콘 줄 방향(평균)으로 잰 앞뒤 거리가 w·cos30° 이하 (줄 법선에서 ±60° 안).
      // FSD 콘 매칭(ft-fsd-path-planning cone_matching)처럼 차 정면이 아니라 콘 줄 방향의 법선 쪽에서 짝을 찾는다:
      // 비스듬히·곡선으로 들어가 줄이 차 정면에서 틀어져도 협로를 가로지르는 쌍을 고른다. 줄 방향이 차 정면이면 예전(|dy| ≥ w/2)과 같다
      Pt t{rdir[i].x + rdir[j].x, rdir[i].y + rdir[j].y};
      const double tl = std::hypot(t.x, t.y);
      t = tl > 1e-6 ? Pt{t.x / tl, t.y / tl} : Pt{1.0, 0.0};
      if (std::abs(dx * t.x + dy * t.y) > 0.5 * std::sqrt(3.0) * w) {continue;}
      if (row[i] != 0 && row[i] == row[j]) {continue;}   // 같은 줄 콘끼리는 쌍이 아니다 (pair_rows)
      gates.push_back({(cones[i].x + cones[j].x) / 2.0, (cones[i].y + cones[j].y) / 2.0});
      wsum += w;
    }
  }
  width_out = gates.empty() ? 0.0 : wsum / static_cast<double>(gates.size());

  // 2) 게이트가 하나도 없으면(콘이 한 줄만 보임): 콘 줄 방향에 수직으로, 차가 있는 쪽(협로 안쪽)으로 반 폭.
  //    줄: 차에 가까운 콘부터 row_link 안의 가장 가까운 콘을 차례로 잇는다. 줄 방향 = 이웃 콘을 이은 방향 (콘 하나면 차 정면).
  //    어느 쪽이 협로인지는 y 부호가 아니라 차가 줄의 어느 쪽에 있는지로 정한다 (차는 늘 협로 안에 있다. 심한 곡선에서
  //    바깥 줄이 차 앞을 가로질러도 틀리지 않게). 반 폭은 최근에 잰 협로 폭 (없으면 게이트 폭 범위 가운데)
  if (gates.empty()) {
    // 폭을 아직 못 쟀으면 규정 폭 기준 (예전 게이트 폭 범위 가운데는 gate_max_w 1.2 에서 0.375 라, 폭 0.5 협로에서 반대쪽 줄에 붙었다)
    const double half = width_hint > 0.0 ? 0.5 * width_hint : cfg.half_init;
    std::vector<bool> used(cones.size(), false);
    for (;;) {
      int start = -1;
      for (size_t i = 0; i < cones.size(); ++i) {
        if (!used[i] && (start < 0 || std::hypot(cones[i].x, cones[i].y) < std::hypot(cones[start].x, cones[start].y))) {
          start = static_cast<int>(i);
        }
      }
      if (start < 0) {break;}
      std::vector<size_t> row{static_cast<size_t>(start)};
      used[start] = true;
      for (;;) {
        int next = -1;
        double best = cfg.row_link;
        for (size_t i = 0; i < cones.size(); ++i) {
          const double d = std::hypot(cones[i].x - cones[row.back()].x, cones[i].y - cones[row.back()].y);
          if (!used[i] && d < best) {best = d; next = static_cast<int>(i);}
        }
        if (next < 0) {break;}
        row.push_back(static_cast<size_t>(next));
        used[next] = true;
      }
      auto dir_at = [&](size_t k) {   // 줄 방향 (단위 벡터)
        Pt d{1.0, 0.0};
        if (k + 1 < row.size()) {d = {cones[row[k + 1]].x - cones[row[k]].x, cones[row[k + 1]].y - cones[row[k]].y};}
        else if (k > 0) {d = {cones[row[k]].x - cones[row[k - 1]].x, cones[row[k]].y - cones[row[k - 1]].y};}
        const double l = std::max(std::hypot(d.x, d.y), 1e-9);
        return Pt{d.x / l, d.y / l};
      };
      // 차(원점)가 줄의 왼쪽(+1)인지 오른쪽(−1)인지: 차에 가장 가까운 콘의 줄 방향 기준
      const Pt d0 = dir_at(0), s0 = cones[row[0]];
      const double car_side = d0.x * (0.0 - s0.y) - d0.y * (0.0 - s0.x) >= 0.0 ? 1.0 : -1.0;
      for (size_t k = 0; k < row.size(); ++k) {
        const Pt d = dir_at(k), c = cones[row[k]];
        gates.push_back({c.x - car_side * half * d.y, c.y + car_side * half * d.x});   // 왼쪽 법선 (−dy, dx) × 차 쪽
      }
    }
  }

  // 3) 앞쪽(x) 순으로 정렬하고, 같은 x 대역이 겹치면 평균내 하나로 (중복 게이트 제거)
  std::sort(gates.begin(), gates.end(), [](const Pt & a, const Pt & b) {return a.x < b.x;});
  out_gates = gates;
  std::vector<Pt> path;
  path.push_back({0.0, 0.0});
  double cy = 0.0;
  // x 가 0.08 안으로 모인 게이트들은 하나로 합친다: 그룹의 x·y 평균. 예전엔 그룹 첫 x 에 y 를 (이전+새)/2 로 거듭 섞어
  // 나중 게이트일수록 무게가 커졌고, 굽은 곳에서는 나중(앞쪽) 게이트가 더 안쪽이라 경로점이 그 x 의 가운데보다 안쪽에 찍혔다
  // (bag cones_m8_1113_204742 6.6s: x 0.41 점이 +0.074, 그 x 근처 게이트는 +0.03. 차가 안쪽 줄에 5~9cm 로 붙어 감)
  double gx = 0.0, gy = 0.0, gx0 = 0.0;
  int gn = 0;
  auto flush = [&]() {
    if (gn == 0) {return;}
    // 중심이 한 번에 너무 튀지 않게 (프레임 내 급커브 방지)
    const double y = std::clamp(gy / gn, cy - kMaxShift, cy + kMaxShift);
    cy = y;
    path.push_back({gx / gn, y});
    gx = gy = 0.0;
    gn = 0;
  };
  for (const auto & g : gates) {
    if (g.x <= 0.05) {continue;}
    if (gn > 0 && g.x - gx0 >= 0.08) {flush();}
    if (gn == 0) {gx0 = g.x;}
    gx += g.x;
    gy += g.y;
    ++gn;
  }
  flush();
  if (path.size() < 2) {return {};}
  return path;
}

// 직전 경로와 블렌딩 (같은 x 근처 점의 y 를 섞어 프레임 간 흔들림을 줄인다)
std::vector<Pt> smooth_path(const std::vector<Pt> & cur, const std::vector<Pt> & prev, double a)
{
  if (prev.size() < 2 || a <= 0.0) {return cur;}
  std::vector<Pt> out = cur;
  for (auto & p : out) {
    // prev 에서 x 가 가장 가까운 점
    const Pt * best = nullptr;
    double bd = 0.15;   // 15cm 안에서만 섞는다
    for (const auto & q : prev) {
      const double d = std::abs(q.x - p.x);
      if (d < bd) {bd = d; best = &q;}
    }
    if (best) {p.y = a * best->y + (1.0 - a) * p.y;}
  }
  return out;
}

// 공간 스무딩: 꺾인 경로점을 Catmull-Rom 스플라인으로 촘촘히(step 간격) 리샘플링한다.
// 원래 점을 모두 지나면서 그 사이를 부드러운 곡선으로 채워, Pure Pursuit 조향이 확 튀지 않게 한다.
// (자율주행 경로계획의 표준 — 들로네/게이트 중점 뒤 스플라인 보간)
std::vector<Pt> spline_smooth(const std::vector<Pt> & p, double step)
{
  const size_t n = p.size();
  if (n < 3) {return p;}   // 점이 너무 적으면 그대로 (직선)
  std::vector<Pt> out;
  out.push_back(p.front());
  for (size_t i = 0; i + 1 < n; ++i) {
    // 구간 i→i+1 을 Catmull-Rom 으로. 양 끝은 이웃 점을 복제해 접선을 만든다
    const Pt & p0 = (i == 0) ? p[i] : p[i - 1];
    const Pt & p1 = p[i];
    const Pt & p2 = p[i + 1];
    const Pt & p3 = (i + 2 < n) ? p[i + 2] : p[i + 1];
    const double seg = std::sqrt((p2.x - p1.x) * (p2.x - p1.x) + (p2.y - p1.y) * (p2.y - p1.y));
    const int steps = std::max(1, static_cast<int>(seg / step));
    for (int s = 1; s <= steps; ++s) {
      const double t = static_cast<double>(s) / steps;
      const double t2 = t * t, t3 = t2 * t;
      // Catmull-Rom 기저 (장력 0.5)
      const double b0 = -0.5 * t3 + t2 - 0.5 * t;
      const double b1 = 1.5 * t3 - 2.5 * t2 + 1.0;
      const double b2 = -1.5 * t3 + 2.0 * t2 + 0.5 * t;
      const double b3 = 0.5 * t3 - 0.5 * t2;
      out.push_back({
        b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
        b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y});
    }
  }
  return out;
}
}  // namespace

// 경로 펴기 (MidlineConfig::straighten 설명). x 가 앞으로만 늘어나는 경로만 편다 (아니면 그대로)
std::vector<Pt> straighten_path(const std::vector<Pt> & path, const std::vector<Pt> & obstacles,
  const MidlineConfig & cfg)
{
  constexpr double h = 0.10;     // 리샘플 간격 [m]
  constexpr int kRounds = 8;     // 제약 고정 → 다시 풀기 반복
  if (cfg.straighten <= 0.0 || path.size() < 2) {return path;}
  for (size_t i = 1; i < path.size(); ++i) {
    if (path[i].x <= path[i - 1].x) {return path;}
  }
  // 1) x 간격 h 로 다시 뽑는다 (원점부터 경로 끝까지)
  std::vector<double> xs, y0;
  size_t j = 0;
  for (double x = path.front().x; x <= path.back().x + 1e-9; x += h) {
    while (j + 2 < path.size() && path[j + 1].x < x) {++j;}
    const Pt & a = path[j], & b = path[j + 1];
    const double u = std::clamp((x - a.x) / (b.x - a.x), 0.0, 1.0);
    xs.push_back(x);
    y0.push_back(a.y + u * (b.y - a.y));
  }
  const size_t n = xs.size();
  if (n < 4) {return path;}

  // 2) 콘 점 때문에 못 가는 y 범위 (점마다): 점 q 의 반대편으로 kBodyHalfWidth + margin 이상
  const double r = kBodyHalfWidth + cfg.straighten_margin;
  std::vector<double> lo(n, -1e9), hi(n, 1e9);
  for (size_t i = 0; i < n; ++i) {
    double clo = -1e9, chi = 1e9;   // 콘 점만으로 정한 범위
    for (const auto & q : obstacles) {
      const double dx = q.x - xs[i];
      if (std::abs(dx) >= r) {continue;}
      const double w = std::sqrt(r * r - dx * dx);
      if (q.y >= y0[i]) {chi = std::min(chi, q.y - w);} else {clo = std::max(clo, q.y + w);}
    }
    lo[i] = std::max(clo, y0[i] - cfg.straighten_max_dev);
    hi[i] = std::min(chi, y0[i] + cfg.straighten_max_dev);
    if (clo > chi) {
      // 양쪽 콘이 다 가까워 여유를 못 지킴: 양쪽 콘에서 같은 거리(가운데)에 고정한다. 예전엔 게이트 중심선 y0 를 썼는데,
      // 곡선에서 중심선이 안쪽 줄로 치우쳐 좁은 곳마다 안쪽 콘에 붙었다 (bag cones_m8_1113_203226 8.5s: x 0.5 에서
      // 중심선 +0.135, 양쪽 같은 거리 +0.073. 이 주행 펴기 표본의 10% 가 이 경우였고 왼쪽 안쪽 줄을 스치며 갔다)
      lo[i] = hi[i] = std::clamp(0.5 * (clo + chi), y0[i] - cfg.straighten_max_dev, y0[i] + cfg.straighten_max_dev);
    } else if (lo[i] > hi[i]) {
      lo[i] = hi[i] = y0[i];   // 콘 범위가 중심선에서 straighten_max_dev 밖: 중심선 그대로 (예전과 같다)
    }
  }

  // 3) (I + λ·DᵀD/h⁴) y = y0 를 풀고, 범위를 넘은 점은 경계에 고정해 다시 푼다. 첫 점(차)은 y0 에 고정
  const double lam = cfg.straighten / (h * h * h * h);
  std::vector<double> pin(n, NAN);
  pin[0] = y0[0];
  std::vector<double> y(n);
  for (int round = 0; round < kRounds; ++round) {
    std::vector<std::vector<double>> A(n, std::vector<double>(n + 1, 0.0));
    for (size_t i = 0; i < n; ++i) {A[i][i] += 1.0; A[i][n] += y0[i];}
    for (size_t i = 1; i + 1 < n; ++i) {
      const size_t id[3] = {i - 1, i, i + 1};
      const double c[3] = {1.0, -2.0, 1.0};
      for (int a = 0; a < 3; ++a) {
        for (int b = 0; b < 3; ++b) {A[id[a]][id[b]] += lam * c[a] * c[b];}
      }
    }
    for (size_t i = 0; i < n; ++i) {
      if (std::isnan(pin[i])) {continue;}
      std::fill(A[i].begin(), A[i].end(), 0.0);
      A[i][i] = 1.0;
      A[i][n] = pin[i];
    }
    // 가우스 소거 (n ≤ 30 정도라 그냥 푼다)
    for (size_t c = 0; c < n; ++c) {
      size_t p = c;
      for (size_t k = c + 1; k < n; ++k) {if (std::abs(A[k][c]) > std::abs(A[p][c])) {p = k;}}
      std::swap(A[c], A[p]);
      if (std::abs(A[c][c]) < 1e-12) {return path;}
      for (size_t k = c + 1; k < n; ++k) {
        const double f = A[k][c] / A[c][c];
        if (f == 0.0) {continue;}
        for (size_t m = c; m <= n; ++m) {A[k][m] -= f * A[c][m];}
      }
    }
    for (size_t c = n; c-- > 0; ) {
      double s = A[c][n];
      for (size_t m = c + 1; m < n; ++m) {s -= A[c][m] * y[m];}
      y[c] = s / A[c][c];
    }
    bool changed = false;
    for (size_t i = 1; i < n; ++i) {
      if (!std::isnan(pin[i])) {continue;}
      if (y[i] < lo[i] - 1e-4) {pin[i] = lo[i]; changed = true;}
      if (y[i] > hi[i] + 1e-4) {pin[i] = hi[i]; changed = true;}
    }
    if (!changed) {break;}
  }
  std::vector<Pt> out(n);
  for (size_t i = 0; i < n; ++i) {out[i] = {xs[i], std::clamp(y[i], lo[i], hi[i])};}
  out[0] = path.front();
  return out;
}

Midline plan_midline(const std::vector<Pt> & raw, const MidlineConfig & cfg,
  const std::vector<Pt> & prev_path, double width_hint)
{
  Midline m;
  // 상자보다 kClusterMargin 넓게 묶은 다음 상자로 자른다: 상자 끝에 걸쳐 점 1~2개만 상자 안에 든 콘을 노이즈로 버리지 않게
  // (cones_1110_190303: 상자를 먼저 자르면 버린 점 83개 중 대부분이 상자 끝 y≈±0.5 나 차 옆 콘이었다)
  std::vector<Pt> keep, noise;
  std::vector<Cluster> cl;
  cluster_points(filter_points(raw, cfg, kClusterMargin), cfg, keep, noise, cl);
  m.points = filter_points(keep, cfg);
  m.noise = filter_points(noise, cfg);
  for (const auto & c : cl) {
    if (!filter_points({c.c}, cfg, cfg.cluster_tol).empty()) {m.clusters.push_back(c);}
  }
  if (m.points.empty()) {return m;}

  // ── 게이트(콘쌍 중점) 방식: 클러스터 중심들로 경로를 만들고 공간·시간 스무딩 ──
  if (cfg.use_gate) {
    std::vector<Pt> p = gate_path(m.clusters, cfg, m.gates, width_hint, m.width);
    if (cfg.spline_step > 0.0) {p = spline_smooth(p, cfg.spline_step);}   // 공간: 꺾인 선 → 부드러운 곡선
    p = smooth_path(p, prev_path, cfg.gate_smooth);                       // 시간: 직전 경로와 블렌딩
    // 경로가 상자 끝보다 짧으면 마지막 방향으로 상자 끝까지 늘인다. 그래야 아래 펴기의 콘 간격 조건이 경로 끝 너머 콘에도
    // 걸린다 (짧은 경로의 직선 연장이 앞 콘에 붙어 지나가 차가 걸리던 것, bag 1112_172213)
    if (p.size() >= 2) {
      const Pt a = p[p.size() - 2], b = p.back();
      const double l = std::hypot(b.x - a.x, b.y - a.y);
      // 방향은 차 정면에서 extend_max_deg 까지로 자르고, 길이는 extend_max_len 까지 (예전엔 72° 까지·1.5m 라 꼬리가 옆으로
      // 길게 빠져 상자를 0.9m 넘게 벗어나고 앞쪽 경로도 그쪽으로 끌렸다, PR #8 리뷰 #9). 늘이기 자체는 경로 끝 너머 콘과
      // 간격을 지키는 데 필요해 남기고 강도만 낮춘다
      if (l > 1e-6 && b.x - a.x > 0.3 * l) {
        double ux = (b.x - a.x) / l, uy = (b.y - a.y) / l;
        const double max_ang = cfg.extend_max_deg * M_PI / 180.0;
        if (std::atan2(std::abs(uy), ux) > max_ang) {
          ux = std::cos(max_ang);
          uy = std::copysign(std::sin(max_ang), uy);
        }
        for (double s = kExtendStep; p.back().x + 1e-9 < cfg.x_max && s <= cfg.extend_max_len + 1e-9; s += kExtendStep) {
          p.push_back({b.x + ux * s, b.y + uy * s});
        }
      }
    }
    m.path = straighten_path(p, m.points, cfg);                           // 협로 안에서 펴기 (straighten > 0)
    return m;
  }

  m.path.push_back({0.0, 0.0});
  double c = 0.0, width = kWidthInit;
  // 벽·가로막힘 판정은 하지 않는다 (협로에 벽이 올 일이 없다). 좁은 띠는 건너뛰고 어떻게든 경로를 잇는다
  for (double xs = kSliceStep; xs <= cfg.x_max + 1e-9; xs += kSliceStep) {
    double L = INFINITY, R = -INFINITY;
    for (const auto & p : m.points) {
      if (std::abs(p.x - xs) > kSliceHalf) {continue;}
      if (p.y > c) {L = std::min(L, p.y);} else {R = std::max(R, p.y);}
    }
    double cn;
    if (std::isfinite(L) && std::isfinite(R)) {
      // 좁으면 건너뜀: 굽은 곳에서 옆 콘과 앞쪽 다른 줄 콘이 한 띠에 같이 잡힌 것 등
      if (L - R < kMinWidth) {continue;}
      width = L - R;
      m.width = width;
      cn = (L + R) / 2.0;
    } else if (std::isfinite(L)) {
      cn = L - width / 2.0;
    } else if (std::isfinite(R)) {
      cn = R + width / 2.0;
    } else {
      continue;
    }
    c = std::clamp(cn, c - kMaxShift, c + kMaxShift);
    m.path.push_back({xs, c});
  }
  if (m.path.size() < 2) {m.path.clear();}   // 중심이 하나도 없음 (점이 차 옆·뒤에만 있는 출구 등)
  m.path = straighten_path(m.path, m.points, cfg);   // 협로 안에서 펴기 (straighten > 0)
  return m;
}

}  // namespace ar_cones
