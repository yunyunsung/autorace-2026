#include "ar_static_obstacle/lane_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace ar_static_obstacle
{

namespace
{
constexpr double kLaneHyst = 0.03;   // 차선 번호를 바꾸는 여유 [m] (경계 근처에서 오가지 않게)
// 평행선 맞춤 (bag 11-13 so_1113_173849·174004·174104 분석, ~/analysis/m7_entry_1113)
// 방향 찾는 범위. 추적 중: 지금 추적 중인 차선 방향 ± (차 방향 기준이면 회피 중 차가 차선 대비 30~70° 돌 때 진짜 방향이
// 범위 밖으로 나가 틀린 답·못 맞춤이 됐다, 실차 so_1113_212023). 처음: 차 방향 ± (so_1113_211859 출발 때 차선 대비 −32°)
constexpr double kSpanTrack = 30.0 * M_PI / 180.0;
constexpr double kSpanInit = 45.0 * M_PI / 180.0;
constexpr double kKernel = 0.03;       // 맞는 점으로 보는 거리 [m] (DA 점 0.7~1.0m 오차 중앙 1cm, 80% 3cm)
constexpr double kMinInlier = 0.5;     // 맞는 점이 이보다 적으면 맞춤을 버린다 (곡선 구간·가려짐: 평행 직선이 아니다).
                                       // 문턱 없이 매 프레임 당기므로 0.3 보다 높게: 실차 so_1113_214407 에서 맞는 맞춤 60~99%, 틀린 맞춤 30~47%
// Frenet 축을 정하기 전(settle): 노드가 먼 LL 점까지 바닥 칸 단위로 고르게 주므로 가까운 굵은 엉뚱한 선(입구의 노란 선 등)
// 점이 섞여 맞는 비율이 낮다. 실차 so_1114_200529·204059·204226 출발 순간 진짜 방향 맞춤의 맞는 비율 0.37~0.59
constexpr double kMinInlierSettle = 0.35;
constexpr size_t kMinPoints = 10;
// 칼만 필터 (방향 th, 옆 거리 d 를 따로). 측정 = 그 프레임 점만으로 맞춘 평행선 (프레임끼리 독립이어야 필터가 맞다:
// 여러 프레임 점을 쌓아 매번 다시 맞추면 같은 점이 거듭 쓰여, 틀린 첫 장도 '계속 같은 답' 으로 확신해 버린다).
// 여러 장 평균은 필터가 한다. 측정 오차는 한 장 맞춤 기준 (bag 11-13: 비스듬할 때 한 장 방향 오차 중앙 1~4°)
constexpr double kDeg = M_PI / 180.0;
constexpr double kRth = (2.5 * kDeg) * (2.5 * kDeg);   // 측정 분산: 방향
constexpr double kRd = 0.02 * 0.02;                    //            옆 거리
constexpr double kQratio = 0.0265;                     // 한 장마다 더하는 분산 = 측정 분산 × 이 값 → 자리 잡으면 한 장에 15% 반영 (예전 blend)
constexpr double kP0th = (15.0 * kDeg) * (15.0 * kDeg);   // 처음·재초기화 분산: 첫 장은 크게 의심 → 다음 장들이 크게 반영
constexpr double kP0d = 0.15 * 0.15;
constexpr double kGate = 3.0;                          // 측정이 예상에서 이 σ 넘게 어긋나면 이상치
constexpr int kReinitAfter = 4;                        // 방향 이상치가 이만큼 연속이면 방향만 다시 잡는다
constexpr double kLaneAmbig = 0.15;                    // 옆 거리 차이가 이보다 크면(반 차선 0.26 에 가까움) 차선이 애매해 안 쓴다 [m]
constexpr double kConfTh = 3.0 * kDeg;                 // confident: 방향 1σ 이 안 + 옆 거리 1σ 이 안
constexpr double kConfD = 0.05;

double wrap(double a, double w)   // [-w/2, w/2)
{
  return a - w * std::floor(a / w + 0.5);
}

// 방향 th 에서 점들의 위상 (차선 중심 기준 d mod w) 으로 가장 많이 맞는 c 와 점수
struct PhaseScore
{
  double c, score;
};

PhaseScore best_phase(
  const std::vector<Point2> & centers, const std::vector<Point2> & lines, double th, double w)
{
  constexpr int kBins = 104;   // 0.5cm
  double hist[kBins] = {0.0};
  const double sn = std::sin(th), cs = std::cos(th);
  auto add = [&](const Point2 & p, double off) {
      double ph = (-sn * p.x + cs * p.y - off) / w;
      ph -= std::floor(ph);
      hist[std::min(kBins - 1, static_cast<int>(ph * kBins))] += 1.0;
    };
  for (const auto & p : centers) {add(p, 0.0);}
  for (const auto & p : lines) {add(p, 0.5 * w);}
  const int half = static_cast<int>(std::ceil(kKernel / w * kBins));
  PhaseScore best{0.0, -1.0};
  for (int b = 0; b < kBins; ++b) {
    double sc = 0.0;
    for (int k = -half; k <= half; ++k) {
      const double r = k * w / kBins / kKernel;
      sc += hist[((b + k) % kBins + kBins) % kBins] * std::max(0.0, 1.0 - r * r);
    }
    if (sc > best.score) {best = {(b + 0.5) * w / kBins, sc};}
  }
  return best;
}
}  // namespace

std::optional<LaneFamily> fit_lane_family(
  const std::vector<Point2> & centers, const std::vector<Point2> & lines, double th0, double span,
  double lane_width, double min_inlier)
{
  const size_t n = centers.size() + lines.size();
  if (n < kMinPoints) {
    return std::nullopt;
  }
  // 1° 간격으로 찾고, 가장 좋은 곳 ±1° 를 0.1° 간격으로
  double best_th = th0, best_sc = -1.0;
  const double coarse = M_PI / 180.0;
  for (double th = th0 - span; th <= th0 + span + 1e-9; th += coarse) {
    const auto ps = best_phase(centers, lines, th, lane_width);
    if (ps.score > best_sc) {best_sc = ps.score; best_th = th;}
  }
  const double center_th = best_th;
  for (double th = center_th - coarse; th <= center_th + coarse + 1e-9; th += 0.1 * coarse) {
    const auto ps = best_phase(centers, lines, th, lane_width);
    if (ps.score > best_sc) {best_sc = ps.score; best_th = th;}
  }
  const auto ps = best_phase(centers, lines, best_th, lane_width);
  // c 정밀화: 맞는 점의 위상 차 평균
  const double sn = std::sin(best_th), cs = std::cos(best_th);
  double sum = 0.0;
  size_t in = 0;
  auto acc = [&](const Point2 & p, double off) {
      const double r = wrap(-sn * p.x + cs * p.y - off - ps.c, lane_width);
      if (std::abs(r) < kKernel) {sum += r; ++in;}
    };
  for (const auto & p : centers) {acc(p, 0.0);}
  for (const auto & p : lines) {acc(p, 0.5 * lane_width);}
  const double inlier = static_cast<double>(in) / static_cast<double>(n);
  if (inlier < (min_inlier > 0.0 ? min_inlier : kMinInlier)) {
    return std::nullopt;
  }
  LaneFamily f;
  f.th = best_th;
  f.c = ps.c + sum / static_cast<double>(in);
  f.inlier = inlier;
  f.n = n;
  return f;
}

Line shift_line(const Line & l, double d)
{
  return {l.slope, l.offset + d * std::sqrt(1.0 + l.slope * l.slope)};
}

void LaneTracker::reset(int start_lane)
{
  init_ = false;
  limit_.reset();
  start_lane_ = start_lane;
  lane_ = start_lane;
  residual_ = 0.0;
  fit_info_ = {};
  var_th_ = kP0th;
  var_d_ = kP0d;
  outliers_ = 0;
}

void LaneTracker::init_center_world(double px, double py, double th)
{
  px_ = px;
  py_ = py;
  th_ = th;
  init_ = true;
  lane_ = start_lane_;
  residual_ = 0.0;
  var_th_ = kRth;
  var_d_ = kRd;
  outliers_ = 0;
}

bool LaneTracker::confident() const
{
  return init_ && std::sqrt(var_th_) < kConfTh && std::sqrt(var_d_) < kConfD;
}

double LaneTracker::heading_sigma() const {return std::sqrt(var_th_);}
double LaneTracker::offset_sigma() const {return std::sqrt(var_d_);}

Line LaneTracker::center_base(const Pose2 & p) const
{
  // 월드 점·방향 → base_link
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  const double dx = px_ - p.x, dy = py_ - p.y;
  const double bx = c * dx + s * dy, by = -s * dx + c * dy;
  const double slope = std::tan(th_ - p.yaw);
  return {slope, by - slope * bx};
}

void LaneTracker::set_center_from_base(const Line & l, const Pose2 & p)
{
  // base_link 직선 위 점 (0, offset), 방향 atan(slope) → 월드
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  px_ = p.x - s * l.offset;
  py_ = p.y + c * l.offset;
  th_ = p.yaw + std::atan(l.slope);
}

Line LaneTracker::lane_line(int k, const Pose2 & pose) const
{
  return shift_line(center_base(pose), (1 - k) * cfg_.lane_width);
}

std::optional<Line> LaneTracker::measure(const Pose2 & pose, const LanePoints & now)
{
  // 이번 프레임 점을 월드로
  std::vector<Point2> centers, lines;
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  for (const auto & b : now.centers) {centers.push_back({pose.x + c * b.x - s * b.y, pose.y + s * b.x + c * b.y});}
  for (const auto & b : now.lines) {lines.push_back({pose.x + c * b.x - s * b.y, pose.y + s * b.x + c * b.y});}
  fit_info_.centers = centers.size();
  fit_info_.lines = lines.size();
  // 추적 중이면 지금 차선 방향 근처에서, 못 찾으면(방향을 잃었을 때) 차 방향 근처를 넓게
  std::optional<LaneFamily> fam;
  if (limit_) {
    // 방향 범위가 정해졌으면(노드가 Frenet 축을 정한 뒤) 그 안에서만 찾는다. 3차선 구간은 직선이라 축에서 크게 벗어날 일이 없다
    fam = fit_lane_family(centers, lines, limit_->first, limit_->second, cfg_.lane_width, settle_ ? kMinInlierSettle : 0.0);
  } else if (init_) {
    fam = fit_lane_family(centers, lines, th_, kSpanTrack, cfg_.lane_width, settle_ ? kMinInlierSettle : 0.0);
  }
  if (!fam && !limit_) {
    fam = fit_lane_family(centers, lines, pose.yaw, kSpanInit, cfg_.lane_width, settle_ ? kMinInlierSettle : 0.0);
  }
  fit_info_.ok = fam.has_value();
  fit_info_.inlier = fam ? fam->inlier : 0.0;
  if (!fam) {
    return std::nullopt;
  }
  // 묶음의 차선 중심선 하나 → base_link 직선. 차 위치의 d 를 빼고 차 방향과의 각으로 나눠 x = 0 절편으로
  const double rel = fam->th - pose.yaw;
  const double cr = std::cos(rel);
  if (cr < 0.5) {
    return std::nullopt;   // 차가 차선에 60° 넘게 돌았다
  }
  const double slope = std::tan(rel);
  const double d_car = -std::sin(fam->th) * pose.x + std::cos(fam->th) * pose.y;
  const double b0 = (fam->c - d_car) / cr, step = cfg_.lane_width / cr;
  // 어느 차선 중심인가: 추적 중이면 지금 차선의 예상 중심(x_ref 에서)에 가장 가까운 것.
  // 처음이면 차(뒷바퀴 축, x = 0)에 가장 가까운 것 = start_lane 중심 (차를 시작 차선에 놓고 켠다).
  // 예전에는 DA 점 중 x_ref(0.9 m 앞)에 가장 가까운 것이었는데, 차를 차선에 37° 틀어 놓자 0.9 m 앞은 옆으로 0.54 m(한 차선)
  // 떨어져 옆 차선을 가운데로 잡았다 → 도로 지도가 한 칸 밀려 처음부터 왼쪽 차선 밖으로 피했다 (실차 so_1114_211924)
  const double k = init_ ? [&]() {
      const Line pred = lane_line(lane_, pose);
      return std::round((pred.slope * cfg_.x_ref + pred.offset - slope * cfg_.x_ref - b0) / step);
    }() : std::round(-b0 / step);
  return Line{slope, b0 + k * step};
}

bool LaneTracker::update(const Pose2 & pose, const LanePoints & points)
{
  // 새 점이 없으면 오도메트리만 (같은 점으로 또 당기지 않는다)
  const std::optional<Line> meas = (points.centers.empty() && points.lines.empty()) ?
    std::nullopt : measure(pose, points);
  if (!meas) {
    if (init_) {
      update_lane(pose);
    }
    return false;
  }
  const Line m = shift_line(*meas, (lane_ - 1) * cfg_.lane_width);   // 가운데 차선 중심 기준
  if (!init_) {
    lane_ = start_lane_;
    set_center_from_base(m, pose);
    init_ = true;
    residual_ = 0.0;
    var_th_ = kP0th;   // 첫 장은 크게 의심한다
    var_d_ = kP0d;
    outliers_ = 0;
    return true;
  }
  // 예상(지금 월드 직선)과 측정을 차 기준 방향·옆 거리로 비교
  const Line pred = center_base(pose);
  residual_ = (m.slope - pred.slope) * cfg_.x_ref + (m.offset - pred.offset);
  const double th_p = std::atan(pred.slope), th_m = std::atan(m.slope);
  const double d_p = pred.offset * std::cos(th_p), d_m = m.offset * std::cos(th_m);   // 차에서 직선까지 수직 거리
  var_th_ += kQratio * kRth;
  var_d_ += kQratio * kRd;
  const double nu_th = th_m - th_p, nu_d = d_m - d_p;
  // 방향: 3σ 넘으면 버리고, 연속 kReinitAfter 장이면 방향만 다시 잡는다 (첫 장이 25° 틀린 경우 등)
  const bool out_th = std::abs(nu_th) > kGate * std::sqrt(var_th_ + kRth);
  outliers_ = out_th ? outliers_ + 1 : 0;
  double th_n = th_p;
  bool used = false;
  if (outliers_ >= kReinitAfter) {
    th_n = th_m;
    var_th_ = kP0th;
    outliers_ = 0;
    used = true;
  } else if (!out_th) {
    const double k_th = var_th_ / (var_th_ + kRth);
    th_n = th_p + k_th * nu_th;
    var_th_ *= 1.0 - k_th;
    used = true;
  }
  // 옆 거리: 반 차선 가까이(kLaneAmbig 넘게) 다르면 어느 차선인지 애매한 값이라 쓰지 않고, 다시 잡지도 않는다.
  // 차가 비스듬히 돌아 DA 점이 거의 없고 LL 선만 보이면 '선' 과 '차선 중심' 이 반 칸 차이로 헷갈려,
  // 그 값으로 다시 잡자 차선 번호가 C → L → R → C 로 뒤집혀 왼쪽 LIMO 쪽 차선으로 갔다 (실차 so_1114_160937)
  double d_n = d_p;
  if (std::abs(nu_d) <= kLaneAmbig && std::abs(nu_d) <= kGate * std::sqrt(var_d_ + kRd)) {
    const double k_d = var_d_ / (var_d_ + kRd);
    d_n = d_p + k_d * nu_d;
    var_d_ *= 1.0 - k_d;
    used = true;
  }
  const double slope = std::tan(th_n);
  set_center_from_base({slope, d_n / std::cos(th_n)}, pose);
  update_lane(pose);
  return used;
}

void LaneTracker::update_lane(const Pose2 & pose)
{
  if (lane_lock_) {return;}   // 차로 번호 고정 중
  // 차(x = 0)에서 각 차선 중심까지 횡거리
  int nearest = lane_;
  double d_near = std::abs(lane_line(lane_, pose).offset);
  const double d_cur = d_near;
  for (int k = 0; k < cfg_.lane_count; ++k) {
    const double dk = std::abs(lane_line(k, pose).offset);
    if (dk < d_near) {
      d_near = dk;
      nearest = k;
    }
  }
  if (nearest != lane_ && d_near < d_cur - kLaneHyst) {
    lane_ = nearest;
  }
}

}  // namespace ar_static_obstacle
