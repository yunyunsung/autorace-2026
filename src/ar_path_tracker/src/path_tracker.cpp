#include "ar_path_tracker/path_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ar_path_tracker
{

namespace
{
constexpr double kCreepSpeed = 0.06;     // 끝 정지 직전 최저 속도 [m/s] (√ 감속이 0 에 붙어 못 닿는 것 방지)
constexpr double kSearchAhead = 0.5;     // 투영점 찾기: 지난 선분부터 (lookahead + 이 거리) 안에서만 [m]

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double norm(const Point2 & p) {return std::hypot(p.x, p.y);}
}  // namespace

Point2 Pose2D::to_world(const Point2 & p) const
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};
}

Point2 Pose2D::to_base(const Point2 & p) const
{
  const double dx = p.x - x, dy = p.y - y;
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * dx + s * dy, -s * dx + c * dy};
}

double curvature_to_point(const Point2 & p)
{
  return 2.0 * p.y / std::max(p.x * p.x + p.y * p.y, 1e-4);
}

double steering_from_curvature(double curvature, const TrackerConfig & cfg)
{
  const double d = std::atan(cfg.wheelbase * curvature) * cfg.steer_scale;
  return std::clamp(d, -cfg.steer_max, cfg.steer_max);
}

double steer_to_point(const Point2 & p, const TrackerConfig & cfg)
{
  return steering_from_curvature(cfg.k_gain * curvature_to_point(p), cfg);
}

void PathTracker::set_path(
  const std::vector<Point2> & path_base, const std::optional<Pose2D> & pose_at_path, double t,
  const PathOptions & opt)
{
  path_.clear();
  for (const auto & p : path_base) {
    path_.push_back(pose_at_path ? pose_at_path->to_world(p) : p);
  }
  if (path_.size() < 2) {path_.clear();}
  path_world_ = pose_at_path.has_value();
  opt_ = opt;
  path_t_ = t;
  seg_ = 0;
  reached_ = false;
}

void PathTracker::set_world_path(const std::vector<Point2> & path_world, double t, const PathOptions & opt)
{
  set_path(path_world, Pose2D{}, t, opt);    // 항등 포즈 = 이미 world 좌표
}

void PathTracker::clear()
{
  path_.clear();
  reached_ = false;
  seg_ = 0;
}

void PathTracker::reset_motion()
{
  v_prev_ = 0.0;
  steer_prev_ = 0.0;
}

void PathTracker::seed_motion(double speed, double steering_angle)
{
  v_prev_ = speed;
  steer_prev_ = steering_angle;
}

TrackerOutput PathTracker::step(double t, const std::optional<Pose2D> & pose_now, double dt)
{
  TrackerOutput o;
  if (!has_path()) {
    o.state = TrackerState::kIdle;
    return finish(o, 0.0, steer_prev_, dt);
  }
  const bool stale = (!opt_.stop_at_end && t - path_t_ > cfg_.path_timeout) || (path_world_ && !pose_now);
  if (stale) {
    o.state = TrackerState::kStale;
    return finish(o, 0.0, steer_prev_, dt);
  }

  // 지금 차 기준 경로. 차(뒷바퀴 축)는 원점
  std::vector<Point2> pb;
  pb.reserve(path_.size());
  for (const auto & q : path_) {pb.push_back(path_world_ ? pose_now->to_base(q) : q);}
  const size_t n = pb.size();

  // 누적 경로 길이
  std::vector<double> s(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    s[i] = s[i - 1] + norm({pb[i].x - pb[i - 1].x, pb[i].y - pb[i - 1].y});
  }

  // 투영점: 지난 선분부터 앞으로 일정 거리 안에서 원점에 가장 가까운 점
  double best = std::numeric_limits<double>::max(), best_u = 0.0;
  size_t best_i = seg_;
  for (size_t i = seg_; i + 1 < n; ++i) {
    if (s[i] - s[seg_] > cfg_.lookahead + kSearchAhead) {break;}
    const Point2 a = pb[i], b = pb[i + 1];
    const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
    double u = l2 > 1e-12 ? -(a.x * dx + a.y * dy) / l2 : 0.0;
    const bool last = i + 2 == n;
    u = std::clamp(u, 0.0, last ? std::numeric_limits<double>::max() : 1.0);   // 끝 선분은 연장해서 투영
    const double px = a.x + u * dx, py = a.y + u * dy;
    const double d2 = px * px + py * py;
    if (d2 < best) {
      best = d2;
      best_i = i;
      best_u = u;
    }
  }
  seg_ = best_i;
  const Point2 a = pb[seg_], b = pb[seg_ + 1];
  const double seg_len = std::max(s[seg_ + 1] - s[seg_], 1e-9);
  const Point2 dir{(b.x - a.x) / seg_len, (b.y - a.y) / seg_len};
  const Point2 proj{a.x + best_u * (b.x - a.x), a.y + best_u * (b.y - a.y)};
  o.remaining = std::max(s[n - 1] - (s[seg_] + best_u * seg_len), 0.0);   // 끝을 지나면 0
  o.cross_track = dir.y * proj.x - dir.x * proj.y;                         // cross(dir, 차 − 투영점)
  const double travel = opt_.reverse ? M_PI : 0.0;
  o.heading_error = wrap(travel - std::atan2(dir.y, dir.x));

  if (opt_.stop_at_end && (reached_ || o.remaining <= cfg_.goal_tol)) {
    reached_ = true;
    o.state = TrackerState::kReached;
    return finish(o, 0.0, steer_prev_, dt);
  }

  // 목표점: 투영점부터 경로를 따라가며 원점에서 lookahead 만큼 떨어진 첫 점. 끝까지 없으면 끝 선분 연장선 위
  const double ld = cfg_.lookahead;
  bool found = false;
  Point2 target = proj;
  if (norm(proj) >= ld) {
    found = true;                            // 경로에서 lookahead 보다 멀리 벗어남 → 경로 쪽으로
  }
  // 끝 선분 너머로 투영되면 경로 점은 모두 차 뒤에 있다 → 아래 연장선에서 찾는다 (뒤쪽 목표점 방지)
  const bool past_end = seg_ + 2 == n && best_u > 1.0;
  for (size_t i = seg_; !found && !past_end && i + 1 < n; ++i) {
    const Point2 p0 = i == seg_ ? proj : pb[i];
    const Point2 p1 = pb[i + 1];
    if (norm(p1) < ld) {continue;}
    // |p0 + u(p1 − p0)| = ld 의 큰 근 (p0 는 원 안, p1 은 원 밖)
    const double dx = p1.x - p0.x, dy = p1.y - p0.y;
    const double qa = dx * dx + dy * dy, qb = 2.0 * (p0.x * dx + p0.y * dy), qc = p0.x * p0.x + p0.y * p0.y - ld * ld;
    const double disc = std::max(qb * qb - 4.0 * qa * qc, 0.0);
    const double u = std::clamp((-qb + std::sqrt(disc)) / (2.0 * std::max(qa, 1e-12)), 0.0, 1.0);
    target = {p0.x + u * dx, p0.y + u * dy};
    found = true;
  }
  if (!found) {
    const Point2 last = pb[n - 1];
    const Point2 prev = pb[n - 2];
    const double l = std::max(norm({last.x - prev.x, last.y - prev.y}), 1e-9);
    const Point2 u{(last.x - prev.x) / l, (last.y - prev.y) / l};
    const double lu = last.x * u.x + last.y * u.y;
    const double disc = std::max(lu * lu - (last.x * last.x + last.y * last.y) + ld * ld, 0.0);
    const double k = std::max(-lu + std::sqrt(disc), 0.0);
    target = {last.x + k * u.x, last.y + k * u.y};
  }
  o.target = target;
  o.curvature = cfg_.k_gain * curvature_to_point(target);

  double v = opt_.speed > 0.0 ? opt_.speed : cfg_.speed;
  o.state = TrackerState::kTracking;
  if (opt_.stop_at_end) {
    const double v_stop = std::max(std::sqrt(2.0 * cfg_.goal_decel * o.remaining), kCreepSpeed);
    if (v_stop < v) {
      v = v_stop;
      o.state = TrackerState::kArriving;
    }
  }
  return finish(o, opt_.reverse ? -v : v, steering_from_curvature(o.curvature, cfg_), dt);
}

TrackerOutput PathTracker::finish(TrackerOutput o, double v_target, double steer_target, double dt)
{
  // 속도: 같은 방향으로 빨라질 때만 a_max, 나머지(감속·방향 전환)는 d_max. 방향이 바뀌면 한 번 0 에서 멈춘다
  const bool speed_up = v_target * v_prev_ >= 0.0 && std::abs(v_target) > std::abs(v_prev_);
  const double dv = (speed_up ? cfg_.a_max : cfg_.d_max) * dt;
  double v = std::clamp(v_target, v_prev_ - dv, v_prev_ + dv);
  if (v * v_prev_ < 0.0) {v = 0.0;}
  const double ds = cfg_.steer_rate * dt;
  double steer = std::clamp(steer_target, steer_prev_ - ds, steer_prev_ + ds);
  steer = std::clamp(steer, -cfg_.steer_max, cfg_.steer_max);
  v_prev_ = v;
  steer_prev_ = steer;
  o.speed = v;
  o.steering_angle = steer;
  return o;
}

}  // namespace ar_path_tracker
