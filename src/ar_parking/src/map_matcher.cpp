#include "ar_parking/map_matcher.hpp"

#include <cmath>
#include <limits>
#include <utility>

namespace ar_parking
{
namespace
{
// 3x3 대칭 선형식 H δ = b (가우스 소거)
bool solve3(double H[3][3], double b[3], double out[3])
{
  double a[3][4];
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {a[i][j] = H[i][j];}
    a[i][3] = b[i];
  }
  for (int c = 0; c < 3; ++c) {
    int piv = c;
    for (int r = c + 1; r < 3; ++r) {
      if (std::abs(a[r][c]) > std::abs(a[piv][c])) {piv = r;}
    }
    if (std::abs(a[piv][c]) < 1e-12) {return false;}
    for (int j = 0; j < 4; ++j) {std::swap(a[c][j], a[piv][j]);}
    for (int r = 0; r < 3; ++r) {
      if (r == c) {continue;}
      const double f = a[r][c] / a[c][c];
      for (int j = c; j < 4; ++j) {a[r][j] -= f * a[c][j];}
    }
  }
  for (int i = 0; i < 3; ++i) {out[i] = a[i][3] / a[i][i];}
  return true;
}
}  // namespace

MapMatcher::MapMatcher(std::vector<Segment> lines, MatchParams p)
: lines_(std::move(lines)), p_(p) {}

bool MapMatcher::nearest(const Point2 & p, double & nx, double & ny, double & r) const
{
  const double margin = 0.03;   // 선 끝을 이만큼 넘은 점까지 그 선으로 봄
  double best = std::numeric_limits<double>::infinity();
  for (const auto & s : lines_) {
    const double dx = s.b.x - s.a.x, dy = s.b.y - s.a.y;
    const double len = std::hypot(dx, dy);
    if (len < 1e-9) {continue;}
    const double ux = dx / len, uy = dy / len;
    const double t = (p.x - s.a.x) * ux + (p.y - s.a.y) * uy;   // 선 방향 위치 [m]
    if (t < -margin || t > len + margin) {continue;}
    const double rr = -(p.x - s.a.x) * uy + (p.y - s.a.y) * ux;  // 법선 (−uy, ux) 방향 거리
    if (std::abs(rr) < best) {
      best = std::abs(rr);
      nx = -uy;
      ny = ux;
      r = rr;
    }
  }
  return best < p_.gate;
}

int MapMatcher::count_inliers(const Pose2D & pose, const std::vector<Point2> & pts) const
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  int n = 0;
  for (const auto & q : pts) {
    const Point2 p{pose.x + c * q.x - s * q.y, pose.y + s * q.x + c * q.y};
    double nx, ny, r;
    if (nearest(p, nx, ny, r) && std::abs(r) < 0.5 * p_.gate) {++n;}
  }
  return n;
}

MatchResult MapMatcher::match(const Pose2D & pose, const std::vector<Point2> & pts) const
{
  MatchResult res;
  Pose2D cur = pose;
  double H[3][3], g[3];
  for (int it = 0; it < p_.iters; ++it) {
    for (int i = 0; i < 3; ++i) {
      g[i] = 0.0;
      for (int j = 0; j < 3; ++j) {H[i][j] = 0.0;}
    }
    const double c = std::cos(cur.yaw), s = std::sin(cur.yaw);
    int n = 0;
    double sse = 0.0;
    for (const auto & q : pts) {
      const Point2 p{cur.x + c * q.x - s * q.y, cur.y + s * q.x + c * q.y};
      double nx, ny, r;
      if (!nearest(p, nx, ny, r)) {continue;}
      // 잔차 r(δ) = r + nx·dx + ny·dy + dθ·n·J(p − t),  J(v) = (−v.y, v.x)
      const double J[3] = {nx, ny, -nx * (p.y - cur.y) + ny * (p.x - cur.x)};
      for (int i = 0; i < 3; ++i) {
        g[i] += J[i] * r;
        for (int j = 0; j < 3; ++j) {H[i][j] += J[i] * J[j];}
      }
      sse += r * r;
      ++n;
    }
    res.inliers = n;
    if (n < p_.min_inliers) {
      res.ok = false;
      return res;
    }
    for (int i = 0; i < 3; ++i) {res.info[i] = H[i][i];}
    // 정규화: 안 보이는 방향(예: 시작선만 보이면 y)은 고치지 않음. 방향은 반경 0.5 m 기준으로 맞춤
    H[0][0] += p_.reg;
    H[1][1] += p_.reg;
    H[2][2] += p_.reg * 0.25;
    double rhs[3] = {-g[0], -g[1], -g[2]}, d[3];
    if (!solve3(H, rhs, d)) {
      res.ok = false;
      return res;
    }
    cur.x += d[0];
    cur.y += d[1];
    cur.yaw += d[2];
    res.rms = std::sqrt(sse / n);
  }
  res.ok = true;
  res.delta = Pose2D{cur.x - pose.x, cur.y - pose.y, cur.yaw - pose.yaw};
  return res;
}

MatchResult MapMatcher::search_x(const Pose2D & pose, const std::vector<Point2> & pts) const
{
  double best_dx = 0.0;
  int best_n = -1;
  for (double dx = -p_.search_range; dx <= p_.search_range + 1e-9; dx += p_.search_step) {
    const int n = count_inliers(Pose2D{pose.x + dx, pose.y, pose.yaw}, pts);
    if (n > best_n || (n == best_n && std::abs(dx) < std::abs(best_dx))) {
      best_n = n;
      best_dx = dx;
    }
  }
  const Pose2D start{pose.x + best_dx, pose.y, pose.yaw};
  MatchResult r = match(start, pts);
  if (r.ok) {r.delta.x += best_dx;}
  return r;
}

}  // namespace ar_parking
