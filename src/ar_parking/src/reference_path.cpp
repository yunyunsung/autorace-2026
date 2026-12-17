#include "ar_parking/reference_path.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace ar_parking
{
namespace
{
const double kPi = std::acos(-1.0);
}  // namespace

ReferencePath ReferencePath::parking(
  const ParkingMap & map, double radius, double front, double rear, double lane_offset,
  double shift_len, double x_start, double step, double goal_dx, double shift_x0)
{
  // 11-17: 실차 주차에서 차가 칸 중심보다 진행 방향으로 약 9 cm 지나 섰다 → goal_dx 로 목표를 당긴다.
  //   칸 선 정합 지도(map)는 그대로 두고 경로 목표만 옮긴다
  Point2 c = map.cell_center();
  c.x += goal_dx;
  const double d = lane_offset;
  const double y_goal = c.y + 0.5 * (front - rear);   // 남쪽을 보고 차체 중심이 칸 중심일 때 뒷축 y
  const double x_turn = c.x - radius;
  if (d - radius < y_goal) {
    throw std::invalid_argument("radius_plan too large: turn ends past the parking goal (radius " +
            std::to_string(radius) + ", lane_offset " + std::to_string(d) + ")");
  }
  // 붙는 구간 [x0, x1]: 기본은 시작선(0)부터. 1열처럼 회전이 일찍 시작하면 shift_x0 < 0 으로 시작선 앞에서 붙는다
  const double x0 = d != 0.0 ? shift_x0 : 0.0;
  const double x1 = d != 0.0 ? shift_x0 + shift_len : 0.0;
  if (x_turn < x1) {
    throw std::invalid_argument("turn starts before the lane shift ends (shift_len too long)");
  }
  ReferencePath rp;
  rp.step_ = step;
  rp.x_turn_ = x_turn;
  auto push = [&rp](double x, double y, double th, double k) {
      double s = 0.0;
      if (!rp.pts_.empty()) {
        const auto & b = rp.pts_.back();
        s = b.s + std::hypot(x - b.x, y - b.y);
      }
      rp.pts_.push_back({s, x, y, th, k});
    };
  // 1) 회랑 중앙 직진 (붙기 시작까지)
  for (double x = x_start; x < x0; x += step) {push(x, 0.0, 0.0, 0.0);}
  // 2) 왼쪽으로 붙기: y = d/2 (1 − cos(π (x − x0) / L))
  if (x1 > x0) {
    const double w = kPi / (x1 - x0);
    for (double x = x0; x < x1; x += step) {
      const double y = 0.5 * d * (1.0 - std::cos(w * (x - x0)));
      const double y1 = 0.5 * d * w * std::sin(w * (x - x0));
      const double y2 = 0.5 * d * w * w * std::cos(w * (x - x0));
      push(x, y, std::atan(y1), y2 / std::pow(1.0 + y1 * y1, 1.5));
    }
  }
  // 3) 붙은 채로 직진
  for (double x = x1; x < x_turn; x += step) {push(x, d, 0.0, 0.0);}
  // 4) 반경 R 우회전 90° (중심 (x_turn, d − R))
  rp.s_turn_ = rp.pts_.empty() ? 0.0 : rp.pts_.back().s;   // 회전 시작점 경로 거리
  const double dphi = step / radius;
  for (double phi = 0.0; phi < 0.5 * kPi; phi += dphi) {
    push(x_turn + radius * std::sin(phi), d - radius + radius * std::cos(phi), -phi, -1.0 / radius);
  }
  // 5) 칸 안 직진 (남쪽)
  for (double y = d - radius; y > y_goal; y -= step) {push(c.x, y, -0.5 * kPi, 0.0);}
  push(c.x, y_goal, -0.5 * kPi, 0.0);
  return rp;
}

PathProjection ReferencePath::project(const Pose2D & p, size_t & hint, double window) const
{
  PathProjection out;
  if (pts_.empty()) {return out;}
  const long w = static_cast<long>(window / step_) + 1;
  const long lo = std::max(0L, static_cast<long>(hint) - w);
  const long hi = std::min(static_cast<long>(pts_.size()) - 1, static_cast<long>(hint) + w);
  double best = std::numeric_limits<double>::infinity();
  long bi = lo;
  for (long i = lo; i <= hi; ++i) {
    const double d2 = (pts_[i].x - p.x) * (pts_[i].x - p.x) + (pts_[i].y - p.y) * (pts_[i].y - p.y);
    if (d2 < best) {
      best = d2;
      bi = i;
    }
  }
  hint = static_cast<size_t>(bi);
  const PathPoint & q = pts_[bi];
  const double dx = p.x - q.x, dy = p.y - q.y;
  out.idx = hint;
  out.s = q.s + dx * std::cos(q.th) + dy * std::sin(q.th);
  out.lat = -std::sin(q.th) * dx + std::cos(q.th) * dy;
  out.dth = wrap(p.yaw - q.th);
  out.k = q.k;
  return out;
}

}  // namespace ar_parking
