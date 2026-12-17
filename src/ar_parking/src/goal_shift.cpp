#include "ar_parking/goal_shift.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ar_parking
{
namespace
{
// 점 → 축 정렬 상자 거리 (안이면 0)
double dist_point_box(double x, double y, const Box & b)
{
  const double dx = std::max({b.x_min - x, 0.0, x - b.x_max});
  const double dy = std::max({b.y_min - y, 0.0, y - b.y_max});
  return std::hypot(dx, dy);
}

// 점 → 차체 사각형 거리 (차 좌표: x ∈ [−rear, front], y ∈ ±half. 안이면 0)
double dist_point_car(double x, double y, const PathPoint & q, double front, double rear, double half)
{
  const double c = std::cos(q.th), s = std::sin(q.th);
  const double lx = c * (x - q.x) + s * (y - q.y), ly = -s * (x - q.x) + c * (y - q.y);
  return dist_point_box(lx, ly, Box{-rear, front, -half, half});
}
}  // namespace

double path_clearance(
  const ReferencePath & path, const std::vector<Box> & boxes, double front, double rear, double half)
{
  double best = std::numeric_limits<double>::infinity();
  if (boxes.empty()) {return best;}
  const double kStep = 0.02;   // 둘레 표본 간격 [m]
  const auto & pts = path.points();
  for (size_t i = 0; i < pts.size(); i += 2) {
    const PathPoint & q = pts[i];
    const double c = std::cos(q.th), s = std::sin(q.th);
    for (const Box & b : boxes) {
      // 차체 둘레 점 → 상자
      auto car_pt = [&](double lx, double ly) {
          best = std::min(best, dist_point_box(q.x + c * lx - s * ly, q.y + s * lx + c * ly, b));
        };
      for (double lx = -rear; lx <= front + 1e-9; lx += kStep) {
        car_pt(lx, half);
        car_pt(lx, -half);
      }
      for (double ly = -half; ly <= half + 1e-9; ly += kStep) {
        car_pt(front, ly);
        car_pt(-rear, ly);
      }
      // 상자 모서리 → 차체 (상자 모서리가 차 옆면에 닿는 경우)
      for (double bx : {b.x_min, b.x_max}) {
        for (double by : {b.y_min, b.y_max}) {
          best = std::min(best, dist_point_car(bx, by, q, front, rear, half));
        }
      }
    }
  }
  return best;
}

Box grow_to_limo(const Box & seen, const GoalShiftParams & p)
{
  Box g = seen;
  if (g.x_max - g.x_min < p.limo_x) {
    const double cx = 0.5 * (g.x_min + g.x_max);
    g.x_min = cx - 0.5 * p.limo_x;
    g.x_max = cx + 0.5 * p.limo_x;
  }
  g.y_min = std::min(g.y_min, g.y_max - p.limo_y);
  return g;
}

double pick_goal_shift(
  const ParkingMapConfig & map_cfg, const std::vector<Box> & neighbours, double radius, double front,
  double rear, double half_width, double lane_offset, double shift_len, double shift_x0,
  const GoalShiftParams & p)
{
  if (neighbours.empty()) {return 0.0;}
  const ParkingMap map(map_cfg);
  auto clearance = [&](double shift, double & out) {
      try {
        const ReferencePath rp = ReferencePath::parking(map, radius, front, rear, lane_offset, shift_len,
            -1.5, 0.01, shift, shift_x0);
        out = path_clearance(rp, neighbours, front, rear, half_width);
        return true;
      } catch (const std::invalid_argument &) {
        return false;   // 이 후보로는 경로가 안 만들어짐
      }
    };
  double c0 = 0.0;
  if (clearance(0.0, c0) && c0 >= p.clear_ok) {return 0.0;}
  double best_shift = 0.0, best_c = c0;
  const int n = static_cast<int>(std::floor(p.range / p.step + 1e-9));
  for (int i = -n; i <= n; ++i) {
    if (i == 0) {continue;}
    double c = 0.0;
    if (!clearance(i * p.step, c)) {continue;}
    // 여유가 같으면 덜 옮기는 쪽
    if (c > best_c + 1e-9 || (std::abs(c - best_c) <= 1e-9 && std::abs(i * p.step) < std::abs(best_shift))) {
      best_c = c;
      best_shift = i * p.step;
    }
  }
  return best_shift;
}

}  // namespace ar_parking
