#include "ar_motion_calib/parking_plan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ar_motion_calib
{
namespace
{
const double kPi = std::acos(-1.0);
}  // namespace

ParkingPlan plan_front_right(const ParkingGeometry & g, double radius, double lateral_offset)
{
  ParkingPlan p;
  p.radius = radius;
  const double cell_cx = 0.5 * (g.cell_left_x + g.cell_right_x);
  const double cell_cy = 0.5 * (g.cell_top_y + g.cell_bottom_y);
  const double y0 = g.lane_center_y + lateral_offset;     // 회랑 위 뒷축 Y
  const double xs = cell_cx - radius;                     // 회전이 끝나면 뒷축 X = 칸 중심 X
  const double ccx = xs, ccy = y0 + radius;               // 회전 중심
  const double y_end = cell_cy - 0.5 * (g.front - g.rear);  // 차체 중심 = 칸 중심이 되는 뒷축 Y
  p.turn_start_from_line = xs - g.start_line_x;
  p.post_straight = y_end - (y0 + radius);

  double north = std::numeric_limits<double>::infinity();
  double side = std::numeric_limits<double>::infinity();
  // 좌표: X 동쪽, Y 남쪽. h: 동쪽 0, 남쪽 +π/2. 오른쪽 = h + 90°
  auto check = [&](double x, double y, double h) {
      const double fx = std::cos(h), fy = std::sin(h);
      const double rx = -fy, ry = fx;
      const double lon[2] = {g.front, -g.rear};
      const double lat[2] = {-g.half_width, g.half_width};
      for (double a : lon) {
        for (double b : lat) {
          const double px = x + a * fx + b * rx;
          const double py = y + a * fy + b * ry;
          north = std::min(north, py - g.north_edge_y);
          if (py > g.cell_top_y) {
            side = std::min({side, px - g.cell_left_x, g.cell_right_x - px});
          }
        }
      }
    };
  const int n = 180;   // 0.5° 간격
  for (int i = 0; i <= n; ++i) {
    const double th = 0.5 * kPi * i / n;
    check(ccx + radius * std::sin(th), ccy - radius * std::cos(th), th);
  }
  if (p.post_straight > 0.0) {
    for (int i = 1; i <= 20; ++i) {
      check(ccx + radius, ccy + p.post_straight * i / 20.0, 0.5 * kPi);
    }
  }
  p.north_clearance = north;
  p.side_clearance = std::isfinite(side) ? side : 0.0;
  p.cell_margin_x = 0.5 * (g.cell_right_x - g.cell_left_x) - g.half_width;
  p.cell_margin_y = 0.5 * (g.cell_bottom_y - g.cell_top_y) - 0.5 * (g.front + g.rear);
  p.feasible = p.north_clearance >= 0.0 && p.side_clearance >= 0.0 &&
    p.cell_margin_x >= 0.0 && p.cell_margin_y >= 0.0;
  return p;
}

double max_radius_error(const ParkingPlan & plan)
{
  return std::min(plan.cell_margin_x, plan.cell_margin_y);
}

}  // namespace ar_motion_calib
