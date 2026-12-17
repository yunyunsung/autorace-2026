#include "ar_parking/front_guard.hpp"

#include <cmath>

namespace ar_parking
{

GuardResult front_guard(
  const std::vector<float> & ranges, double angle_min, double angle_increment, const GuardParams & p)
{
  GuardResult g;
  const double yaw = p.lidar_yaw_deg * std::acos(-1.0) / 180.0;
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double half = p.half_width + p.side_margin;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r <= p.range_min || r >= p.range_max) {continue;}
    const double a = angle_min + static_cast<double>(i) * angle_increment;
    const double lx = r * std::cos(a), ly = r * std::sin(a);
    const double x = p.lidar_x + c * lx - s * ly;   // ar_lidar scan_to_base 와 같은 식
    const double y = p.lidar_y + s * lx + c * ly;
    if (std::abs(y) > half || x <= p.front) {continue;}
    const double gap = x - p.front;
    if (g.min_gap < 0.0 || gap < g.min_gap) {g.min_gap = gap;}
    if (gap <= p.stop_gap) {++g.points;}
  }
  g.blocked = g.points >= p.min_points;
  return g;
}

}  // namespace ar_parking
