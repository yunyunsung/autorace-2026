#include "ar_lidar/lidar_points.hpp"

#include <algorithm>
#include <cmath>

namespace ar_lidar
{

std::vector<BasePoint> scan_to_base(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double sensor_min, double sensor_max, const LidarMount & mount, const RangeLimit & limit)
{
  const double lo = std::max(sensor_min, limit.min);
  const double hi = std::min(sensor_max, limit.max);
  const double yaw = mount.yaw_deg * M_PI / 180.0;
  const double c = std::cos(yaw), s = std::sin(yaw);

  std::vector<BasePoint> out;
  out.reserve(ranges.size());
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r <= lo || r >= hi) {
      continue;
    }
    const double a = angle_min + static_cast<double>(i) * angle_increment;
    const double lx = r * std::cos(a), ly = r * std::sin(a);
    out.push_back({static_cast<float>(mount.x + c * lx - s * ly),
      static_cast<float>(mount.y + s * lx + c * ly), static_cast<float>(r)});
  }
  return out;
}

}  // namespace ar_lidar
