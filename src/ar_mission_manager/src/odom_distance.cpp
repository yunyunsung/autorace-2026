#include "ar_mission_manager/odom_distance.hpp"

#include <cmath>

namespace ar_mission_manager
{

OdomDistance::OdomDistance(double max_jump)
: max_jump_(max_jump) {}

double OdomDistance::update(double x, double y)
{
  if (!std::isfinite(x) || !std::isfinite(y)) {
    return 0.0;  // 잘못된 샘플: 무시하고 기준점 유지
  }
  if (!has_prev_) {
    has_prev_ = true;
    px_ = x;
    py_ = y;
    return 0.0;
  }
  const double d = std::hypot(x - px_, y - py_);
  px_ = x;
  py_ = y;
  return d > max_jump_ ? 0.0 : d;
}

void OdomDistance::reset()
{
  has_prev_ = false;
}

}  // namespace ar_mission_manager
