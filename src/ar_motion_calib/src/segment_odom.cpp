#include "ar_motion_calib/segment_odom.hpp"

#include <cmath>

namespace ar_motion_calib
{

SegmentOdom::SegmentOdom(SlipModel slip)
: slip_(slip) {}

void SegmentOdom::reset(const Pose2D & start)
{
  pose_ = start;
  path_ = 0.0;
  dyaw_ = 0.0;
}

void SegmentOdom::update(double vx, double gz, double dt)
{
  if (!(dt > 0.0) || dt > 0.2 || !std::isfinite(vx) || !std::isfinite(gz)) {
    return;  // 끊김·잘못된 값: 적분하지 않음
  }
  // 멈춰 있으면 미끄러짐 보정도 0 (정지 중 자이로 잡음으로 움직이지 않게)
  double v = 0.0;
  if (std::abs(vx) > 1e-6) {
    const double mag = std::sqrt(vx * vx + (slip_.c * gz) * (slip_.c * gz));
    v = vx < 0.0 ? -mag : mag;
  }
  const double yaw_mid = pose_.yaw + 0.5 * gz * dt;
  const double dir = yaw_mid - slip_.k * gz;  // 코너 바깥쪽으로
  pose_.x += v * std::cos(dir) * dt;
  pose_.y += v * std::sin(dir) * dt;
  pose_.yaw += gz * dt;
  dyaw_ += gz * dt;
  path_ += std::abs(v) * dt;
}

}  // namespace ar_motion_calib
