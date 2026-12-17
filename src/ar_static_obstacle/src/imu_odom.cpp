#include "ar_static_obstacle/imu_odom.hpp"

#include <cmath>
#include <numeric>

namespace ar_static_obstacle
{

namespace
{
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
}  // namespace

void ImuOdom::on_imu(double t, double gz, bool stopped)
{
  if (!bias_) {
    if (stopped) {
      samples_t_.push_back(t);
      samples_g_.push_back(gz);
      if (samples_t_.back() - samples_t_.front() >= bias_sec_) {
        bias_ = std::accumulate(samples_g_.begin(), samples_g_.end(), 0.0) / samples_g_.size();
        samples_t_.clear();
        samples_g_.clear();
      }
    } else {
      samples_t_.clear();
      samples_g_.clear();
    }
  }
  if (last_imu_t_ && bias_) {
    const double dt = t - *last_imu_t_;
    if (dt > 0.0 && dt < 0.2) {yaw_ += (gz - *bias_) * dt;}
  }
  last_imu_t_ = t;
}

Pose2 ImuOdom::on_odom(double t, const Pose2 & odom, double v)
{
  const bool imu_ok = bias_ && last_imu_t_ && std::abs(t - *last_imu_t_) < 0.2;
  if (!fused_) {
    // 바이어스가 잡히기 전에는 odom 그대로. 잡히면 그 순간 odom 포즈에서 시작
    last_odom_ = odom;
    last_yaw_ = yaw_;
    if (!imu_ok) {return odom;}
    fused_ = odom;
    return *fused_;
  }
  // 요 변화: 자이로 (IMU 가 끊기면 그동안은 odom 요 변화로 이어 간다, 포즈가 튀지 않게)
  const double dyaw = imu_ok ? yaw_ - last_yaw_ : wrap(odom.yaw - last_odom_->yaw);
  imu_used_ = imu_ok;
  const double ds = std::hypot(odom.x - last_odom_->x, odom.y - last_odom_->y) * (v < 0.0 ? -1.0 : 1.0);
  const double mid = fused_->yaw + 0.5 * dyaw;
  fused_->x += ds * std::cos(mid);
  fused_->y += ds * std::sin(mid);
  fused_->yaw = wrap(fused_->yaw + dyaw);
  last_yaw_ = yaw_;
  last_odom_ = odom;
  return *fused_;
}

}  // namespace ar_static_obstacle
