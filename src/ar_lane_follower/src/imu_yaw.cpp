#include "ar_lane_follower/imu_yaw.hpp"

#include <numeric>

#include "ar_lane_follower/pose.hpp"

namespace ar_lane_follower
{

void ImuYaw::on_imu(double t, double gz, bool stopped)
{
  if (!bias_) {
    // 바이어스: 정지 중 bias_sec 동안의 평균. 움직이면 표본을 버리고 다시 모은다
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
  if (last_t_ && bias_) {
    const double dt = t - *last_t_;
    if (dt > 0.0 && dt < 0.2) {
      yaw_ = wrap(yaw_ + (gz - *bias_) * dt);
    }
  }
  last_t_ = t;
}

std::optional<double> ImuYaw::fuse(double odom_yaw)
{
  if (!bias_) {return std::nullopt;}
  if (!offset_) {
    offset_ = wrap(odom_yaw - yaw_);      // 준비된 순간 odom 요에 맞춘다
  }
  return wrap(yaw_ + *offset_);
}

}  // namespace ar_lane_follower
