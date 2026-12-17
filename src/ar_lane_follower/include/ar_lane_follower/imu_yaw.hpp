// 자이로 z 적분 요. ROS 를 모른다.
// 출발 전 정지 중 bias_sec 동안 자이로 평균을 바이어스로 잡고, 그 뒤로는 (gz − 바이어스) 를 적분한다.
// 처음 fuse() 를 부를 때 odom 요에 맞추고, 그 뒤로는 odom 요 대신 적분 요를 돌려준다.
#pragma once

#include <optional>
#include <vector>

namespace ar_lane_follower
{

class ImuYaw
{
public:
  explicit ImuYaw(double bias_sec) : bias_sec_(bias_sec) {}

  // stopped: 주행 정지 상태이고 속도도 거의 0 (바이어스 표본으로 쓸 수 있음)
  void on_imu(double t, double gz, bool stopped);
  // 바이어스가 잡혔으면 적분 요(odom 요 기준으로 맞춤), 아니면 nullopt
  std::optional<double> fuse(double odom_yaw);

  bool ready() const {return bias_.has_value();}
  double bias() const {return bias_.value_or(0.0);}
  bool active() const {return offset_.has_value();}

private:
  double bias_sec_;
  std::optional<double> bias_, offset_, last_t_;
  double yaw_ = 0.0;
  std::vector<double> samples_t_, samples_g_;
};

}  // namespace ar_lane_follower
