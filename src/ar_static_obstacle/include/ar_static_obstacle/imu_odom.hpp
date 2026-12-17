// odom 이동 거리 + 자이로 z 적분 요로 만든 포즈. ROS 를 모른다.
// ar_cones (mission8-cones 브랜치 cb422d4) 의 ImuOdom 을 이 패키지 Pose2 로 옮긴 것. 그 브랜치가 아직 합쳐지지 않아 복사했다.
// bag (2026-11-12, 0.8m/s 4개): odom 요는 회전량이 자이로 대비 −16~+16% 틀리고 0.125s 늦다.
// - 바이어스: 정지 중 bias_sec 동안 자이로 평균. 노드는 미션 전부터 떠 있으니 출발선·보행자 정지에서 잡힌다
// - 바이어스가 잡히기 전에는 odom 포즈를 그대로 돌려준다
// - 잡힌 뒤: 그 순간 odom 포즈에서 시작해, odom 위치 변화의 거리만큼 자이로 요 방향으로 적분한다
//   IMU 가 0.2초 넘게 끊기면 그동안은 odom 요 변화로 이어 간다 (포즈가 튀지 않게)
#pragma once

#include <optional>
#include <vector>

#include "ar_static_obstacle/lane_tracker.hpp"

namespace ar_static_obstacle
{

class ImuOdom
{
public:
  explicit ImuOdom(double bias_sec = 2.0) : bias_sec_(bias_sec) {}

  // stopped: 속도가 거의 0 (바이어스 표본으로 쓸 수 있음)
  void on_imu(double t, double gz, bool stopped);
  // odom 한 개 → 쓸 포즈. v: odom 속도 (후진 부호용)
  Pose2 on_odom(double t, const Pose2 & odom, double v);

  bool active() const {return fused_.has_value() && imu_used_;}
  double bias() const {return bias_.value_or(0.0);}

private:
  double bias_sec_;
  std::optional<double> bias_, last_imu_t_;
  double yaw_ = 0.0;
  std::vector<double> samples_t_, samples_g_;
  std::optional<Pose2> last_odom_, fused_;
  double last_yaw_ = 0.0;
  bool imu_used_ = true;
};

}  // namespace ar_static_obstacle
