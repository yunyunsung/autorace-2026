#pragma once

namespace ar_motion_calib
{

// 2D 자세. 기준점 = 뒷바퀴 축 중앙 (base_link). x 전방, y 왼쪽, yaw 반시계 + [rad]
struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// 빠른 코너 미끄러짐 보정 (11/9 bag, 1.1 m/s에서 맞춘 값: c 0.6, k 0.15). 저속 기본은 0 (끔)
//   속도 크기 = √(vx² + (c·ω)²),  속도 방향 = yaw − k·ω (코너 바깥쪽)
struct SlipModel
{
  double c = 0.0;
  double k = 0.0;
};

// 구간 odom (ROS 없음). 기준점(흰 선)에서 reset 하고, 바퀴 속도 + 자이로로 적분한다.
// /odom 의 pose·orientation·linear.y 는 쓰지 않는다 (방향 4.5% 과대, vy = 0.47·ω 문제. docs/parking 참고)
class SegmentOdom
{
public:
  explicit SegmentOdom(SlipModel slip = {});

  void reset(const Pose2D & start = {});
  // vx: /odom twist.linear.x [m/s] (음수 = 후진), gz: 바이어스를 뺀 자이로 z [rad/s], dt [s]
  // dt 가 0 이하이거나 0.2초보다 크면(끊김) 무시한다
  void update(double vx, double gz, double dt);

  const Pose2D & pose() const {return pose_;}
  double path_length() const {return path_;}   // ∫|v| dt [m]
  double yaw_change() const {return dyaw_;}    // reset 후 누적 회전 [rad], wrap 안 함

private:
  SlipModel slip_;
  Pose2D pose_;
  double path_ = 0.0;
  double dyaw_ = 0.0;
};

}  // namespace ar_motion_calib
