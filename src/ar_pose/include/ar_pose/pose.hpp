// 2D 포즈와 odom 링버퍼. ROS 를 모른다. ar_lane_planner(직전 경로 예측 보정)·ar_lane_follower(지연 보상)가 함께 쓴다.
// base_link: x 전방, y 왼쪽, yaw CCW +. world: /odom 프레임.
#pragma once

#include <deque>
#include <optional>

namespace ar_pose
{

double wrap(double a);   // [-π, π)

struct Point2
{
  double x, y;
};

struct Pose2D
{
  double x = 0.0, y = 0.0, yaw = 0.0;

  Point2 to_world(const Point2 & p) const;   // base → world
  Point2 to_base(const Point2 & p) const;    // world → base
};

// 영상 시각의 포즈를 꺼내기 위한 링버퍼 (지연 보상)
class OdomBuffer
{
public:
  explicit OdomBuffer(double horizon) : horizon_(horizon) {}

  void push(double t, const Pose2D & pose);
  std::optional<Pose2D> latest() const;
  // t 시각 포즈 (선형 보간). 버퍼 밖이면 가장 가까운 값
  std::optional<Pose2D> at(double t) const;

private:
  struct Entry
  {
    double t;
    Pose2D pose;
  };
  std::deque<Entry> buf_;
  double horizon_;
};

}  // namespace ar_pose
