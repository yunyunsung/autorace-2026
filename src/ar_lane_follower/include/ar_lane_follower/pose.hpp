// 2D 포즈·odom 링버퍼는 ar_pose 패키지에 있다 (ar_lane_planner 와 함께 쓴다). 여기서는 이름만 가져온다.
#pragma once

#include "ar_pose/pose.hpp"

namespace ar_lane_follower
{
using ar_pose::OdomBuffer;
using ar_pose::Point2;
using ar_pose::Pose2D;
using ar_pose::wrap;
}  // namespace ar_lane_follower
