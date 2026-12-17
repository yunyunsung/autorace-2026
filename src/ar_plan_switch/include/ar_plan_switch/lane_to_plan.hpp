// 차선 경로(LanePath) → PlanPath(PROFILE_LANE). 시각·프레임·점·신뢰도·출처·폭을 그대로 옮긴다 (헤더만)
#pragma once

#include "ar_msgs/msg/lane_path.hpp"
#include "ar_msgs/msg/plan_path.hpp"

namespace ar_plan_switch
{

inline ar_msgs::msg::PlanPath lane_to_plan(const ar_msgs::msg::LanePath & l)
{
  ar_msgs::msg::PlanPath p;
  p.header = l.header;
  p.mission_id = 0;
  p.profile = ar_msgs::msg::PlanPath::PROFILE_LANE;
  p.x = l.x;
  p.y = l.y;
  p.speed = 0.0f;
  p.stop_at_end = false;
  p.conf = l.conf;
  p.source = l.source;
  p.width = l.width;
  return p;
}

}  // namespace ar_plan_switch
