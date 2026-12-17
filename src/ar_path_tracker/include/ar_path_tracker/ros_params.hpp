// 미션 노드에서 TrackerConfig 를 ROS 파라미터로 읽는 도우미 (헤더만, 노드에서만 include).
//   auto cfg = ar_path_tracker::declare_tracker_config(*this);        // path_tracker.speed, path_tracker.lookahead ...
//   tracker_.set_config(cfg);
// 기본값은 TrackerConfig 의 값 (= config/path_tracker.yaml). 미션 YAML 에 적은 것만 덮어쓴다.
#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

#include "ar_path_tracker/path_tracker.hpp"

namespace ar_path_tracker
{

inline TrackerConfig declare_tracker_config(rclcpp::Node & node, const std::string & prefix = "path_tracker.")
{
  TrackerConfig c;
  auto d = [&](const char * name, double & field) {field = node.declare_parameter<double>(prefix + name, field);};
  d("speed", c.speed);
  d("lookahead", c.lookahead);
  d("k_gain", c.k_gain);
  d("wheelbase", c.wheelbase);
  d("steer_scale", c.steer_scale);
  d("steer_max", c.steer_max);
  d("steer_rate", c.steer_rate);
  d("a_max", c.a_max);
  d("d_max", c.d_max);
  d("goal_decel", c.goal_decel);
  d("goal_tol", c.goal_tol);
  d("path_timeout", c.path_timeout);
  return c;
}

// ros2 param set 으로 바뀐 값을 cfg 에 반영. 이름이 prefix 로 시작하는 double 만 본다. 바뀐 게 있으면 true
inline bool update_tracker_config(
  TrackerConfig & c, const rclcpp::Parameter & p, const std::string & prefix = "path_tracker.")
{
  const std::string & n = p.get_name();
  if (n.rfind(prefix, 0) != 0 || p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {return false;}
  const std::string k = n.substr(prefix.size());
  const double v = p.as_double();
  if (k == "speed") {c.speed = v;} else if (k == "lookahead") {c.lookahead = v;} else if (k == "k_gain") {c.k_gain = v;} else if (k == "wheelbase") {
    c.wheelbase = v;
  } else if (k == "steer_scale") {c.steer_scale = v;} else if (k == "steer_max") {c.steer_max = v;} else if (
    k == "steer_rate") {c.steer_rate = v;} else if (k == "a_max") {c.a_max = v;} else if (k == "d_max") {
    c.d_max = v;
  } else if (k == "goal_decel") {c.goal_decel = v;} else if (k == "goal_tol") {c.goal_tol = v;} else if (
    k == "path_timeout") {c.path_timeout = v;} else {
    return false;
  }
  return true;
}

}  // namespace ar_path_tracker
