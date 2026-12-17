// 실행 중 ros2 param set 을 control 설정에 반영 (헤더만, 노드·테스트에서만 include. rclcpp 필요)
#pragma once

#include <map>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/parameter.hpp>

#include "ar_lane_follower/control_mux.hpp"
#include "ar_lane_follower/pure_pursuit.hpp"
#include "ar_path_tracker/ros_params.hpp"

namespace ar_lane_follower
{

inline double * lane_field(FollowerConfig & c, const std::string & n)
{
  if (n == "k_gain") {return &c.k_gain;}
  if (n == "steer_scale") {return &c.steer_scale;}
  if (n == "lookahead") {return &c.lookahead;}
  if (n == "Ld_min") {return &c.Ld_min;}
  if (n == "Ld_max") {return &c.Ld_max;}
  if (n == "conf_min") {return &c.conf_min;}
  if (n == "stale_time") {return &c.stale_time;}
  if (n == "hold_time") {return &c.hold_time;}
  if (n == "k_on") {return &c.k_on;}
  if (n == "latch_radius") {return &c.latch_radius;}
  if (n == "k_straight") {return &c.k_straight;}
  if (n == "lost_turn_max") {return &c.lost_turn_max;}
  if (n == "v_min_ratio") {return &c.v_min_ratio;}
  if (n == "a_max") {return &c.a_max;}
  if (n == "d_max") {return &c.d_max;}
  if (n == "k_max") {return &c.k_max;}
  if (n == "dk_max") {return &c.dk_max;}
  if (n == "wheelbase") {return &c.wheelbase;}
  if (n == "steer_max") {return &c.steer_max;}
  if (n == "yaw_damp") {return &c.yaw_damp;}
  if (n == "yaw_damp_v_min") {return &c.yaw_damp_v_min;}
  return nullptr;
}

// 바꿀 수 있는 값
//   차선 추종: k_gain, steer_scale ... (lane_field), on_ticks, off_ticks
//   출력단: flag_timeout (> 0), slow_speed (>= 0), state_timeout (> 0)
//   미션 프로파일: profiles.<이름>.<speed·lookahead·k_gain ...> (ar_path_tracker::update_tracker_config 의 이름)
// 그 밖의 값(토픽·rate·input_mode·profiles 목록, v_max·low_speed.* ...)은 시작할 때만 읽어 바꿔도 반영이 안 되므로 실패로 돌려준다
// (v_max·low_speed.* 는 시작할 때 조향 모델을 고르는 값이라, 주행 중에 바꾸면 모델과 속도가 어긋난다)
// (use_sim_time 은 rclcpp 몫이라 그냥 통과). 하나라도 실패하면 같이 온 값도 하나도 안 바꾼다.
inline rcl_interfaces::msg::SetParametersResult apply_runtime_params(
  ControlMux & mux, const std::vector<rclcpp::Parameter> & ps)
{
  static const std::string kProfiles = "profiles.";
  rcl_interfaces::msg::SetParametersResult r;
  r.successful = true;
  auto reject = [&r](const std::string & why) {
    r.successful = false;
    r.reason = why;
    return r;
  };

  FollowerConfig lane = mux.lane().config();
  MuxConfig out = mux.config();
  std::map<std::string, ar_path_tracker::TrackerConfig> profiles;   // 바뀌는 프로파일만
  for (const auto & p : ps) {
    const std::string & n = p.get_name();
    const bool is_double = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE;
    if (n == "use_sim_time") {
      continue;
    } else if (n == "on_ticks" || n == "off_ticks") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {return reject(n + ": 정수여야 함");}
      (n == "on_ticks" ? lane.on_ticks : lane.off_ticks) = static_cast<int>(p.as_int());
    } else if (double * f = lane_field(lane, n)) {
      if (!is_double) {return reject(n + ": 실수여야 함");}
      *f = p.as_double();
    } else if (n == "flag_timeout") {
      if (!is_double || !(p.as_double() > 0.0)) {return reject(n + ": 0 보다 큰 실수여야 함");}
      out.flag_timeout = p.as_double();
    } else if (n == "state_timeout") {
      if (!is_double || !(p.as_double() > 0.0)) {return reject(n + ": 0 보다 큰 실수여야 함");}
      out.state_timeout = p.as_double();
    } else if (n == "slow_speed") {
      if (!is_double || !(p.as_double() >= 0.0)) {return reject(n + ": 0 이상 실수여야 함 (음수면 후진 명령)");}
      out.slow_speed = p.as_double();
    } else if (n.rfind(kProfiles, 0) == 0 && n.find('.', kProfiles.size()) != std::string::npos) {
      const std::string name = n.substr(kProfiles.size(), n.rfind('.') - kProfiles.size());
      auto it = profiles.find(name);
      if (it == profiles.end()) {
        const ar_path_tracker::TrackerConfig * cur = mux.profile_config(name);
        if (!cur) {return reject(n + ": 설정에 없는 프로파일 '" + name + "'");}
        it = profiles.emplace(name, *cur).first;
      }
      if (!ar_path_tracker::update_tracker_config(it->second, p, kProfiles + name + ".")) {
        return reject(n + ": 모르는 프로파일 값이거나 실수가 아님");
      }
    } else {
      return reject(n + ": 실행 중에는 못 바꿈 (config/lane_follower.yaml 에서 고치고 다시 실행)");
    }
  }
  mux.lane().set_config(lane);
  mux.set_config(out);
  for (const auto & kv : profiles) {mux.set_profile_config(kv.first, kv.second);}
  return r;
}

}  // namespace ar_lane_follower
