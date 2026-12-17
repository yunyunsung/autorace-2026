#pragma once

#include <chrono>
#include <memory>
#include <vector>

#include "ar_mission_manager/mission_sequencer.hpp"
#include "ar_mission_manager/odom_distance.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace ar_mission_manager
{

// MissionSequencer 를 토픽에 연결한다. 판단은 전부 MissionSequencer 가 한다.
class MissionManagerNode : public rclcpp::Node
{
public:
  explicit MissionManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // 이벤트 처리 후 호출: 전환이 있었으면 로그 + 즉시 publish + lane enable 갱신
  void after_event(bool changed, const SequencerState & before);
  void publish_state();
  void on_timer();

  std::unique_ptr<MissionSequencer> seq_;
  OdomDistance odom_;
  std::chrono::steady_clock::time_point last_tick_;

  rclcpp::Publisher<ar_msgs::msg::MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr start_sub_, manual_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_line_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr ahead_sub_;   // 앞 선까지 남은 거리
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr set_sub_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr> done_subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_mission_manager
