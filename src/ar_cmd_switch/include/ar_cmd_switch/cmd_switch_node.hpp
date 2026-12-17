#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "ar_cmd_switch/cmd_selector.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

namespace ar_cmd_switch
{

// 지금 미션의 입력을 CmdSelector에 넣고, 고른 명령 하나를 output_topic으로 보낸다.
// output_topic(/limo/ack_cmd)은 이 노드만 publish해야 한다.
class CmdSwitchNode : public rclcpp::Node
{
public:
  explicit CmdSwitchNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // output_topic에 정지({0,0})를 바로 보낸다 (종료 시 main에서 호출)
  void publish_stop();

private:
  struct Latest
  {
    Cmd cmd;
    double speed_limit = 0.0;
    double cmd_stamp = -1e9;
    double limit_stamp = -1e9;
  };

  // 받은 시각과 끊김 판정은 steady clock (시스템 시계 보정, use_sim_time에 영향 없음)
  double now_s() {return steady_.now().seconds();}
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  void on_timer();

  std::unique_ptr<CmdSelector> selector_;
  SelectorInputs in_;               // 상태·차선·estop은 여기에 바로 저장
  std::array<Latest, 9> mission_;   // 미션 번호별 마지막 입력 (지금 미션 것만 씀)

  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr out_pub_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDrive>::SharedPtr lane_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> mission_subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_cmd_switch
