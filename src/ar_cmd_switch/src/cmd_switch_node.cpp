#include "ar_cmd_switch/cmd_switch_node.hpp"

#include <chrono>
#include <stdexcept>

namespace ar_cmd_switch
{
namespace
{
template<typename T>
std::vector<T> need9(const std::vector<T> & v, const std::string & name)
{
  if (v.size() != 9) {
    throw std::invalid_argument(
            "parameter '" + name + "' needs 9 entries (mission id 0..8), got " +
            std::to_string(v.size()));
  }
  return v;
}
}  // namespace

CmdSwitchNode::CmdSwitchNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("cmd_switch", options)
{
  const double rate_hz = declare_parameter("rate_hz", 50.0);
  SelectorParams p;
  p.state_timeout = declare_parameter("state_timeout", 0.5);
  p.stale_timeout = declare_parameter("stale_timeout", 0.3);
  p.handoff_time = declare_parameter("handoff_time", 0.3);
  const std::string output_topic = declare_parameter("output_topic", std::string("/limo/ack_cmd"));
  const std::string lane_topic = declare_parameter("lane_topic", std::string("/ar/cmd/lane"));
  const auto names = need9(declare_parameter("mission_names", std::vector<std::string>{
      "", "traffic_light", "fork", "pedestrian", "parking", "bump", "slow_guide", "three_lane",
      "cones"}), "mission_names");
  const auto modes = need9(declare_parameter("modes", std::vector<std::string>{
      "LANE", "LANE_MISSION_SPEED", "MISSION", "LANE_MISSION_SPEED", "MISSION",
      "LANE_SPEED_CAP", "LANE_SPEED_CAP", "MISSION", "MISSION"}), "modes");
  const auto caps = need9(declare_parameter("speed_caps", std::vector<double>{
      0.0, 0.0, 0.0, 0.0, 0.0, 0.2, 0.2, 0.0, 0.0}), "speed_caps");
  const auto on_stale = need9(declare_parameter("on_stale", std::vector<std::string>(9, "stop")),
      "on_stale");

  std::array<ModeConfig, 9> cfg;
  for (size_t i = 0; i < 9; ++i) {
    cfg[i] = ModeConfig{parse_mode(modes[i]), caps[i], parse_on_stale(on_stale[i])};
  }
  selector_ = std::make_unique<CmdSelector>(p, cfg);

  out_pub_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(output_topic, 10);
  state_sub_ = create_subscription<ar_msgs::msg::MissionState>(
    "/ar/mission_state", 10, [this](ar_msgs::msg::MissionState::SharedPtr m) {
      in_.run_state = m->run_state;
      in_.mission_id = m->mission_id;
      in_.state_stamp = now_s();
    });
  lane_sub_ = create_subscription<ackermann_msgs::msg::AckermannDrive>(
    lane_topic, 10, [this](ackermann_msgs::msg::AckermannDrive::SharedPtr m) {
      in_.lane = Cmd{m->speed, m->steering_angle};
      in_.lane_stamp = now_s();
    });
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/ar/estop", 10, [this](std_msgs::msg::Bool::SharedPtr m) {in_.estop = m->data;});
  for (size_t i = 1; i < 9; ++i) {
    mission_subs_.push_back(create_subscription<ackermann_msgs::msg::AckermannDrive>(
        "/ar/cmd/" + names[i], 10, [this, i](ackermann_msgs::msg::AckermannDrive::SharedPtr m) {
          mission_[i].cmd = Cmd{m->speed, m->steering_angle};
          mission_[i].cmd_stamp = now_s();
        }));
    mission_subs_.push_back(create_subscription<std_msgs::msg::Float32>(
        "/ar/speed_limit/" + names[i], 10, [this, i](std_msgs::msg::Float32::SharedPtr m) {
          mission_[i].speed_limit = m->data;
          mission_[i].limit_stamp = now_s();
        }));
  }

  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), [this]() {on_timer();});
  RCLCPP_INFO(get_logger(), "cmd_switch -> %s (%.0f Hz)", output_topic.c_str(), rate_hz);
}

void CmdSwitchNode::on_timer()
{
  SelectorInputs in = in_;
  if (in.mission_id < mission_.size()) {
    const Latest & m = mission_[in.mission_id];
    in.mission = m.cmd;
    in.mission_stamp = m.cmd_stamp;
    in.speed_limit = m.speed_limit;
    in.speed_limit_stamp = m.limit_stamp;
  }
  const Cmd c = selector_->select(in, now_s());
  ackermann_msgs::msg::AckermannDrive out;
  out.speed = static_cast<float>(c.speed);
  out.steering_angle = static_cast<float>(c.steer);
  out_pub_->publish(out);
}

void CmdSwitchNode::publish_stop()
{
  out_pub_->publish(ackermann_msgs::msg::AckermannDrive());
}

}  // namespace ar_cmd_switch
