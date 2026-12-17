// 미션 노드 뼈대. 복사해서 새 미션을 만들고 TemplateMission을 자기 로직으로 바꾼다.
#include <chrono>
#include <memory>
#include <string>

#include "ar_mission_template/template_mission.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

namespace ar_mission_template
{

class TemplateMissionNode : public rclcpp::Node
{
public:
  TemplateMissionNode()
  : rclcpp::Node("template_mission")
  {
    const auto id = static_cast<uint8_t>(declare_parameter("mission_id", 5));
    const std::string name = declare_parameter("mission_name", std::string("bump"));
    logic_ = std::make_unique<TemplateMission>(
      id, declare_parameter("speed_limit", 0.1), declare_parameter("done_after", 0.0));

    // 출력: LANE_MISSION_SPEED 미션은 speed_limit, MISSION 모드 미션은 /ar/cmd/<이름> (AckermannDrive)
    limit_pub_ = create_publisher<std_msgs::msg::Float32>("/ar/speed_limit/" + name, 10);
    done_pub_ = create_publisher<std_msgs::msg::Bool>("/ar/mission/" + name + "/done", 10);
    debug_pub_ = create_publisher<std_msgs::msg::String>("~/debug", 10);
    state_sub_ = create_subscription<ar_msgs::msg::MissionState>(
      "/ar/mission_state", 10,
      [this](ar_msgs::msg::MissionState::SharedPtr m) {
        mission_id_ = m->mission_id;
        driving_ = m->run_state == ar_msgs::msg::MissionState::RUN_DRIVING;
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {on_timer(0.05);});
  }

private:
  void on_timer(double dt)
  {
    const TemplateOutput out = logic_->update(mission_id_, driving_, dt);
    if (!out.active) {
      done_sent_ = false;
      return;
    }
    std_msgs::msg::Float32 lim;
    lim.data = static_cast<float>(out.speed_limit);
    limit_pub_->publish(lim);
    if (out.done && !done_sent_) {
      std_msgs::msg::Bool d;
      d.data = true;
      done_pub_->publish(d);
      done_sent_ = true;
    }
    std_msgs::msg::String dbg;
    dbg.data = "active limit=" + std::to_string(out.speed_limit) + (out.done ? " done" : "");
    debug_pub_->publish(dbg);
  }

  std::unique_ptr<TemplateMission> logic_;
  uint8_t mission_id_ = 0;
  bool driving_ = false;
  bool done_sent_ = false;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr limit_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_mission_template

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ar_mission_template::TemplateMissionNode>());
  rclcpp::shutdown();
  return 0;
}
