// plan switch 노드: 미션 번호마다 따라갈 경로를 골라 /ar/plan/path (ar_msgs/PlanPath) 로 control 에 넘긴다.
//
// 구독  /ar/mission_state (ar_msgs/MissionState)  지금 미션 번호 (미션은 미션 매니저 혼자 정한다)
//       lane_topic  (ar_msgs/LanePath)            차선 경로 (ar_lane_planner) → PlanPath(PROFILE_LANE) 로 바꿔 넘김
//       /ar/plan/<이름> (ar_msgs/PlanPath)          미션 경로 (sources 표에 나오는 이름마다)
// 발행  output_topic (ar_msgs/PlanPath)           고른 경로 (그대로)
//       ~/source (std_msgs/String)                고른 출처가 바뀔 때마다
#include <memory>
#include <string>
#include <vector>

#include "ar_msgs/msg/lane_path.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "ar_msgs/msg/plan_path.hpp"
#include "ar_plan_switch/lane_to_plan.hpp"
#include "ar_plan_switch/plan_selector.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace ar_plan_switch
{

using ar_msgs::msg::LanePath;
using ar_msgs::msg::MissionState;
using ar_msgs::msg::PlanPath;

class PlanSwitchNode : public rclcpp::Node
{
public:
  PlanSwitchNode()
  : rclcpp::Node("plan_switch")
  {
    SelectorConfig c;
    c.sources = declare_parameter<std::vector<std::string>>("sources");
    c.grace = declare_parameter<double>("grace");
    sel_ = std::make_unique<PlanSelector>(c);   // 표가 틀리면 여기서 멈춤
    const std::string prefix = declare_parameter<std::string>("mission_topic_prefix");

    out_pub_ = create_publisher<PlanPath>(declare_parameter<std::string>("output_topic"), 10);
    source_pub_ = create_publisher<std_msgs::msg::String>("~/source", rclcpp::QoS(1).transient_local());
    state_sub_ = create_subscription<MissionState>("/ar/mission_state", 10,
        [this](MissionState::ConstSharedPtr m) {
          const std::string before = sel_->selected();
          sel_->on_mission(m->mission_id, now().seconds());
          if (sel_->selected() != before || !announced_) {announce(m->mission_id);}
        });
    lane_sub_ = create_subscription<LanePath>(declare_parameter<std::string>("lane_topic"), 10,
        [this](LanePath::ConstSharedPtr m) {
          if (sel_->forward_lane(now().seconds())) {out_pub_->publish(lane_to_plan(*m));}
        });
    for (const auto & name : sel_->mission_sources()) {
      mission_subs_.push_back(create_subscription<PlanPath>(prefix + name, 10,
          [this, name](PlanPath::ConstSharedPtr m) {
            if (sel_->forward_mission(name, now().seconds())) {out_pub_->publish(*m);}
          }));
      RCLCPP_INFO(get_logger(), "미션 경로 구독: %s%s", prefix.c_str(), name.c_str());
    }
    RCLCPP_INFO(get_logger(), "plan_switch: 미션 번호별 출처 [%s], 진입 유예 %.2f s", join(c.sources).c_str(), c.grace);
  }

private:
  static std::string join(const std::vector<std::string> & v)
  {
    std::string s;
    for (size_t i = 0; i < v.size(); ++i) {s += (i ? ", " : "") + std::to_string(i) + ":" + v[i];}
    return s;
  }

  void announce(uint8_t id)
  {
    announced_ = true;
    std_msgs::msg::String s;
    s.data = sel_->selected();
    source_pub_->publish(s);
    RCLCPP_INFO(get_logger(), "미션 %u → 출처 %s", static_cast<unsigned>(id), s.data.c_str());
  }

  std::unique_ptr<PlanSelector> sel_;
  bool announced_ = false;
  rclcpp::Publisher<PlanPath>::SharedPtr out_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_pub_;
  rclcpp::Subscription<MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<LanePath>::SharedPtr lane_sub_;
  std::vector<rclcpp::Subscription<PlanPath>::SharedPtr> mission_subs_;
};

}  // namespace ar_plan_switch

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ar_plan_switch::PlanSwitchNode>());
  rclcpp::shutdown();
  return 0;
}
