// slow_zone 노드: /ar/mission_state(20 Hz) 가 서행 미션 + 주행 중이면 /ar/control/slow = true 를 계속 보낸다.
// 서행 미션 목록은 slow_missions (기본 5 방지턱, 6 서행 유도선). M6 서행 유도선 노드가 병합되면 6 은 그 노드가 맡는다.
// 11-16 방지턱 통과 판단 (bump_detect): 방지턱 미션(bump_mission) 중 IMU 기울기가 앞바퀴 쪽으로 일정 이상 바뀌면 bump_hold 뒤
//   /ar/mission/bump/done 을 보낸다 → 미션 매니저가 방지턱 미션을 끝내 서행이 풀리고 평소 속도로 (bump_detector.hpp).
//   못 보면 미션 매니저의 max_duration(시간 초과)으로 끝난다.
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "ar_msgs/msg/mission_state.hpp"
#include "ar_slow_zone/bump_detector.hpp"
#include "ar_slow_zone/slow_zone.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"

class SlowZoneNode : public rclcpp::Node
{
public:
  SlowZoneNode()
  : rclcpp::Node("slow_zone"), zone_(missions())
  {
    pub_ = create_publisher<std_msgs::msg::Bool>(declare_parameter<std::string>("slow_topic"), 10);
    sub_ = create_subscription<ar_msgs::msg::MissionState>("/ar/mission_state", 10,
        [this](ar_msgs::msg::MissionState::ConstSharedPtr m) {on_state(*m);});
    bump_on_ = declare_parameter<bool>("bump_detect", false);
    bump_mission_ = static_cast<int>(declare_parameter<int64_t>("bump_mission", 5));
    ar_slow_zone::BumpConfig bc;
    bc.tilt_deg = declare_parameter<double>("bump_tilt_deg", bc.tilt_deg);
    bc.base_window = declare_parameter<double>("bump_base_window", bc.base_window);
    bc.front_sign = static_cast<int>(declare_parameter<int64_t>("bump_front_sign", bc.front_sign));
    bc.hold = declare_parameter<double>("bump_hold", bc.hold);
    hold_ = bc.hold;
    bump_ = ar_slow_zone::BumpDetector(bc);
    if (bump_on_) {
      pub_done_ = create_publisher<std_msgs::msg::Bool>(
        declare_parameter<std::string>("bump_done_topic", "/ar/mission/bump/done"), 10);
      sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(declare_parameter<std::string>("imu_topic", "/imu"),
        rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
    }
  }

private:
  std::vector<uint8_t> missions()
  {
    std::vector<uint8_t> out;
    for (const auto v : declare_parameter<std::vector<int64_t>>("slow_missions")) {
      out.push_back(static_cast<uint8_t>(v));
    }
    return out;
  }

  void on_state(const ar_msgs::msg::MissionState & m)
  {
    const auto d = zone_.update(m.mission_id, m.run_state);
    if (d.publish) {
      std_msgs::msg::Bool b;
      b.data = d.slow;
      pub_->publish(b);
      if (d.slow != last_) {
        RCLCPP_INFO(get_logger(), "미션 %u: 서행 %s", static_cast<unsigned>(m.mission_id), d.slow ? "켬" : "끔");
        last_ = d.slow;
      }
    }
    if (!bump_on_) {return;}
    const bool in_bump = m.mission_id == bump_mission_ && m.run_state == ar_msgs::msg::MissionState::RUN_DRIVING;
    if (in_bump && !bump_.active()) {
      bump_.start();
      seen_log_ = false;
      RCLCPP_INFO(get_logger(), "방지턱 감지 시작");
    } else if (!in_bump && bump_.active()) {
      bump_.stop();
      RCLCPP_INFO(get_logger(), "방지턱 감지 끝 (미션 바뀜, %s)", bump_.seen() ? "감지했음" : "못 봄");
    }
  }

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    if (!bump_.active()) {return;}
    const auto & q = m.orientation;
    const double s = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    const double pitch = std::asin(s) * 180.0 / M_PI;
    const bool passed = bump_.on_pitch(now().seconds(), pitch);
    if (bump_.seen() && !seen_log_) {
      seen_log_ = true;
      RCLCPP_INFO(get_logger(), "방지턱 감지 (기울기 변화 %+.1f deg): %.1f s 뒤 서행 끝", bump_.change(), hold_);
    }
    if (passed) {
      std_msgs::msg::Bool b;
      b.data = true;
      pub_done_->publish(b);
      RCLCPP_INFO(get_logger(), "방지턱 통과 → 방지턱 미션 끝 알림");
    }
  }

  ar_slow_zone::SlowZone zone_;
  ar_slow_zone::BumpDetector bump_;
  bool last_ = false, bump_on_ = false;
  int bump_mission_ = 5;
  bool seen_log_ = false;
  double hold_ = 3.0;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_, pub_done_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SlowZoneNode>());
  rclcpp::shutdown();
  return 0;
}
