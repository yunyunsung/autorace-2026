// M1 신호등 판정 노드. 검출(/ar/perception/detections) → 신호등 색·GO → ~/go, ~/debug.
// 이 노드는 판정만 한다. 정지선 정지·속도 상한(/ar/speed_limit/traffic_light)·done 은
// ar_pedestrian 의 정지선 노드를 M1 설정으로 띄워서 맡기고, 그 노드가 ~/go 를 출발 허가로 받는다 (lane_tl_test.launch.py).
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "ar_msgs/msg/detection.hpp"
#include "ar_msgs/msg/detection_array.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "ar_traffic_light/traffic_light_judge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace ar_traffic_light
{

using ar_msgs::msg::Detection;
using ar_msgs::msg::DetectionArray;
using ar_msgs::msg::MissionState;
using SteadyClock = std::chrono::steady_clock;

class TrafficLightNode : public rclcpp::Node
{
public:
  TrafficLightNode()
  : rclcpp::Node("traffic_light")
  {
    // 값은 모두 YAML 에서 (config/traffic_light.yaml). 빠지면 시작하지 않는다
    mission_id_ = static_cast<uint8_t>(declare_parameter<int64_t>("mission_id"));
    JudgeParams p;
    p.ids = {Detection::TRAFFIC_LIGHT, Detection::LIGHT_RED, Detection::LIGHT_YELLOW, Detection::LIGHT_GREEN};
    p.body_score = declare_parameter<double>("body_score");
    p.lamp_score = declare_parameter<double>("lamp_score");
    p.window = declare_parameter<double>("window");
    p.go_ratio = declare_parameter<double>("go_ratio");
    p.stop_ratio = declare_parameter<double>("stop_ratio");
    p.min_frames = static_cast<int>(declare_parameter<int64_t>("min_frames"));
    p.release_frames = static_cast<int>(declare_parameter<int64_t>("release_frames"));
    p.blind_timeout = declare_parameter<double>("blind_timeout");
    p.cap_timeout = declare_parameter<double>("cap_timeout");
    input_timeout_ = declare_parameter<double>("input_timeout");
    judge_ = std::make_unique<TrafficLightJudge>(p);   // 값이 틀리면 여기서 멈춤
    RCLCPP_INFO(get_logger(),
      "M1 신호등 판정: 문턱 %.2f/%.2f, 창 %.2f s, GO %.0f%%, 해제 %.0f%%, 최소 %d장, blind %.1f s, cap %.1f s (0 = 끔)",
      p.body_score, p.lamp_score, p.window, 100.0 * p.go_ratio, 100.0 * p.stop_ratio, p.min_frames,
      p.blind_timeout, p.cap_timeout);

    debug_pub_ = create_publisher<std_msgs::msg::String>("~/debug", 10);
    go_pub_ = create_publisher<std_msgs::msg::Bool>("~/go", 10);
    state_sub_ = create_subscription<MissionState>(
      "/ar/mission_state", 10, [this](MissionState::ConstSharedPtr m) {on_state(*m);});
    det_sub_ = create_subscription<DetectionArray>(
      declare_parameter<std::string>("det_topic"), 10,
      [this](DetectionArray::ConstSharedPtr m) {on_detections(*m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {on_timer();});
  }

private:
  // 내 미션이고 주행 중일 때만 판정. 바뀔 때마다 (M1 진입, 재출발 대기, M1 이탈) 처음부터
  void on_state(const MissionState & m)
  {
    const bool active = m.mission_id == mission_id_ && m.run_state == MissionState::RUN_DRIVING;
    if (active == active_) {return;}
    active_ = active;
    judge_->reset();
    input_lost_ = false;
    if (active) {
      RCLCPP_INFO(get_logger(), "M1 판정 시작 (초기화)");
    } else {
      RCLCPP_INFO(get_logger(), "M1 판정 멈춤 (mission %u, run_state %u)",
        static_cast<unsigned>(m.mission_id), static_cast<unsigned>(m.run_state));
    }
  }

  void on_detections(const DetectionArray & m)
  {
    last_rx_ = SteadyClock::now();
    got_input_ = true;
    if (!active_) {return;}
    input_lost_ = false;

    std::vector<Det> dets;
    dets.reserve(m.detections.size());
    for (const auto & d : m.detections) {
      dets.push_back({d.class_id, d.score, d.x1, d.y1, d.x2, d.y2});
    }
    // 창은 header.stamp 로 센다. 손으로 낸 시험 토픽처럼 stamp 가 비었으면 받은 시각
    double t = rclcpp::Time(m.header.stamp).seconds();
    if (t <= 0.0) {t = now().seconds();}

    const bool was_go = judge_->status().go;
    const JudgeStatus & s = judge_->on_frame(t, dets);
    if (s.go && !was_go) {
      RCLCPP_INFO(get_logger(), "GO (%s): 초록 %.0f%% / %d장, t=%.1f s",
        to_string(s.reason), 100.0 * s.green_ratio, s.n, s.elapsed);
    } else if (!s.go && was_go) {
      RCLCPP_INFO(get_logger(), "GO 해제: %s, 빨강+노랑 %.0f%% / %d장, t=%.1f s",
        to_string(s.color), 100.0 * s.stop_ratio, s.n, s.elapsed);
    }
  }

  void on_timer()
  {
    const bool stale = got_input_ &&
      std::chrono::duration<double>(SteadyClock::now() - last_rx_).count() > input_timeout_;
    if (active_ && stale && !input_lost_) {
      judge_->on_input_lost();
      input_lost_ = true;
      RCLCPP_WARN(get_logger(), "검출이 %.1f s 넘게 안 옴: 색 모름 (GO 는 유지)", input_timeout_);
    }
    const JudgeStatus & s = judge_->status();
    std_msgs::msg::Bool go;
    // 20 Hz. 검출이 끊기면(stale) 빨강으로 바뀐 걸 알 수 없으므로 출발 금지. 정지선 노드는 이 토픽이 끊겨도 허가 없음으로 본다
    go.data = active_ && s.go && got_input_ && !stale;
    go_pub_->publish(go);
    const char * input = !got_input_ ? "none" : stale ? "lost" : "ok";
    char buf[256];
    std::snprintf(buf, sizeof(buf),
      "active=%d color=%s go=%d reason=%s n=%d green=%.2f stop=%.2f frame=%s body=%.2f lamp=%.2f "
      "seen=%d t=%.1f input=%s",
      active_ ? 1 : 0, to_string(s.color), s.go ? 1 : 0, to_string(s.reason), s.n, s.green_ratio,
      s.stop_ratio, to_string(s.last.color), s.last.body_found ? s.last.body.score : 0.0F,
      s.last.lamp_score, s.seen ? 1 : 0, s.elapsed, input);
    std_msgs::msg::String msg;
    msg.data = buf;
    debug_pub_->publish(msg);
  }

  std::unique_ptr<TrafficLightJudge> judge_;
  uint8_t mission_id_ = 0;
  double input_timeout_ = 0.0;
  bool active_ = false;
  bool got_input_ = false;
  bool input_lost_ = false;
  SteadyClock::time_point last_rx_{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr go_pub_;
  rclcpp::Subscription<MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<DetectionArray>::SharedPtr det_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_traffic_light

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ar_traffic_light::TrafficLightNode>());
  rclcpp::shutdown();
  return 0;
}
