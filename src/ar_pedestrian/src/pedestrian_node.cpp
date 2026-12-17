// M3 보행자 정지 노드. 흰 가로선 마스크(sl) → 바닥 띠 → 횡단보도 정지선 추적 → 속도 상한.
// 모드 LANE_MISSION_SPEED: 조향은 차선 노드가 하고, 이 노드는 /ar/speed_limit/<이름> 만 낸다.
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "ar_ground_vision/bev_mask.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "ar_pedestrian/pedestrian_mission.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

namespace ar_pedestrian
{

using ar_ground_vision::BandParams;
using ar_ground_vision::BevMask;
using ar_ground_vision::BevParams;
using ar_ground_vision::CameraModel;

class PedestrianNode : public rclcpp::Node
{
public:
  PedestrianNode()
  : rclcpp::Node("pedestrian")
  {
    PedestrianParams p;
    p.mission_id = static_cast<uint8_t>(declare_parameter("mission_id", 3));
    name_ = declare_parameter("mission_name", std::string("pedestrian"));
    p.front_x = declare_parameter("front_x", p.front_x);
    p.stop_offset = declare_parameter("stop_offset", p.stop_offset);
    p.v_search = declare_parameter("v_search", p.v_search);
    p.v_creep = declare_parameter("v_creep", p.v_creep);
    p.a_dec = declare_parameter("a_dec", p.a_dec);
    p.stop_lead = declare_parameter("stop_lead", p.stop_lead);
    p.tau_v = declare_parameter("tau_v", p.tau_v);
    p.odom_scale = declare_parameter("odom_scale", p.odom_scale);
    p.v_go = declare_parameter("v_go", p.v_go);
    p.stop_v_eps = declare_parameter("stop_v_eps", p.stop_v_eps);
    p.stop_hold = declare_parameter("stop_hold", p.stop_hold);
    p.wait_time = declare_parameter("wait_time", p.wait_time);
    // 출발 허가 토픽 (std_msgs/Bool). 비우면 wait_time 만 지나면 출발 (M3). M1 은 신호등 GO 를 여기로 받는다
    const std::string go_topic = declare_parameter("go_topic", std::string(""));
    go_timeout_ = declare_parameter("go_timeout", 0.5);
    p.wait_for_go = !go_topic.empty();
    p.pass_on_go = declare_parameter("pass_on_go", p.pass_on_go);
    p.give_up_dist = declare_parameter("give_up_dist", p.give_up_dist);
    p.pass_margin = declare_parameter("pass_margin", p.pass_margin);
    p.stop_line_s = declare_parameter("stop_line_s", p.stop_line_s);
    p.prior_gate = declare_parameter("prior_gate", p.prior_gate);
    p.prior_stop = declare_parameter("prior_stop", p.prior_stop);
    test_blind_s_ = declare_parameter("test_blind_s", -1.0);   // 시험용: 진행 거리가 이 값 이상이면 마스크를 안 본다 (음수 = 끔)
    auto & tp = p.tracker;
    tp.meas_x_max = declare_parameter("meas_x_max", tp.meas_x_max);
    tp.pos_x_max = declare_parameter("pos_x_max", tp.pos_x_max);
    tp.assoc_gate = declare_parameter("assoc_gate", tp.assoc_gate);
    tp.min_hits = static_cast<int>(declare_parameter("min_hits", tp.min_hits));
    tp.pair_gap_min = declare_parameter("pair_gap_min", tp.pair_gap_min);
    tp.pair_gap_max = declare_parameter("pair_gap_max", tp.pair_gap_max);
    tp.partner_min_hits = static_cast<int>(declare_parameter("partner_min_hits", tp.partner_min_hits));
    tp.forget_behind = declare_parameter("forget_behind", tp.forget_behind);
    logic_ = std::make_unique<PedestrianMission>(p);

    bevp_.x_min = declare_parameter("bev_x_min", bevp_.x_min);
    bevp_.x_max = declare_parameter("bev_x_max", bevp_.x_max);
    bevp_.y_half = declare_parameter("bev_y_half", bevp_.y_half);
    bevp_.res = declare_parameter("bev_res", bevp_.res);
    bandp_.center_half = declare_parameter("band_center_half", bandp_.center_half);
    bandp_.min_valid = declare_parameter("band_min_valid", bandp_.min_valid);
    bandp_.fill = declare_parameter("band_fill", bandp_.fill);
    bandp_.max_thick = declare_parameter("band_max_thick", bandp_.max_thick);

    // 카메라: ar_parking 과 같은 값·같은 규칙 (parking.yaml 설명). 내부값 출처와 pitch 는 한 쌍
    cam_.cam_x = declare_parameter("cam_x", cam_.cam_x);
    cam_.cam_y = declare_parameter("cam_y", cam_.cam_y);
    cam_.cam_h = declare_parameter("cam_height", cam_.cam_h);
    const double pitch_topic = declare_parameter("cam_pitch_deg_topic", 6.5);
    const double pitch_yaml = declare_parameter("cam_pitch_deg_yaml", 5.6);
    intr_source_ = declare_parameter("camera_intrinsics_source", std::string("topic"));
    cam_.pitch_deg = ar_ground_vision::pitch_for_source(intr_source_, pitch_topic, pitch_yaml);
    cam_.fx = declare_parameter("cam_fx", cam_.fx);
    cam_.fy = declare_parameter("cam_fy", cam_.fy);
    cam_.cx = declare_parameter("cam_cx", cam_.cx);
    cam_.cy = declare_parameter("cam_cy", cam_.cy);
    cam_.width = static_cast<int>(declare_parameter("cam_width", cam_.width));
    cam_.height = static_cast<int>(declare_parameter("cam_height_px", cam_.height));
    const std::vector<double> dist = declare_parameter("cam_dist",
        std::vector<double>(cam_.d.begin(), cam_.d.begin() + 5));
    for (size_t i = 0; i < dist.size() && i < cam_.d.size(); ++i) {cam_.d[i] = dist[i];}
    if (intr_source_ == "yaml") {
      bev_ = std::make_unique<BevMask>(cam_, bevp_);
      RCLCPP_INFO(get_logger(), "camera_intrinsics_source=yaml: 체커보드 내부값 + pitch %.2f°", cam_.pitch_deg);
    } else {
      RCLCPP_INFO(get_logger(), "camera_intrinsics_source=topic: camera_info 내부값 + pitch %.2f°", cam_.pitch_deg);
    }
    mask_timeout_ = declare_parameter("mask_timeout", 1.0);
    odom_timeout_ = declare_parameter("odom_timeout", 0.5);

    limit_pub_ = create_publisher<std_msgs::msg::Float32>("/ar/speed_limit/" + name_, 10);
    done_pub_ = create_publisher<std_msgs::msg::Bool>("/ar/mission/" + name_ + "/done", 10);
    debug_pub_ = create_publisher<std_msgs::msg::String>("~/debug", 10);
    state_sub_ = create_subscription<ar_msgs::msg::MissionState>(
      "/ar/mission_state", 10, [this](ar_msgs::msg::MissionState::ConstSharedPtr m) {
        course_s_ = m->s;
        logic_->on_state(m->mission_id, m->next_mission_id,
          m->run_state == ar_msgs::msg::MissionState::RUN_DRIVING, m->s);
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter("odom_topic", std::string("/odom")), 50,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음");   // up 이 이 줄로 구동부 연결을 확인한다 (tools/ar.bash)
        last_odom_rx_ = now().seconds();
        logic_->on_odom(stamp_s(m->header.stamp), m->pose.pose.position.x, m->pose.pose.position.y,
          m->twist.twist.linear.x);
      });
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter("camera_info_topic", std::string("/camera/color/camera_info")), 10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {on_info(*m);});
    const std::string sl_topic = declare_parameter("sl_mask_topic", std::string("/ar/lane/sl_mask"));
    sl_sub_ = create_subscription<sensor_msgs::msg::Image>(sl_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_mask(*m);});
    if (p.wait_for_go) {
      go_sub_ = create_subscription<std_msgs::msg::Bool>(go_topic, 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          go_ = m->data;
          last_go_rx_ = now().seconds();
        });
      RCLCPP_INFO(get_logger(), "출발 허가 %s 를 기다린다 (완전정지 뒤 true 여야 출발)", go_topic.c_str());
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {on_timer();});
    RCLCPP_INFO(get_logger(), "pedestrian(미션 %d): %s 로 횡단보도 정지선, 출력 /ar/speed_limit/%s",
      p.mission_id, sl_topic.c_str(), name_.c_str());
  }

private:
  double stamp_s(const builtin_interfaces::msg::Time & t)
  {
    const double s = t.sec + t.nanosec * 1e-9;
    return s > 0.0 ? s : now().seconds();
  }

  void on_info(const sensor_msgs::msg::CameraInfo & m)
  {
    if (bev_ || m.k[0] <= 0.0) {return;}   // yaml 출처면 이미 만듦
    cam_.fx = m.k[0];
    cam_.fy = m.k[4];
    cam_.cx = m.k[2];
    cam_.cy = m.k[5];
    cam_.width = static_cast<int>(m.width);
    cam_.height = static_cast<int>(m.height);
    cam_.d.fill(0.0);
    for (size_t i = 0; i < m.d.size() && i < cam_.d.size(); ++i) {cam_.d[i] = m.d[i];}
    bev_ = std::make_unique<BevMask>(cam_, bevp_);
    RCLCPP_INFO(get_logger(), "camera_info %dx%d fx=%.1f → 바닥 투영표 생성", cam_.width, cam_.height, cam_.fx);
  }

  void on_mask(const sensor_msgs::msg::Image & m)
  {
    last_mask_rx_ = now().seconds();
    if (m.encoding != "mono8") {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "마스크 형식 %s (mono8 이어야 함)", m.encoding.c_str());
      return;
    }
    if (!bev_) {return;}   // camera_info 가 아직
    if (test_blind_s_ >= 0.0 && course_s_ >= test_blind_s_) {return;}   // 시험용: 인지가 끊긴 것으로
    if (!bev_->sample(m.data.data(), static_cast<int>(m.width), static_cast<int>(m.height),
      static_cast<int>(m.step), valid_, on_))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "마스크 %ux%u 가 카메라 %dx%d 와 가로세로비가 다름",
        m.width, m.height, cam_.width, cam_.height);
      return;
    }
    logic_->on_bands(stamp_s(m.header.stamp), bev_->find_bands(valid_, on_, bandp_));
  }

  void on_timer()
  {
    // 출발 허가가 끊기면(go_timeout) 허가 없음으로 본다
    const bool go_ok = go_sub_ && go_ && now().seconds() - last_go_rx_ <= go_timeout_;
    logic_->set_go(go_ok);
    const PedOutput out = logic_->step();
    if (logic_->last_event() != last_event_) {
      last_event_ = logic_->last_event();
      RCLCPP_INFO(get_logger(), "[%s] %s", name_.c_str(), last_event_.c_str());
    }
    if (!out.active) {
      done_sent_ = false;
      return;
    }
    const double t = now().seconds();
    double limit = out.speed_limit;
    if (t - last_odom_rx_ > odom_timeout_ && out.phase != PedPhase::kGo) {
      limit = 0.0;   // 거리를 모르면 세운다
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "[%s] odom 이 %.1f s 넘게 안 옴 → 정지",
        name_.c_str(), odom_timeout_);
    }
    if (out.phase == PedPhase::kApproach && t - last_mask_rx_ > mask_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[%s] sl 마스크가 %.1f s 넘게 안 옴. ar_lane_perception 엔진에 sl_prob 출력이 있는지 확인",
        name_.c_str(), mask_timeout_);
    }
    std_msgs::msg::Float32 lim;
    lim.data = static_cast<float>(limit);
    limit_pub_->publish(lim);
    if (out.done && !done_sent_) {
      std_msgs::msg::Bool d;
      d.data = true;
      done_pub_->publish(d);
      done_sent_ = true;
    }
    char buf[200];
    const auto & cl = logic_->tracker().clusters();
    std::snprintf(buf, sizeof(buf), "%s limit=%.3f s=%.3f target=%d conf=%d remain=%.3f lines=%zu",
      phase_name(out.phase), limit, logic_->s_odom(), out.has_target ? 1 : 0, out.confirmed ? 1 : 0,
      out.remaining, cl.size());
    std::string dbg = buf;
    if (go_sub_) {dbg += go_ok ? " go=1" : " go=0";}
    for (const auto & c : cl) {
      std::snprintf(buf, sizeof(buf), " %.2f/%d", c.pos - logic_->s_odom(), c.hits);   // 뒷축 → 선 [m]/횟수
      dbg += buf;
    }
    std_msgs::msg::String s;
    s.data = dbg;
    debug_pub_->publish(s);
  }

  std::string name_, intr_source_, last_event_;
  std::unique_ptr<PedestrianMission> logic_;
  CameraModel cam_;
  BevParams bevp_;
  BandParams bandp_;
  std::unique_ptr<BevMask> bev_;
  std::vector<uint8_t> valid_, on_;
  double mask_timeout_ = 1.0, odom_timeout_ = 0.5;
  double last_mask_rx_ = 0.0, last_odom_rx_ = 0.0;
  double go_timeout_ = 0.5, last_go_rx_ = 0.0;
  double test_blind_s_ = -1.0, course_s_ = 0.0;
  bool go_ = false;
  bool done_sent_ = false;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr limit_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sl_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_pedestrian

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ar_pedestrian::PedestrianNode>());
  rclcpp::shutdown();
  return 0;
}
