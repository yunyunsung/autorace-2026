// 흰 시작선 알림 노드. 흰 가로선 마스크(sl) → 바닥 띠 → odom 위 선 위치 → 앞바퀴가 닿으면 /ar/perception/start_line.
// 미션 매니저가 다음 미션 s_start 의 거리 창 안에서 받으면 진입 + s 보정, 창 밖이면 무시한다.
#include <cmath>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "ar_ground_vision/bev_mask.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "ar_start_line/start_line_detector.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "std_msgs/msg/string.hpp"

namespace ar_start_line
{

using ar_ground_vision::BandParams;
using ar_ground_vision::BevMask;
using ar_ground_vision::BevParams;
using ar_ground_vision::CameraModel;

class StartLineNode : public rclcpp::Node
{
public:
  StartLineNode()
  : rclcpp::Node("start_line")
  {
    DetectorParams p;
    p.ref_x = declare_parameter("ref_x", p.ref_x);
    p.odom_scale = declare_parameter("odom_scale", p.odom_scale);
    auto & tp = p.tracker;
    tp.meas_x_max = declare_parameter("meas_x_max", tp.meas_x_max);
    tp.pos_x_max = declare_parameter("pos_x_max", tp.pos_x_max);
    tp.assoc_gate = declare_parameter("assoc_gate", tp.assoc_gate);
    tp.min_hits = static_cast<int>(declare_parameter("min_hits", tp.min_hits));
    tp.forget_behind = declare_parameter("forget_behind", tp.forget_behind);
    det_ = std::make_unique<StartLineDetector>(p);

    bevp_.x_min = declare_parameter("bev_x_min", bevp_.x_min);
    bevp_.x_max = declare_parameter("bev_x_max", bevp_.x_max);
    bevp_.y_half = declare_parameter("bev_y_half", bevp_.y_half);
    bevp_.res = declare_parameter("bev_res", bevp_.res);
    bandp_.center_half = declare_parameter("band_center_half", bandp_.center_half);
    bandp_.min_valid = declare_parameter("band_min_valid", bandp_.min_valid);
    bandp_.fill = declare_parameter("band_fill", bandp_.fill);
    bandp_.max_thick = declare_parameter("band_max_thick", bandp_.max_thick);
    // 비스듬한 선 (커브 직후 시작선). 가운데 가로 띠 판정이 놓친 선만 더한다
    oblique_ = declare_parameter("oblique_enable", oblique_);
    oblp_.min_len = declare_parameter("oblique_min_len", oblp_.min_len);
    oblp_.min_thick = declare_parameter("oblique_min_thick", oblp_.min_thick);
    oblp_.max_thick = declare_parameter("oblique_max_thick", oblp_.max_thick);
    oblp_.max_angle_deg = declare_parameter("oblique_max_angle_deg", oblp_.max_angle_deg);
    oblp_.max_extrap = declare_parameter("oblique_max_extrap", oblp_.max_extrap);

    // 카메라: ar_parking·ar_pedestrian 과 같은 값·같은 규칙. 내부값 출처와 pitch 는 한 쌍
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

    const std::string out_topic = declare_parameter("output_topic", std::string("/ar/perception/start_line"));
    line_pub_ = create_publisher<std_msgs::msg::Bool>(out_topic, 10);
    // 앞에 확인된 선까지 남은 거리 (앞바퀴 → 선) [m]. 선이 보이는 동안 50 Hz. 미션 매니저가 미리 시작할 때 쓴다
    ahead_pub_ = create_publisher<std_msgs::msg::Float32>(
      declare_parameter("ahead_topic", std::string("/ar/perception/start_line_ahead")), 10);
    // 이번 영상에서 본 가장 가까운 앞 선의 기하 (영상 시각). points[0] = (앞바퀴 → 선 [m], 차로 축 각도 [rad, 왼쪽 +],
    // 보이는 선 길이 [m]), points[1] = (보이는 선 가운데 x, y [m], base_link), points[2]·[3] = 두 끝점 (x, y, 잘림 1/0).
    // 3차선 노드가 시작선 각도·안 잘린 끝점 + IMU·odom 으로
    // 3차선 방향과 가운데 차로 중심을 정한다
    geom_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
      declare_parameter("geom_topic", std::string("/ar/perception/start_line_geom")), 10);
    ref_x_ = p.ref_x;
    debug_pub_ = create_publisher<std_msgs::msg::String>("~/debug", 10);
    state_sub_ = create_subscription<ar_msgs::msg::MissionState>(
      "/ar/mission_state", 10, [this](ar_msgs::msg::MissionState::ConstSharedPtr m) {
        det_->set_driving(m->run_state == ar_msgs::msg::MissionState::RUN_DRIVING);
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter("odom_topic", std::string("/odom")), 50,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음");   // up 이 이 줄로 구동부 연결을 확인한다 (tools/ar.bash)
        det_->on_odom(stamp_s(m->header.stamp), m->pose.pose.position.x, m->pose.pose.position.y);
      });
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter("camera_info_topic", std::string("/camera/color/camera_info")), 10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {on_info(*m);});
    const std::string sl_topic = declare_parameter("sl_mask_topic", std::string("/ar/lane/sl_mask"));
    sl_sub_ = create_subscription<sensor_msgs::msg::Image>(sl_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_mask(*m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {on_timer();});
    RCLCPP_INFO(get_logger(), "start_line: %s 의 흰 가로선에 기준점(뒷축 앞 %.2f m)이 닿으면 %s",
      sl_topic.c_str(), p.ref_x, out_topic.c_str());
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
    if (m.data.size() < static_cast<size_t>(m.step) * m.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "마스크 데이터 %zu B < step×height", m.data.size());
      return;
    }
    if (!bev_) {return;}   // camera_info 가 아직
    if (!bev_->sample(m.data.data(), static_cast<int>(m.width), static_cast<int>(m.height),
      static_cast<int>(m.step), valid_, on_))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "마스크 %ux%u 가 카메라 %dx%d 와 가로세로비가 다름",
        m.width, m.height, cam_.width, cam_.height);
      return;
    }
    auto bands = bev_->find_bands(valid_, on_, bandp_);
    const auto obl = bev_->find_oblique_bands(valid_, on_, oblp_);
    for (const auto & ob : obl) {   // 가장 가까운 앞 선의 각도 (가로 선도 각도는 여기서)
      if (ob.clipped || ob.x_near - ref_x_ <= 0.0) {continue;}
      geometry_msgs::msg::PolygonStamped g;
      g.header = m.header;
      g.polygon.points.resize(4);
      g.polygon.points[0].x = static_cast<float>(ob.x_near - ref_x_);
      g.polygon.points[0].y = static_cast<float>(ob.angle);
      g.polygon.points[0].z = static_cast<float>(ob.length);
      g.polygon.points[1].x = static_cast<float>(ob.cx);
      g.polygon.points[1].y = static_cast<float>(ob.cy);
      // 끝점 (x, y, 잘림 1/0)
      g.polygon.points[2].x = static_cast<float>(ob.e1x);
      g.polygon.points[2].y = static_cast<float>(ob.e1y);
      g.polygon.points[2].z = ob.e1_clip ? 1.0f : 0.0f;
      g.polygon.points[3].x = static_cast<float>(ob.e2x);
      g.polygon.points[3].y = static_cast<float>(ob.e2y);
      g.polygon.points[3].z = ob.e2_clip ? 1.0f : 0.0f;
      geom_pub_->publish(g);
      break;
    }
    if (oblique_) {
      for (const auto & ob : obl) {
        bool dup = false;   // 가로 띠로 이미 잡힌 선
        for (const auto & b : bands) {dup = dup || std::abs(b.x_near - ob.x_near) < 0.05;}
        if (!dup) {bands.push_back(ob);}
      }
    }
    det_->on_bands(stamp_s(m.header.stamp), bands);
  }

  void on_timer()
  {
    double ahead;
    if (det_->nearest_ahead(ahead)) {
      std_msgs::msg::Float32 a;
      a.data = static_cast<float>(ahead);
      ahead_pub_->publish(a);
    }
    LineEvent ev;
    while (det_->step(ev)) {
      std_msgs::msg::Bool b;
      b.data = true;
      line_pub_->publish(b);
      RCLCPP_INFO(get_logger(), "[start_line] 흰 선 통과: pos=%.3f (본 횟수 %d, 알림 지연 %.3f m), s_odom=%.3f",
        ev.pos, ev.hits, ev.lag, det_->s());
    }
    if (++tick_ % 10 != 0) {return;}   // 디버그는 5 Hz
    const double t = now().seconds();
    if (last_mask_rx_ > 0.0 && t - last_mask_rx_ > mask_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "[start_line] sl 마스크가 %.1f s 넘게 안 옴. ar_lane_perception 엔진에 sl_prob 출력이 있는지 확인", mask_timeout_);
    }
    char buf[96];
    std::snprintf(buf, sizeof(buf), "s=%.3f lines=%zu", det_->s(), det_->tracker().clusters().size());
    std::string dbg = buf;
    for (const auto & c : det_->tracker().clusters()) {
      std::snprintf(buf, sizeof(buf), " %.2f/%d", c.pos - det_->s(), c.hits);   // 뒷축 → 선 [m]/횟수
      dbg += buf;
    }
    std_msgs::msg::String s;
    s.data = dbg;
    debug_pub_->publish(s);
  }

  std::string intr_source_;
  std::unique_ptr<StartLineDetector> det_;
  CameraModel cam_;
  BevParams bevp_;
  BandParams bandp_;
  bool oblique_ = true;
  ar_ground_vision::ObliqueParams oblp_;
  std::unique_ptr<BevMask> bev_;
  std::vector<uint8_t> valid_, on_;
  double mask_timeout_ = 1.0, last_mask_rx_ = 0.0;
  unsigned tick_ = 0;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr line_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ahead_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr geom_pub_;
  double ref_x_ = 0.2;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sl_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_start_line

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ar_start_line::StartLineNode>());
  rclcpp::shutdown();
  return 0;
}
