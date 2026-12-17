// static_obstacle 노드 (미션 7 정적 장애물 회피).
// 판단은 라이브러리 (obstacle_lanes: 장애물 덩어리·차선 중심 직선, lane_tracker: 차선 추적, pass_planner: 통과점 경로,
// imu_odom: 자이로 요 포즈), 조향은 ar_path_tracker, 그림은 draw_scene. 여기서는 토픽·파라미터만 잇는다.
//
// 구독  points_topic  sensor_msgs/PointCloud2 base_link (ar_lidar lidar_points, float32 x y)
//       path_topic    ar_msgs/LanePath (ar_lane_planner, 내 차선 중심)
//       odom_topic    nav_msgs/Odometry (이동 거리)
//       imu_topic     sensor_msgs/Imu (요: 자이로 적분. odom 요는 회전량이 ±16% 틀린다)
//       /ar/mission_state  ar_msgs/MissionState — 미션 7 + RUN_DRIVING 이면 켜짐 (standalone 이면 안 씀)
//       enable_topic  std_msgs/Bool — standalone 일 때만: 시험용 미션 켜기/끄기
//       ll_topic      sensor_msgs/Image mono8 (ar_lane_perception LL 마스크: 차선 선) — 차선 추적 평행선 맞춤
//       image_topic   sensor_msgs/Image (디버그 배경, 빈 문자열이면 끔)
//       bev_topic     ar_msgs/BevGrid (LL 마스크 → 바닥 변환·디버그 배경, transient local)
// 발행  cmd_topic          ackermann_msgs/AckermannDrive — 켜져 있을 때만 (ar_cmd_switch 입력, /ar/cmd/three_lane)
//       status_topic       std_msgs/String  차선별 빈 거리·장애물·경로 요약 (라이다 스캔마다)
//       debug_image_topic  sensor_msgs/Image bgr8  위에서 본 차선·장애물 상자·경로 (최대 debug_hz)
//       /ar/static_obstacle/viz_geom  std_msgs/String (JSON)  분석용: 고른 경로·견준 후보·상자·표지판 쌓임·차 위치.
//                          듣는 쪽(bag 녹화)이 있을 때만 만든다. tools/three_lane_map_viz.py 가 이것으로 그린다
//
// 켜질 때(꺼짐 → 켜짐) 지금 차선 = start_lane 으로 추적을 다시 시작하고, 첫 추적 프레임에서 Frenet 좌표를
// 그때 차 위치·차선 방향으로 고정한다 (상자·경로는 그 좌표에 쌓인다).
// 켜져 있는데 오도메트리나 차선 추적이 아직 없으면 정지 명령을 낸다 (차선 주행으로 넘어가 장애물에 박지 않게).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <sstream>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <ar_msgs/msg/bev_grid.hpp>
#include <ar_msgs/msg/detection_array.hpp>
#include <ar_msgs/msg/lane_path.hpp>
#include <ar_msgs/msg/mission_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <deque>
#include <opencv2/imgproc.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "ar_path_tracker/path_tracker.hpp"
#include "ar_path_tracker/ros_params.hpp"
#include "ar_static_obstacle/debug_view.hpp"
#include "ar_static_obstacle/imu_odom.hpp"
#include "ar_static_obstacle/island_anchor.hpp"
#include "ar_static_obstacle/lane_tracker.hpp"
#include "ar_static_obstacle/obstacle_lanes.hpp"
#include "ar_static_obstacle/pass_planner.hpp"

using namespace ar_static_obstacle;   // NOLINT: 이 노드는 이 패키지 로직만 잇는다

namespace
{
constexpr double kBodyRear = 0.065;     // 뒷바퀴 축 → 차 뒤끝 [m] (실측). 주차·라바콘·motion_calib 은 0.06 (#28, 어느 쪽이 맞는지 다시 재야 함)
constexpr double kBehind = 0.2;         // 차 옆을 지나는 장애물도 상자로 키우도록 뒷바퀴 축 뒤 이만큼까지 점을 본다 [m]
constexpr int kLlStride = 4;            // LL 마스크를 이 픽셀 간격으로 본다
constexpr size_t kLlMaxPts = 80;        // 한 프레임 LL 점 상한 (DA 경로 점 ~20 개와 비슷한 무게로)
constexpr double kLlMaxAge = 0.3;       // 이보다 오래된 LL 마스크는 안 쓴다 [s]
constexpr double kUnsureSpeed = 0.5;    // 차선이 아직 불확실할 때 속도 배율
// 켜진 뒤 차선 추적이 처음 확실해질 때까지(Frenet 축을 정하기 전) 지금 차선 중심을 따라 이 속도로 간다 [m/s].
// 서 있으면 같은 화면만 봐서 틀린 방향도 확실해진다(실차 so_1114_200529: 0.2 초 만에 σ 1.8° 로 +40° 를 믿었다).
// 조금 움직이며 여러 장을 보고 정한다
constexpr double kSettleSpeed = 0.2;
// 그동안은 장애물을 보지 않으므로, 이만큼 가도 확실해지지 않으면 멈춘다 [m] (출발 시 장애물이 ~1 m 앞. 재생에서는 0.09 m 에 확실해졌다)
constexpr double kSettleMaxDist = 0.4;
// 축을 정한 뒤에는 차선 방향을 축 ± 이만큼 안에서만 찾는다 (3차선 구간은 직선). 재생에서 축 오차 최대 9° (so_1114_204226)
constexpr double kAxisSpan = 15.0 * M_PI / 180.0;
constexpr double kSettleCell = 0.02;    // settle 때 LL 점을 바닥 이 크기 칸마다 하나로 [m] (픽셀 수 대신 바닥 길이로 센다)
// 갈림길 (3차선 끝 섬)
constexpr int kSignFrames = 20;         // 한쪽 표지판이 이만큼 프레임 먼저 보이면 그 방향으로 확정 (인지 약 20 Hz → 약 1 초. 11-14 실차: 40 은 섬을 지난 뒤에야 찼다)
// 표지판 검출 상자 가운데 → 방향: 카메라 초점거리 ÷ 영상 폭 (camera_info 1280x720 fx 902.1. 검출은 640 폭 좌표라 비율로 쓴다)
constexpr double kCamFxPerWidth = 902.1 / 1280.0;
constexpr double kSignMinScore = 0.3;   // 이 점수 이상 검출만 센다 (인지 노드는 0.05 까지 낸다. 표지판 입력은 기본 ar_fork_sign 의 /ar/perception/fork_signs). 11-14 실차:
                                        // 0.5 는 B 가 0.3~0.5 로 계속 보여도 못 찼고(so_1114_164427), 0 은 출발 직후 약한 검출로
                                        // 0.1 m 만에 확정되거나 반대쪽(A)으로 확정됐다(so_1114_165520)

std::string lane_name(int k, int count)
{
  if (count == 3 && k >= 0 && k < 3) {
    static const char * names[] = {"L", "C", "R"};
    return names[k];
  }
  return std::to_string(k);
}

// 판단 근거 한 줄: "lane=C | free L 2.00 C 0.95 R 2.00 | obs C@0.95 L,C@1.40"
std::string summarize(const LaneScene & s, int current_lane, int count)
{
  std::string out = "lane=" + lane_name(current_lane, count) + " | free";
  char buf[32];
  for (int k = 0; k < count && k < static_cast<int>(s.free_dist.size()); ++k) {
    std::snprintf(buf, sizeof(buf), " %s %.2f", lane_name(k, count).c_str(), s.free_dist[static_cast<size_t>(k)]);
    out += buf;
  }
  out += " | obs";
  for (const auto & o : s.obstacles) {
    std::string lanes;
    for (int k : o.lanes) {
      lanes += (lanes.empty() ? "" : ",") + lane_name(k, count);
    }
    std::snprintf(buf, sizeof(buf), " %s@%.2f", lanes.empty() ? "-" : lanes.c_str(), o.x_min);
    out += buf;
  }
  return out;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

ar_path_tracker::Pose2D to_pt(const Pose2 & p) {return {p.x, p.y, p.yaw};}

Point2 world_to_base(const Pose2 & p, const Point2 & w)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw), dx = w.x - p.x, dy = w.y - p.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

Point2 base_to_world(const Pose2 & p, const Point2 & b)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  return {p.x + c * b.x - s * b.y, p.y + s * b.x + c * b.y};
}
}  // namespace

class StaticObstacleNode : public rclcpp::Node
{
public:
  StaticObstacleNode()
  : Node("static_obstacle"), tracker_({}), planner_({})
  {
    auto d = [this](const char * n) {return declare_parameter<double>(n);};
    auto i = [this](const char * n) {return static_cast<int>(declare_parameter<int>(n));};
    cfg_.x_max = d("x_max");
    cfg_.edge_margin = d("edge_margin");
    cfg_.cluster_dist = d("cluster_dist");
    cfg_.min_pts = i("min_pts");
    cfg_.lane_width = d("lane_width");
    cfg_.ego_half_width = d("ego_half_width");
    cfg_.side_clearance = d("side_clearance");
    cfg_.lane_count = i("lane_count");
    cfg_.free_x_min = d("free_x_min");
    start_lane_ = i("start_lane");
    path_conf_min_ = d("path_conf_min");
    fit_.x_min = d("fit_x_min");
    fit_.x_max = d("fit_x_max");
    fit_.x_max_settle = d("fit_x_max_settle");
    fit_.obstacle_gap = d("fit_obstacle_gap");
    tcfg_.lane_width = cfg_.lane_width;
    tcfg_.lane_count = cfg_.lane_count;
    tcfg_.x_ref = d("track_x_ref");
    bumper_x_ = d("bumper_x");
    pcfg_.hard_margin = d("hard_margin");
    pcfg_.soft_margin = d("soft_margin");
    pcfg_.kappa_max = d("kappa_max");
    island_map_ = d("island_s");
    end_s_ = d("end_s");
    progress_gain_ = d("progress_gain");
    sync_planner_config();
    view_.res = d("debug_res");
    view_.scale = i("debug_scale");
    debug_period_ = 1.0 / std::max(d("debug_hz"), 0.1);
    tracker_.set_config(tcfg_);
    tracker_.reset(start_lane_);
    trk_cfg_ = ar_path_tracker::declare_tracker_config(*this);
    follow_.set_config(trk_cfg_);

    auto s = [this](const char * n) {return declare_parameter<std::string>(n);};
    pub_cmd_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(s("cmd_topic"), 10);
    pub_done_ = create_publisher<std_msgs::msg::Bool>(s("done_topic"), 10);
    sub_det_ = create_subscription<ar_msgs::msg::DetectionArray>(s("detections_topic"), 10,
      [this](ar_msgs::msg::DetectionArray::ConstSharedPtr m) {on_detections(*m);});
    fork_left_sign_ = s("fork_left_sign");
    pub_status_ = create_publisher<std_msgs::msg::String>(s("status_topic"), 10);
    pub_debug_ = create_publisher<sensor_msgs::msg::Image>(s("debug_image_topic"), 1);
    pub_geom_ = create_publisher<std_msgs::msg::String>("/ar/static_obstacle/viz_geom", 50);
    sub_points_ = create_subscription<sensor_msgs::msg::PointCloud2>(s("points_topic"), 10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {on_points(*m);});
    sub_path_ = create_subscription<ar_msgs::msg::LanePath>(s("path_topic"), 10,
      [this](ar_msgs::msg::LanePath::ConstSharedPtr m) {on_path(*m);});
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(s("odom_topic"), rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음"); on_odom(*m);});
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(s("imu_topic"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        imu_odom_.on_imu(stamp_or_now(m->header.stamp), m->angular_velocity.z, std::abs(v_now_) < 0.01);
      });
    const auto enable_topic = s("enable_topic");
    const int mission_id = i("mission_id");
    standalone_ = declare_parameter<bool>("standalone");
    if (standalone_) {
      sub_enable_ = create_subscription<std_msgs::msg::Bool>(enable_topic, 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {on_enable(m->data);});
    } else {
      sub_state_ = create_subscription<ar_msgs::msg::MissionState>("/ar/mission_state", 10,
        [this, mission_id](ar_msgs::msg::MissionState::ConstSharedPtr m) {
          // 미리 진입(선에 닿기 전)이면 s_in_mission 이 음수: 그만큼 시작선 앞에서 켜진 것
          on_enable(m->mission_id == mission_id && m->run_state == ar_msgs::msg::MissionState::RUN_DRIVING,
            std::max(0.0, -static_cast<double>(m->s_in_mission)));
        });
    }
    // 시작선 기하 (ar_start_line): 선 앞에서 잰 각도 + 영상 시각 IMU 방향 → 3차선 방향 (추적 시작 때 축으로)
    line_axis_d_min_ = declare_parameter("line_axis_d_min", 0.25);
    line_axis_d_max_ = declare_parameter("line_axis_d_max", 0.65);
    line_axis_max_age_ = declare_parameter("line_axis_max_age", 4.0);
    line_axis_spread_ = declare_parameter("line_axis_max_spread_deg", 8.0) * M_PI / 180.0;
    line_axis_span_ = declare_parameter("line_axis_span_deg", 6.0) * M_PI / 180.0;
    line_center_min_len_ = declare_parameter("line_center_min_len", 0.40);
    entrance_width_ = declare_parameter("entrance_line_width", 0.50);   // 3차선 시작선(입구 차로) 길이 [m] (도면 16.7칸 × 3 cm)
    sign_frames_ = static_cast<int>(declare_parameter("fork_sign_frames", static_cast<int64_t>(kSignFrames)));
    entry_taper_ = declare_parameter("entry_taper", true);
    entry_half_ = declare_parameter("entry_half", 0.28);
    steer_limit_before_ = declare_parameter("steer_limit_before_island", 0.7);
    steer_limit_ratio_ = declare_parameter("steer_limit_ratio", 0.0);
    island_from_sign_ = declare_parameter("island_from_sign", true);
    pcfg_.edge_clearance = declare_parameter("edge_clearance", 0.0);
    pcfg_.entry_clearance = declare_parameter("entry_clearance", 0.0);
    pcfg_.island_clearance = declare_parameter("island_clearance", 0.0);
    pcfg_.island_tip_len = declare_parameter("island_tip_len", 0.0);
    pcfg_.island_tip_steps = static_cast<int>(declare_parameter("island_tip_steps", static_cast<int64_t>(4)));
    pcfg_.obstacle_min_len = declare_parameter("obstacle_min_len", pcfg_.obstacle_min_len);
    pcfg_.obstacle_len_seen = declare_parameter("obstacle_len_seen", pcfg_.obstacle_len_seen);
    pcfg_.obstacle_min_wid = declare_parameter("obstacle_min_wid", pcfg_.obstacle_min_wid);
    pcfg_.fork_lane_weight = declare_parameter("fork_lane_weight", pcfg_.fork_lane_weight);
    pcfg_.island_always = declare_parameter("island_always", pcfg_.island_always);
    taper_s0_ = declare_parameter("entry_taper_s0", 0.07);
    taper_s1_ = declare_parameter("entry_taper_s1", 0.57);
    sync_planner_config();
    sub_geom_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
      declare_parameter("line_geom_topic", std::string("/ar/perception/start_line_geom")), 10,
      [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr m) {on_line_geom(*m);});
    const auto image_topic = s("image_topic");
    const auto bev_topic = s("bev_topic");
    sub_ll_ = create_subscription<sensor_msgs::msg::Image>(s("ll_topic"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m) {ll_ = m;});
    sub_bev_ = create_subscription<ar_msgs::msg::BevGrid>(bev_topic, rclcpp::QoS(1).transient_local(),
      [this](ar_msgs::msg::BevGrid::ConstSharedPtr m) {bev_ = m;});
    if (!image_topic.empty()) {
      sub_image_ = create_subscription<sensor_msgs::msg::Image>(image_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) {image_ = m;});
    }
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {return on_params(ps);});
    const std::string how = standalone_ ? "단독 시험: " + enable_topic + " 에 true 로 켠다" :
      "/ar/mission_state 미션 " + std::to_string(mission_id) + " 주행 중에 켜진다";
    RCLCPP_INFO(get_logger(), "static_obstacle 시작: 차선 %d개 폭 %.2fm, 시작 차선 %s, kappa_max %.2f, 꺼진 상태 (%s)",
      cfg_.lane_count, cfg_.lane_width, lane_name(start_lane_, cfg_.lane_count).c_str(), pcfg_.kappa_max, how.c_str());
  }

private:
  double now_s() {return this->now().seconds();}

  double stamp_or_now(const builtin_interfaces::msg::Time & st)
  {
    const double t = st.sec + st.nanosec * 1e-9;
    return t > 0.0 ? t : now_s();
  }

  void sync_planner_config()
  {
    pcfg_.lane_width = cfg_.lane_width;
    pcfg_.lane_count = cfg_.lane_count;
    pcfg_.half_width = cfg_.ego_half_width;
    pcfg_.body_front = bumper_x_;
    pcfg_.body_rear = kBodyRear;
    pcfg_.merge_dist = cfg_.cluster_dist;
    pcfg_.horizon = cfg_.x_max;
    // 섬 시작: 도면 거리(시작선 → 섬, 앞범퍼를 시작선에 놓고 켠다)를 계획 좌표 원점(켜진 순간 뒷바퀴 축) 기준으로.
    // 계획 좌표의 s 는 실제보다 progress_gain 배 길게 나오므로 도면 거리에 곱한다
    // island_shift_: 표지판으로 다시 잡은 만큼 (island_anchor). 섬 도착·끝·조향 제한 거리도 같이 옮긴다
    pcfg_.island_s = island_map_ > 0.0 ? island_ref() + island_shift_ : 0.0;
    // 3차선 입구 넓어짐 (도면): 시작선의 계획 s = 앞바퀴(뒷축 + 0.20) 가 선까지 남긴 거리만큼 앞
    // 11-19: 시작선을 못 보고 켜졌으면(거리 진입) 입구 사선이 열리는 곳을 line_axis_d_min 만큼 뒤로 본다. 시작선 기하는 선 앞
    //   그 거리부터 잰다: 하나도 못 쟀다는 것은 선이 아직 그만큼은 앞에 있을 수 있다는 뜻. 저녁 bag 의 거리 진입 7개에서 실제 선은
    //   앞바퀴 0.34 m 앞 ~ 0.20 m 뒤에 있었고, 선이 앞에 있던 주행은 사선을 일찍 넘었다 (실제 184600: 8.2 cm).
    //   시뮬 897 회: 0 m 통과 76.3 % (입구 사선 넘음 38) / 0.15 m 80.3 % (2) / 0.25 m 79.2 % / 0.5 m 76.9 % (첫 장애물 접촉이 는다)
    pcfg_.entry_s = entry_taper_ ? line_ahead_ * progress_gain_ + 0.20 + (line_unseen_ ? line_axis_d_min_ : 0.0) : -1.0;
    pcfg_.entry_half = entry_half_;
    pcfg_.taper_s0 = taper_s0_;
    pcfg_.taper_s1 = taper_s1_;
    planner_.set_config(pcfg_);
  }

  // 도면 거리로 놓은 섬 시작 (계획 좌표 s, 뒷바퀴 축 기준). 표지판 보정 전 값
  double island_ref() const {return (island_map_ + line_ahead_) * progress_gain_ + bumper_x_;}

  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    const double t_od = stamp_or_now(m.header.stamp);
    if (enabled_ && last_odom_t_ > 0.0) {
      wheel_dist_ += std::abs(m.twist.twist.linear.x) * std::clamp(t_od - last_odom_t_, 0.0, 0.2);   // 바퀴 속도 적분
    }
    last_odom_t_ = t_od;
    v_now_ = m.twist.twist.linear.x;
    const Pose2 raw{m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)};
    if (have_raw_) {
      const double ds = std::hypot(raw.x - raw_odom_.x, raw.y - raw_odom_.y);
      if (ds < 0.5) {path_len_ += ds;}   // 시작선 각도 측정을 '그 선' 것만 고르려고 늘 센다
    }
    have_raw_ = true;
    raw_odom_ = raw;
    const bool was = imu_odom_.active();
    pose_ = imu_odom_.on_odom(stamp_or_now(m.header.stamp), raw, v_now_);
    if (pose_) {
      pose_hist_.push_back({t_od, *pose_});
      while (!pose_hist_.empty() && pose_hist_.front().first < t_od - 3.0) {pose_hist_.pop_front();}
    }
    drive_step(now_s());
    if (imu_odom_.active() != was) {
      if (imu_odom_.active()) {
        RCLCPP_INFO(get_logger(), "IMU 요 사용 (바이어스 %+.4f rad/s)", imu_odom_.bias());
      } else {
        RCLCPP_WARN(get_logger(), "IMU 끊김: odom 요로 이어 간다");
      }
    }
  }

  void on_enable(bool on, double line_ahead = 0.0)
  {
    if (on && !enabled_) {
      // 미리 진입(앞바퀴가 시작선 앞 line_ahead [m] 에서 켜짐): 선까지는 차선 경로만 따라가고(3차선 속도),
      // 차로 추적·경로 계산은 앞바퀴가 선을 지난 뒤 시작한다. 선 앞(3차로가 펼쳐지기 전)에서 추적을 시작하면
      // 차로를 한 칸 틀리게 잡았다 (11-15 19:49: 가운데를 왼쪽으로 보고, 오른쪽 차로에서 더 오른쪽으로 비켜 트랙 밖)
      wheel_dist_ = 0.0;
      follow_.clear();
      follow_.reset_motion();
      last_drive_t_ = 0.0;
      line_unseen_ = !(line_ahead > 0.01);   // 미션 매니저가 시작선을 못 보고 거리로 켰다
      if (line_ahead > 0.01) {
        wait_line_ = true;
        wait_dist_ = line_ahead;
        line_pos_ = path_len_ + line_ahead;   // 시작선 위치 (odom 경로 길이)
        RCLCPP_INFO(get_logger(), "켜짐: 시작선 %.2f m 앞. 시작선 각도가 모이면 바로, 아니면 선에서 차로 추적 시작", line_ahead);
      } else {
        wait_line_ = false;
        line_pos_ = path_len_;
        start_tracking(0.0);
      }
    } else if (!on && enabled_) {
      wait_line_ = false;
      RCLCPP_INFO(get_logger(), "꺼짐: 명령을 멈춘다 (ar_cmd_switch 가 다음 입력으로 넘어간다)");
    }
    enabled_ = on;
  }

  // 영상 시각의 차 자세 (기록 보간). 없으면 false
  bool pose_at(double t, Pose2 & out) const
  {
    if (pose_hist_.size() < 2 || t < pose_hist_.front().first || t > pose_hist_.back().first + 0.1) {return false;}
    for (size_t k = 1; k < pose_hist_.size(); ++k) {
      if (pose_hist_[k].first >= t) {
        const Pose2 & a = pose_hist_[k - 1].second;
        const Pose2 & b = pose_hist_[k].second;
        const double ta = pose_hist_[k - 1].first, tb = pose_hist_[k].first;
        const double f = tb > ta ? (t - ta) / (tb - ta) : 1.0;
        out.x = a.x + f * (b.x - a.x);
        out.y = a.y + f * (b.y - a.y);
        out.yaw = a.yaw + f * std::atan2(std::sin(b.yaw - a.yaw), std::cos(b.yaw - a.yaw));
        return true;
      }
    }
    out = pose_hist_.back().second;
    return true;
  }

  // 시작선 기하: [0] = (앞바퀴 → 선, 차로 축 각도, 보이는 길이), [1] = (보이는 선 가운데 x, y) (base_link)
  void on_line_geom(const geometry_msgs::msg::PolygonStamped & m)
  {
    if (m.polygon.points.size() < 2) {return;}
    const double t = stamp_or_now(m.header.stamp);
    Pose2 p;
    if (!pose_at(t, p)) {return;}
    const auto & a = m.polygon.points[0];
    double cx = m.polygon.points[1].x, cy = m.polygon.points[1].y;
    bool ok = a.z >= line_center_min_len_;   // 다 보였으면 보이는 가운데 그대로
    if (m.polygon.points.size() >= 4) {
      const auto & e1 = m.polygon.points[2];
      const auto & e2 = m.polygon.points[3];
      const bool c1 = e1.z > 0.5f, c2 = e2.z > 0.5f;
      const double L = std::hypot(e2.x - e1.x, e2.y - e1.y);
      if (L > 0.05 && c1 != c2) {   // 한쪽만 잘림: 안 잘린 끝에서 선을 따라 입구 폭 절반 들어간 곳이 가운데
        const auto & f = c1 ? e2 : e1;
        const auto & o = c1 ? e1 : e2;
        cx = f.x + 0.5 * entrance_width_ * (o.x - f.x) / L;
        cy = f.y + 0.5 * entrance_width_ * (o.y - f.y) / L;
        ok = true;
      } else if (!c1 && !c2) {
        ok = true;
      }
    }
    const double cs = std::cos(p.yaw), sn = std::sin(p.yaw);
    line_axes_.push_back({t, a.x, p.yaw + a.y, path_len_ + a.x,
      p.x + cs * cx - sn * cy, p.y + sn * cx + cs * cy, ok ? 1.0 : 0.0});
    while (!line_axes_.empty() && line_axes_.front().t < t - line_axis_max_age_) {line_axes_.pop_front();}
  }

  // 시작선 가운데 (월드) 평균: 선이 거의 다 보인 장면(길이 ≥ line_center_min_len)만. 3차선 가운데 차로 중심이 지나는 점
  std::optional<Point2> line_center(double now) const
  {
    double sx = 0.0, sy = 0.0;
    int n = 0;
    for (const auto & a : line_axes_) {
      if (now - a.t > line_axis_max_age_ || a.d < line_axis_d_min_ || a.d > line_axis_d_max_) {continue;}
      if (std::abs(a.pos - line_pos_) > 0.15 || a.len < 0.5) {continue;}   // len = 가운데를 믿을 수 있는 장면 (1/0)
      sx += a.wx;
      sy += a.wy;
      ++n;
    }
    if (n < 2) {return std::nullopt;}
    return Point2{sx / n, sy / n};
  }

  // 선 앞 [d_min, d_max] 에서 잰 3차선 방향 (월드 요) 평균. 2개 이상이고 흩어짐이 문턱 안이면 값
  std::optional<double> line_axis(double now) const
  {
    double sx = 0.0, sy = 0.0;
    std::vector<double> th;
    for (const auto & a : line_axes_) {
      if (now - a.t > line_axis_max_age_ || a.d < line_axis_d_min_ || a.d > line_axis_d_max_) {continue;}
      if (std::abs(a.pos - line_pos_) > 0.15) {continue;}   // 이번 3차선 시작선에서 잰 것만 (횡단보도 선 등 제외)
      sx += std::cos(a.th);
      sy += std::sin(a.th);
      th.push_back(a.th);
    }
    if (th.size() < 2) {return std::nullopt;}
    const double mean = std::atan2(sy, sx);
    double spread = 0.0;
    for (double v : th) {spread = std::max(spread, std::abs(std::atan2(std::sin(v - mean), std::cos(v - mean))));}
    if (spread > line_axis_spread_) {return std::nullopt;}
    return mean;
  }

  // 차로 추적·Frenet·경로 계산을 처음부터. ahead = 앞바퀴 → 시작선 [m] (선 앞에서 일찍 시작하면 > 0:
  // 섬·끝 거리를 그만큼 뒤로 미루고, 선을 지날 때까지 차로 번호를 고정한다)
  void start_tracking(double ahead)
  {
    {
      line_ahead_ = std::max(0.0, ahead);
      island_shift_ = 0.0;
      anchor_.reset();
      IslandAnchorConfig ac;
      ac.lane_width = cfg_.lane_width;
      ac.track_tol = cfg_.cluster_dist;
      anchor_.set_config(ac);
      anchor_cam_x_ = ac.cam_x;
      sync_planner_config();
      tracker_.reset(start_lane_);
      // 차로 번호를 미션 끝까지 시작 차로(가운데)로 고정한다 (11-15 21:17: 선을 지나 고정을 풀자 C → L → C 로 흔들리고
      // 첫 장애물을 비켜 오른쪽 차로로 간 뒤에도 '가운데'로 봐 둘째 장애물을 오른쪽 도로 밖으로 비켰다).
      // 경로는 월드에 고정된 차로 위치로 짜므로 번호는 경로에 안 쓰이고, 실제로 옆 차로로 가면 그 측정은 반 칸 넘게
      // 어긋나 버려진다 (차로 위치가 한 칸 밀리지 않고 바퀴·IMU 로 이어 간다)
      tracker_.set_lane_lock(true);
      frame_.reset();
      origin_.reset();
      plan_.reset();
      last_drive_t_ = 0.0;
      planner_.reset();
      follow_.clear();
      follow_.reset_motion();
      sign_left_n_ = sign_right_n_ = 0;
      fork_src_.clear();
      done_sent_ = false;
      fork_reach_t_ = -1.0;
      wheel_dist_ = 0.0;
      raw_start_ = raw_odom_;
      pose_start_ = pose_;
      seed_axis_ = line_axis(now_s());
      // 시작선 가운데 = 가운데 차로 중심 (입구 차로가 3차선 가운데 차로와 이어진다). 방향과 함께 차로 위치를 바로 정한다
      const auto center = seed_axis_ ? line_center(now_s()) : std::nullopt;
      if (center && pose_) {
        tracker_.init_center_world(center->x, center->y, *seed_axis_);
        const double off = -std::sin(*seed_axis_) * (center->x - pose_->x) + std::cos(*seed_axis_) * (center->y - pose_->y);
        RCLCPP_INFO(get_logger(), "가운데 차로 중심 = 시작선 가운데 (차에서 옆으로 %+.2f m, 왼쪽 +)", off);
      } else if (seed_axis_) {
        RCLCPP_INFO(get_logger(), "시작선 가운데 없음 (양 끝이 다 잘린 장면뿐): 차로 옆 위치는 카메라 차선으로");
      }
      if (line_ahead_ > 0.0) {
        RCLCPP_INFO(get_logger(), "시작선 %.2f m 앞에서 추적 시작: 차로 %s 고정 (미션 끝까지)", line_ahead_,
          lane_name(start_lane_, cfg_.lane_count).c_str());
      }
      if (seed_axis_) {
        tracker_.set_heading_limit(*seed_axis_, line_axis_span_);
        RCLCPP_INFO(get_logger(), "추적 시작: 시작 차선 %s, 3차선 방향 %.1f° (시작선 각도 + IMU, 지금 차와 %+.1f°). "
          "축을 바로 정하고 차로 방향은 ±%.0f° 안에서만", lane_name(start_lane_, cfg_.lane_count).c_str(),
          *seed_axis_ * 180.0 / M_PI,
          pose_ ? std::atan2(std::sin(*seed_axis_ - pose_->yaw), std::cos(*seed_axis_ - pose_->yaw)) * 180.0 / M_PI : 0.0,
          line_axis_span_ * 180.0 / M_PI);
      } else {
        RCLCPP_INFO(get_logger(), "추적 시작: 시작 차선 %s (시작선 각도 없음: Frenet 축은 추적이 확실해질 때)",
          lane_name(start_lane_, cfg_.lane_count).c_str());
      }
    }
  }

  // 시작선까지: 차선 경로(ar_lane_planner)를 그대로 따라간다 (3차선 속도). 선에 닿으면 추적 시작
  void wait_line_step(double t)
  {
    const double dt = last_drive_t_ > 0.0 ? std::clamp(t - last_drive_t_, 0.0, 0.5) : 0.0;
    last_drive_t_ = t;
    if (wheel_dist_ >= wait_dist_) {
      RCLCPP_INFO(get_logger(), "시작선 도착 (켜진 뒤 %.2f m): 차로 추적 시작 (시작선 각도가 덜 모임)", wheel_dist_);
      wait_line_ = false;
      start_tracking(0.0);
      return;
    }
    if (line_axis(t)) {   // 시작선 각도가 모였다: 선 앞에서 바로 추적·경로 시작
      wait_line_ = false;
      start_tracking(line_pos_ - path_len_);
      return;
    }
    if (wait_path_new_ && path_ok_) {   // 새 차선 경로를 지금 자세로 월드에 고정
      std::vector<ar_path_tracker::Point2> wp;
      for (const auto & q : path_) {
        const Point2 w = base_to_world(*pose_, q);
        wp.push_back({w.x, w.y});
      }
      follow_.set_world_path(wp, t, {false, false, 0.0});
      wait_path_new_ = false;
    }
    out_ = follow_.step(t, to_pt(*pose_), dt);
    ackermann_msgs::msg::AckermannDrive cmd;
    cmd.speed = static_cast<float>(out_.speed);
    cmd.steering_angle = static_cast<float>(out_.steering_angle);
    pub_cmd_->publish(cmd);
  }

  void on_path(const ar_msgs::msg::LanePath & m)
  {
    const bool ok = m.source != ar_msgs::msg::LanePath::SOURCE_NONE && m.conf >= path_conf_min_ &&
      m.x.size() >= 2 && m.x.size() == m.y.size();
    if (!ok) {
      if (path_ok_) {
        RCLCPP_WARN(get_logger(), "차선 경로 끊김 (source %d, conf %.2f): 오도메트리로 이어 간다", m.source, m.conf);
      }
      path_ok_ = false;
      return;
    }
    path_.clear();
    for (size_t k = 0; k < m.x.size(); ++k) {
      path_.push_back({m.x[k], m.y[k]});
    }
    path_ok_ = true;
    path_new_ = true;
    wait_path_new_ = true;
  }

  std::vector<Point2> read_points(const sensor_msgs::msg::PointCloud2 & m)
  {
    int ox = -1, oy = -1;
    for (const auto & f : m.fields) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {continue;}
      if (f.name == "x") {ox = static_cast<int>(f.offset);}
      else if (f.name == "y") {oy = static_cast<int>(f.offset);}
    }
    std::vector<Point2> pts;
    if (ox < 0 || oy < 0 || m.is_bigendian) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "PointCloud2 에 float32 x, y 필드가 없다");
      return pts;
    }
    const size_t n = static_cast<size_t>(m.width) * m.height;
    pts.reserve(n);
    for (size_t k = 0; k < n; ++k) {
      const uint8_t * b = m.data.data() + k * m.point_step;
      float x, y;
      std::memcpy(&x, b + ox, 4);
      std::memcpy(&y, b + oy, 4);
      pts.push_back({x, y});
    }
    return pts;
  }

  // 카메라가 바닥을 못 보는 곳: 라이다 장애물 앞면 fit_obstacle_gap 앞부터 그 뒤 (차체 흰 부분이 LL·DA 로 잡힌다)
  static bool shadowed(const Point2 & p, const std::vector<Obstacle> & obs, double gap)
  {
    for (const auto & o : obs) {
      if (p.x > o.x_min - gap && p.y > o.y_min - gap && p.y < o.y_max + gap) {return true;}
    }
    return false;
  }

  // 차선 추적 평행선 맞춤에 줄 카메라 점 (base_link): 새로 온 DA 경로 점·LL 마스크 점 중 [fit_x_min, fit_x_max], 장애물 그늘 밖.
  // settle(켜진 뒤 Frenet 축을 정하기 전): LL 은 fit_x_max_settle 까지, 장애물 그늘을 빼지 않고, 모든 픽셀을 바닥 kSettleCell 칸마다 하나로.
  //   3차선 입구에서는 차 바로 앞 굵은 노란 선(굽은 구간)이 픽셀 수로 진짜 점선을 이겨 축이 +18~+40° 틀렸다
  //   (실차 so_1114_200529·204059·204226). 먼 점선은 상자 사이·뒤로 보이고, 바닥 길이만큼 세면 세 bag 모두 진짜 방향(−8°, −27°, −26°)
  LanePoints lane_points(const std::vector<Obstacle> & obs, double t, bool settle)
  {
    LanePoints lp;
    if (path_new_) {
      path_new_ = false;
      for (const auto & p : path_) {
        if (p.x >= fit_.x_min && p.x <= fit_.x_max && !shadowed(p, obs, fit_.obstacle_gap)) {lp.centers.push_back(p);}
      }
    }
    if (!ll_ || !bev_ || ll_->encoding != "mono8") {
      return lp;
    }
    const double st = stamp_or_now(ll_->header.stamp);
    if (st == ll_used_ || t - st > kLlMaxAge) {
      return lp;
    }
    ll_used_ = st;
    const auto & h = bev_->ground_h;
    const double su = static_cast<double>(bev_->mask_width) / ll_->width;
    const double sv = static_cast<double>(bev_->mask_height) / ll_->height;
    std::vector<Point2> all;
    std::set<std::pair<int, int>> cells;   // settle: 바닥 칸마다 점 하나
    const uint32_t stride = settle ? 1 : kLlStride;
    const double x_max = settle ? fit_.x_max_settle : fit_.x_max;
    for (uint32_t v = 0; v < ll_->height; v += stride) {
      const uint8_t * row = ll_->data.data() + static_cast<size_t>(v) * ll_->step;
      for (uint32_t u = 0; u < ll_->width; u += stride) {
        if (row[u] == 0) {continue;}
        const double uu = u * su, vv = v * sv;
        const double w = h[6] * uu + h[7] * vv + h[8];
        if (w <= 0.0) {continue;}
        const Point2 p{(h[0] * uu + h[1] * vv + h[2]) / w, (h[3] * uu + h[4] * vv + h[5]) / w};
        if (p.x < fit_.x_min || p.x > x_max) {continue;}
        if (settle) {
          if (cells.emplace(static_cast<int>(std::floor(p.x / kSettleCell)), static_cast<int>(std::floor(p.y / kSettleCell))).second) {
            all.push_back(p);
          }
        } else if (!shadowed(p, obs, fit_.obstacle_gap)) {
          all.push_back(p);
        }
      }
    }
    const size_t step = all.size() / kLlMaxPts + 1;
    for (size_t k = 0; k < all.size(); k += step) {lp.lines.push_back(all[k]);}
    return lp;
  }

  // 차선 추적기의 가운데 차선 중심선을 고정 Frenet 좌표의 s-d 직선으로
  Line tracker_center_sd() const
  {
    double px, py, th;
    tracker_.center_world(px, py, th);
    const Point2 p = frame_->to_sd({px, py});
    const double slope = std::tan(th - frame_->th);
    return {slope, p.y - slope * p.x};
  }

  // 계획에 쓰는 가운데 차선 중심선. 표지판으로 섬을 다시 잡았으면(island_anchor) '시작선 쪽 중심 ~ 표지판' 직선으로 바로잡는다:
  // 표지판은 섬 가운데 = 가운데 차로 중심선 위에 서 있다. 3차선 방향을 3~5° 틀리게 잡으면 섬 근처(5 m 앞)에서 중심선이
  // 0.3~0.45 m 옆으로 어긋나고, 섬·바깥 선을 그만큼 틀린 자리에 놓게 된다 (bag 재생 184200 +0.39, 193404 −0.41 m)
  Line center_sd() const
  {
    const Line l = tracker_center_sd();
    if (island_from_sign_ && anchor_.anchored()) {
      const Point2 sg = anchor_.sign();
      const double s_a = std::max(0.0, pcfg_.entry_s);   // 시작선 (추적을 시작한 곳: 옆 오차 2~3 cm)
      if (sg.x - s_a > 1.0) {
        const double d_a = l.slope * s_a + l.offset;
        const double slope = (sg.y - d_a) / (sg.x - s_a);
        return {slope, d_a - slope * s_a};
      }
    }
    return l;
  }

  void on_points(const sensor_msgs::msg::PointCloud2 & m)
  {
    const auto pts = read_points(m);
    const double t = now_s();

    // 1. 차선 추적 (오도메트리·IMU 포즈 + 카메라 DA·LL 평행선 맞춤)
    bool cam_used = false;
    if (pose_) {
      std::vector<Point2> front;
      for (const auto & p : pts) {
        if (p.x > 0.0 && p.x <= cfg_.x_max) {front.push_back(p);}
      }
      const bool settle = enabled_ && !frame_;
      tracker_.set_settle(settle);
      cam_used = tracker_.update(*pose_, lane_points(cluster_points(front, cfg_), t, settle));
    }
    const bool tracked = pose_ && tracker_.initialized();
    const int lane = tracked ? tracker_.current_lane() : start_lane_;
    // 추적 전에는 DA 경로를 그대로 (상태 글·그림용)
    const std::vector<Point2> ego_center = tracked ? line_to_center(tracker_.lane_line(lane, *pose_), cfg_.x_max) :
      (path_ok_ ? path_ : std::vector<Point2>{});
    const LaneScene scene = analyze(pts, ego_center, lane, cfg_);   // 상태 글·그림용 (차선별 빈 거리)

    // 2. 상자 갱신 (켜져 있을 때만). 경로·조향은 drive_step 이 이 스캔과 odom 마다 낸다
    if (enabled_ && tracked && !origin_) {
      origin_ = Point2{pose_->x, pose_->y};   // 계획 좌표 원점 = 켜진 뒤 첫 추적 프레임의 차 위치 (섬·끝 거리의 기준)
      origin_t_ = t;
    }
    // 축(차선 방향)은 추적이 처음 확실해질 때 정한다. 그 전에는 drive_step 이 지금 차선 중심을 따라 천천히 간다
    if (enabled_ && tracked && !frame_ && (tracker_.confident() || seed_axis_)) {
      double px, py, th;
      tracker_.center_world(px, py, th);
      if (seed_axis_) {th = *seed_axis_;}   // 시작선 각도로 정한 방향: 정착을 기다리지 않는다
      frame_ = Frenet{origin_->x, origin_->y, th};
      tracker_.set_heading_limit(th, seed_axis_ ? line_axis_span_ : kAxisSpan);
      RCLCPP_INFO(get_logger(), "Frenet 좌표 고정: 원점 (%.2f, %.2f) 방향 %.1f° (IMU %s) | 켜진 뒤 %.2f 초, %.2f m 이동 뒤",
        origin_->x, origin_->y, th * 180.0 / M_PI, imu_odom_.active() ? "사용" : "아직 없음: odom 요", t - origin_t_,
        std::hypot(pose_->x - origin_->x, pose_->y - origin_->y));
    }
    if (enabled_ && tracked && !frame_) {
      plan_.reset();
      drive_step(t);
    } else if (enabled_ && tracked) {
      const Line center = center_sd();
      // 라이다 점: 3차선 바깥선 안 + 3차선 구간 끝까지 (차에서 몇 m 로 자르지 않는다. 구간 밖 갈림길 뒤 물체는 안 본다)
      const double edge = 0.5 * cfg_.lane_count * cfg_.lane_width + cfg_.edge_margin;
      const Point2 car0 = frame_->to_sd({pose_->x, pose_->y});
      const double s_lim = planner_.s_limit(car0.x);
      std::vector<Point2> sd;
      for (const auto & p : pts) {
        if (p.x < -kBehind) {continue;}
        const Point2 q = frame_->to_sd(base_to_world(*pose_, p));
        if (q.x <= s_lim && std::abs(q.y - (center.slope * q.x + center.offset)) <= edge) {sd.push_back(q);}
      }
      auto clusters = cluster_points(sd, cfg_);
      if (island_from_sign_ && island_map_ > 0.0 && !done_sent_) {
        // 표지판(작은 덩어리 + 카메라가 같은 방향에서 봄 + 연속 스캔)이면 섬 위치를 그 자리로 다시 잡는다. 아니면 도면 거리 그대로
        // 표지판 후보는 섬 근처 점만 따로, 2점 덩어리까지 묶어서 본다. 표지판 기둥은 폭 0.08~0.10 m 로 가늘게 찍혀 (20:17 이후 bag)
        //   3점 이상 덩어리는 0.6 m 앞에서야 생겼다. 2점이면 1~4 초 일찍 잡힌다 (bag 31개: 잡은 것 18 → 20, 오인식 0).
        //   잡음 점 하나짜리는 '3 스캔 연속 같은 자리 + 카메라가 본 방향' 조건이 거른다
        PerceptionConfig sign_cfg = cfg_;
        sign_cfg.min_pts = std::min(cfg_.min_pts, 2);
        std::vector<Point2> near_island;
        for (const auto & q : sd) {
          if (std::abs(q.x - island_ref()) <= 1.0) {near_island.push_back(q);}
        }
        if (const auto tip = anchor_.update(cluster_points(near_island, sign_cfg), tracker_center_sd(), island_ref())) {
          const bool first = island_shift_ == 0.0;
          island_shift_ = *tip - island_ref();
          sync_planner_config();
          if (first) {
            const Point2 sg = anchor_.sign();
            RCLCPP_INFO(get_logger(), "[FORK] 표지판으로 섬 위치 다시 잡음: 도면 s %.2f → %.2f (%+.2f m, 표지판 %d 스캔), 옆으로 %+.2f m",
              island_ref(), *tip, island_shift_, anchor_.scans(), sg.y - (center.slope * sg.x + center.offset));   // center = 보정 전 직선
          }
        }
        clusters = anchor_.filter(clusters);
      }
      planner_.observe(clusters);
      drive_step(t);
    } else {
      plan_.reset();
    }
    if (enabled_ && !tracked) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "켜졌지만 %s: 정지 명령",
        !pose_ ? "오도메트리 없음" : "차선 추적 시작 전 (카메라 차선 대기)");
      pub_cmd_->publish(ackermann_msgs::msg::AckermannDrive());
    }
    const std::optional<PlanResult> & plan = plan_;
    const ar_path_tracker::TrackerOutput & out = out_;

    // 3. 상태·디버그
    std::string status = summarize(scene, lane, cfg_.lane_count);
    char buf[200];
    std::snprintf(buf, sizeof(buf), " | track %s res %.2f%s%s", tracked ? (cam_used ? "cam" : "odom") : "NONE",
      tracker_.last_residual(), path_ok_ ? "" : " path HOLD", imu_odom_.active() ? " imu" : " odom-yaw");
    status += buf;
    const auto & fi = tracker_.last_fit();   // 평행선 맞춤: 쌓인 DA·LL 점 수, 맞는 비율 (fitx = 못 맞춤 → 오도메트리만)
    std::snprintf(buf, sizeof(buf), " fit%s da%zu ll%zu %.0f%% | lane±%.1f°/%.0fcm%s", fi.ok ? "" : "x", fi.centers, fi.lines,
      fi.inlier * 100.0, tracker_.heading_sigma() * 180.0 / M_PI, tracker_.offset_sigma() * 100.0,
      tracked && !tracker_.confident() ? " UNSURE" : "");
    status += buf;
    std::snprintf(buf, sizeof(buf), "%s", enabled_ && tracked && !frame_ ? " SETTLE" : "");
    status += buf;
    std::snprintf(buf, sizeof(buf), " | fork %s %d/%d%s", planner_.fork() > 0 ? "L" : planner_.fork() < 0 ? "R" : "?",
      sign_left_n_, sign_right_n_, done_sent_ ? " done" : fork_reach_t_ >= 0.0 ? " PASS" : "");
    status += buf;
    if (anchor_.anchored()) {   // 표지판으로 섬 위치를 다시 잡았다 (도면 대비 앞뒤 보정량 / 표지판 자리에서 차로 중심선을 옆으로 옮긴 양)
      const Point2 sg = anchor_.sign();
      const Line raw = tracker_center_sd();
      std::snprintf(buf, sizeof(buf), " isl%+.2f/%+.2f", island_shift_, sg.y - (raw.slope * sg.x + raw.offset));
      status += buf;
    } else if (island_from_sign_ && anchor_.scans() > 0) {   // 표지판 후보: 연속 스캔 수, 카메라 확인 여부 (c1 = 확인됨)
      std::snprintf(buf, sizeof(buf), " sign%d c%d", anchor_.scans(), anchor_.camera_ok() ? 1 : 0);
      status += buf;
    }
    std::string line2;
    if (plan) {
      std::snprintf(buf, sizeof(buf), "%s%s  boxes %zu  v %.2f  steer %+.2f  xte %+.3f  %s",
        plan->ok ? "PATH" : "STOP", plan->locked ? " LOCK" : "", planner_.boxes().size(), out.speed,
        out.steering_angle, out.cross_track, plan->why.c_str());
      line2 = buf;
      status += " | " + line2;
    } else {
      line2 = enabled_ ? "ENABLED (waiting)" : "disabled";
    }
    std_msgs::msg::String sm;
    sm.data = status;
    pub_status_->publish(sm);

    // 분석용 출력 (주행 계산과 무관): 고른 경로·경로 후보·상자·표지판 쌓임·차 위치를 글(JSON)로. bag 에 같이 녹화되어
    //   tools/three_lane_map_viz.py 가 '그때 실제로 한 판단' 을 그린다. 듣는 쪽(녹화·도구)이 없으면 만들지 않는다
    planner_.viz_on_ = pub_geom_->get_subscription_count() > 0;
    if (pose_ && planner_.viz_on_) {
      std::ostringstream js;
      js.setf(std::ios::fixed);
      js.precision(4);
      const auto & pc = planner_.config();
      js << "{\"t\":" << (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) << ",\"en\":" << (enabled_ ? 1 : 0)
         << ",\"lane\":" << lane << ",\"fork\":" << planner_.fork()
         << ",\"pose\":[" << pose_->x << "," << pose_->y << "," << pose_->yaw << "]"
         << ",\"cfg\":{\"lane_width\":" << pc.lane_width << ",\"lane_count\":" << pc.lane_count
         << ",\"half_width\":" << pc.half_width << ",\"body_front\":" << pc.body_front << ",\"body_rear\":" << pc.body_rear
         << ",\"island_s\":" << pc.island_s << ",\"island_tip_len\":" << pc.island_tip_len
         << ",\"entry_s\":" << pc.entry_s << ",\"entry_half\":" << pc.entry_half
         << ",\"taper_s0\":" << pc.taper_s0 << ",\"taper_s1\":" << pc.taper_s1 << "}";
      if (frame_) {
        js << ",\"frame\":[" << frame_->ox << "," << frame_->oy << "," << frame_->th << "]";
        if (tracked) {
          const Line c = center_sd();
          js << ",\"center\":[" << c.slope << "," << c.offset << "]";
          const Line c0 = tracker_center_sd();   // 표지판으로 바로잡기 전 중심선
          js << ",\"center0\":[" << c0.slope << "," << c0.offset << "]";
        }
      }
      js << ",\"sign\":{\"l\":" << sign_left_n_ << ",\"r\":" << sign_right_n_ << ",\"need\":" << sign_frames_
         << ",\"scans\":" << anchor_.scans() << ",\"min\":" << anchor_.viz_min_scans()
         << ",\"cam\":" << (anchor_.camera_ok() ? 1 : 0) << ",\"anch\":" << (anchor_.anchored() ? 1 : 0)
         << ",\"shift\":" << island_shift_ << ",\"ref\":" << island_ref();
      if (anchor_.viz_have()) {js << ",\"cand\":[" << anchor_.viz_cand().x << "," << anchor_.viz_cand().y << "]";}
      if (anchor_.anchored()) {js << ",\"sgn\":[" << anchor_.sign().x << "," << anchor_.sign().y << "]";}
      {
        double rs, rd, rdir;
        if (anchor_.viz_ray(rs, rd, rdir)) {js << ",\"ray\":[" << rs << "," << rd << "," << rdir << "]";}
      }
      js << "}";
      if (plan && !planner_.viz_cand_.empty()) {js << ",\"cands\":" << planner_.viz_cand_;}
      if (plan) {
        js << ",\"plan\":{\"ok\":" << (plan->ok ? 1 : 0) << ",\"locked\":" << (plan->locked ? 1 : 0)
           << ",\"cost\":" << plan->cost << ",\"hit\":" << plan->hit_cost << ",\"path\":[";
        for (size_t k = 0; k < plan->samples.size(); ++k) {
          js << (k ? "," : "") << "[" << plan->samples[k].x << "," << plan->samples[k].y << "]";
        }
        js << "],\"pass\":[";
        for (size_t k = 0; k < plan->pass.size(); ++k) {
          js << (k ? "," : "") << "[" << plan->pass[k].s0 << "," << plan->pass[k].s1 << "," << plan->pass[k].d << "]";
        }
        js << "]}";
      }
      js << ",\"boxes\":[";
      {
        bool first = true;
        for (const auto & b : planner_.boxes()) {
          js << (first ? "" : ",") << "[" << b.s0 << "," << b.s1 << "," << b.d0 << "," << b.d1 << ","
             << (b.confirmed() ? 1 : 0) << "]";
          first = false;
        }
      }
      js << "],\"pts\":[";
      {
        bool first = true;
        for (const auto & p : pts) {
          if (p.x > 0.0 && p.x < 3.0 && std::abs(p.y) < 2.5) {
            js << (first ? "" : ",") << "[" << p.x << "," << p.y << "]";
            first = false;
          }
        }
      }
      js << "]";
      if (bev_) {   // 카메라 영상을 바닥에 펴는 변환 (도구가 바닥 그림을 만들 때 쓴다)
        js.precision(9);
        js << ",\"bev\":{\"mask_w\":" << bev_->mask_width << ",\"mask_h\":" << bev_->mask_height << ",\"ground_h\":[";
        for (size_t k = 0; k < 9; ++k) {js << (k ? "," : "") << bev_->ground_h[k];}
        js << "]}";
      }
      js << "}";
      std_msgs::msg::String gm;
      gm.data = js.str();
      pub_geom_->publish(gm);
    }

    if (t - last_debug_ >= debug_period_) {
      last_debug_ = t;
      DriveOverlay ov;
      ov.line2 = line2;
      if (plan && frame_ && pose_) {
        for (const auto & q : plan->samples) {
          ov.target_line.push_back(world_to_base(*pose_, frame_->to_world(q)));
        }
        for (const auto & b : planner_.boxes()) {
          std::vector<Point2> poly;
          for (const auto & c : {Point2{b.s0, b.d0}, Point2{b.s1, b.d0}, Point2{b.s1, b.d1}, Point2{b.s0, b.d1}}) {
            poly.push_back(world_to_base(*pose_, frame_->to_world(c)));
          }
          ov.boxes.push_back({poly, b.confirmed()});
        }
        for (const auto & pp : plan->pass) {
          ov.pass_points.push_back(world_to_base(*pose_, frame_->to_world({0.5 * (pp.s0 + pp.s1), pp.d})));
        }
        if (plan->ok) {
          ov.lookahead = Point2{out.target.x, out.target.y};
        }
      }
      publish_debug(m.header, pts, ego_center, lane, scene, summarize(scene, lane, cfg_.lane_count), ov);
    }
  }

  // 통과점 경로 → 경로 추종 → 명령. 라이다 스캔(상자 갱신 뒤)과 odom(50 Hz)마다 부른다.
  // 라이다(10 Hz)마다만 하면 경로·조향이 0.1 초씩 늦게 바뀌었다. 상자·차선은 마지막 스캔·카메라 것을 쓴다
  void drive_step(double t)
  {
    if (line_ahead_ > 0.0 && path_len_ >= line_pos_) {   // 앞바퀴가 시작선을 지났다 (로그만, 차로 고정은 유지)
      RCLCPP_INFO(get_logger(), "시작선 통과 (차로 %s 고정 유지)", lane_name(tracker_.current_lane(), cfg_.lane_count).c_str());
      line_pos_ = 1e9;   // 한 번만
    }
    if (enabled_ && wait_line_ && pose_) {
      wait_line_step(t);
      return;
    }
    if (!enabled_ || !pose_ || !tracker_.initialized()) {
      return;
    }
    const double dt = last_drive_t_ > 0.0 ? std::clamp(t - last_drive_t_, 0.0, 0.5) : 0.0;
    last_drive_t_ = t;
    if (!frame_) {
      // 축을 정하기 전: 회피 경로 없이 지금 차선 중심(추적기 직선)을 따라 kSettleSpeed 로
      std::vector<ar_path_tracker::Point2> wp;
      for (const auto & q : line_to_center(tracker_.lane_line(tracker_.current_lane(), *pose_), cfg_.x_max)) {
        const Point2 w = base_to_world(*pose_, q);
        wp.push_back({w.x, w.y});
      }
      follow_.set_world_path(wp, t, {false, false, 0.0});
      out_ = follow_.step(t, to_pt(*pose_), dt);
      out_.speed = std::min(out_.speed, kSettleSpeed);
      if (origin_ && std::hypot(pose_->x - origin_->x, pose_->y - origin_->y) > kSettleMaxDist) {
        out_ = ar_path_tracker::TrackerOutput{};
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "차선 방향이 %.1f m 가도록 확실해지지 않아 정지 (status UNSURE 확인)",
          kSettleMaxDist);
      }
      ackermann_msgs::msg::AckermannDrive cmd;
      cmd.speed = static_cast<float>(out_.speed);
      cmd.steering_angle = static_cast<float>(out_.steering_angle);
      pub_cmd_->publish(cmd);
      return;
    }
    const Line center = center_sd();
    const Point2 car = frame_->to_sd({pose_->x, pose_->y});
    // 섬 시작 도착: 이동 거리만 로그 (주행은 계속)
    if (fork_reach_t_ < 0.0 && island_map_ > 0.0 && car.x >= (island_map_ + line_ahead_) * progress_gain_ + island_shift_) {
      fork_reach_t_ = t;
      RCLCPP_INFO(get_logger(), "[FORK] 갈림길 시작 도착 (앞범퍼가 시작선부터 실제 환산 %.2f m (계산 %.2f) ≥ 도면 섬 %.2f m)",
        (car.x - island_shift_) / progress_gain_ - line_ahead_, car.x, island_map_);
    }
    // 끝: 앞범퍼가 시작선부터 차선 방향으로 end_s 만큼 가면 이동 거리 출력·done·정지 (표지판 확정과 상관없이).
    // 차선 방향 전진 = IMU 요 + 바퀴 위치를 차선 방향에 투영 (바퀴 거리는 회피 좌우 이동까지 더해 0.1~0.6 m 길다, 11-14 실차).
    // 미션 매니저가 받아 차선 주행으로 넘긴다. 단독 시험처럼 넘겨받을 쪽이 없으면 done 뒤에는 정지
    const bool finish = end_s_ > 0.0 && car.x >= (end_s_ + line_ahead_) * progress_gain_ + island_shift_;
    if (!done_sent_ && finish) {
      report_fork_done(car);
      std_msgs::msg::Bool b;
      b.data = true;
      pub_done_->publish(b);
      done_sent_ = true;
    }
    if (done_sent_) {
      out_ = ar_path_tracker::TrackerOutput{};
      pub_cmd_->publish(ackermann_msgs::msg::AckermannDrive());
      return;
    }
    // 차선 방향·옆 거리가 아직 불확실하면(시작 직후·재초기화 직후 0.3~0.5 초) 고른 쪽을 잠그지 않고 천천히:
    // 틀린 차선 기준으로 고른 회피 방향에 묶여 차선 밖으로 나가지 않게 (실차 so_1113_230258)
    const bool sure = tracker_.confident();
    if (!sure) {planner_.release_lock();}
    // odom 요는 [-π, π] 로 되돌린 값이고 frame_->th 는 아니다: 둘 차를 다시 [-π, π] 로 (±180° 넘을 때 2π 틀림)
    const double yaw_rel = pose_->yaw - frame_->th - std::atan(center.slope);
    plan_ = planner_.plan(car.x, car.y, std::atan2(std::sin(yaw_rel), std::cos(yaw_rel)), center);
    if (plan_->ok) {
      std::vector<ar_path_tracker::Point2> wp;
      for (const auto & q : plan_->samples) {
        const Point2 w = frame_->to_world(q);
        wp.push_back({w.x, w.y});
      }
      follow_.set_world_path(wp, t, {false, false, 0.0});
    } else {
      follow_.clear();   // 갈 경로가 없다: 다가가지 않고 그 자리에서 정지
    }
    out_ = follow_.step(t, to_pt(*pose_), dt);
    if (!sure) {out_.speed *= kUnsureSpeed;}
    // 11-16: 섬 시작 steer_limit_before 앞(앞범퍼, 섬 도착 판단과 같은 거리) + 갈림길 방향이 정해졌으면 조향을 최대의
    //   steer_limit_ratio 로 줄인다 (섬 앞에서 차로 끝까지 크게 꺾는 것을 막는다). 바퀴 거리 기준은 장애물을 피하는 도중에
    //   걸려 틀어진 채 직진해 나갔다 (23:18·23:30)
    if (steer_limit_ratio_ > 0.0 && frame_ && island_map_ > 0.0 && planner_.fork() != 0 &&
      frame_->to_sd({pose_->x, pose_->y}).x >= (island_map_ - steer_limit_before_ + line_ahead_) * progress_gain_ + island_shift_)
    {
      const double lim = steer_limit_ratio_ * follow_.config().steer_max;
      out_.steering_angle = std::clamp(out_.steering_angle, -lim, lim);
    }
    log_plan(*plan_);
    ackermann_msgs::msg::AckermannDrive cmd;
    cmd.speed = static_cast<float>(out_.speed);
    cmd.steering_angle = static_cast<float>(out_.steering_angle);
    pub_cmd_->publish(cmd);
  }

  // 표지판 검출: 왼쪽·오른쪽 표지판(신뢰도 kSignMinScore 이상)이 보인 프레임 수를 세고, 먼저 kSignFrames 가 된 쪽으로 갈림길 방향 확정
  void on_detections(const ar_msgs::msg::DetectionArray & m)
  {
    if (!enabled_ || done_sent_) {return;}   // 완료 뒤에는 세지 않는다
    // 카메라가 표지판을 본 방향 (섬 위치를 표지판 라이다 덩어리로 다시 잡을 때 확인용). 방향이 확정된 뒤에도 본다
    if (island_from_sign_ && m.image_width > 0 && frame_ && pose_) {
      Pose2 p = *pose_;
      pose_at(stamp_or_now(m.header.stamp), p);   // 영상 시각의 자세 (없으면 지금 자세)
      const Point2 cam = frame_->to_sd(base_to_world(p, {anchor_cam_x_, 0.0}));
      for (const auto & d : m.detections) {
        if (d.score < kSignMinScore || (d.class_name != "sign_A" && d.class_name != "sign_B")) {continue;}
        const double u = 0.5 * (d.x1 + d.x2) - 0.5 * m.image_width;   // 영상 오른쪽 + [px]
        anchor_.on_camera(cam, p.yaw - frame_->th + std::atan2(-u, kCamFxPerWidth * m.image_width));
      }
    }
    if (planner_.fork() != 0) {return;}
    bool left = false, right = false;
    for (const auto & d : m.detections) {
      if (d.score < kSignMinScore) {continue;}
      if (d.class_name != "sign_A" && d.class_name != "sign_B") {continue;}
      (d.class_name == fork_left_sign_ ? left : right) = true;
    }
    sign_left_n_ += left ? 1 : 0;
    sign_right_n_ += right ? 1 : 0;
    if (sign_left_n_ >= sign_frames_ || sign_right_n_ >= sign_frames_) {
      decide_fork(sign_left_n_ >= sign_frames_ ? 1 : -1, "표지판 " + std::to_string(sign_left_n_) + "/" +
        std::to_string(sign_right_n_) + " 프레임 (왼/오)");
    }
  }

  void decide_fork(int dir, const std::string & why)
  {
    if (planner_.fork() == dir) {return;}
    planner_.set_fork(dir);   // 먼 줄의 잠금만 풀려 새 방향으로 다시 고른다 (가까운 줄은 고른 쪽 유지)
    fork_src_ = why;
    RCLCPP_INFO(get_logger(), "[FORK] 갈림길 %s 확정 (%s): 섬을 %s 차선까지 넓혀 경로를 짠다", dir > 0 ? "왼쪽" : "오른쪽",
      why.c_str(), dir > 0 ? "오른쪽" : "왼쪽");
  }

  // 끝(end_s) 에서: 미션 7 동안 몇 m 갔는지 (odom·IMU 거리 비교용)
  void report_fork_done(const Point2 & car)
  {
    const double odom_line = std::hypot(raw_odom_.x - raw_start_.x, raw_odom_.y - raw_start_.y);
    const double imu_line = pose_start_ ? std::hypot(pose_->x - pose_start_->x, pose_->y - pose_start_->y) : 0.0;
    const Line center = center_sd();
    const double d_lane = car.y - (center.slope * car.x + center.offset);
    RCLCPP_INFO(get_logger(),
      "[FORK] 끝, 정지. 미션 7 이동: 바퀴 거리(odom 속도 적분) %.2f m | odom 위치 직선 %.2f m | IMU 요+바퀴 위치 직선 %.2f m | "
      "차선 방향 전진 실제 환산 %.2f m (계산 %.2f ÷ progress_gain %.3f, = 앞범퍼가 시작선부터 간 거리, 도면 섬 시작 %.2f m) · "
      "가운데 차선 중심에서 %+.2f m | 방향 %s (%s)",
      wheel_dist_, odom_line, imu_line, (car.x - island_shift_) / progress_gain_ - line_ahead_, car.x, progress_gain_, island_map_, d_lane,
      planner_.fork() > 0 ? "왼쪽" : planner_.fork() < 0 ? "오른쪽" : "미정", fork_src_.empty() ? "표지판 못 봄" : fork_src_.c_str());
  }

  void log_plan(const PlanResult & p)
  {
    // 상태(경로/정지/잠금)나 첫 통과점 d 가 바뀔 때만
    const double d0 = p.pass.empty() ? 1e9 : p.pass.front().d;
    const int st = (p.ok ? 1 : 0) + (p.locked ? 2 : 0);
    if (st == last_state_ && std::abs(d0 - last_pass_d_) < 0.02) {
      return;
    }
    last_state_ = st;
    last_pass_d_ = d0;
    std::string pass;
    char buf[48];
    for (const auto & q : p.pass) {
      std::snprintf(buf, sizeof(buf), " s%.2f-%.2f d%+.2f", q.s0, q.s1, q.d);
      pass += buf;
    }
    if (p.ok) {
      RCLCPP_INFO(get_logger(), "[%s] %s | pass%s", p.locked ? "PATH LOCK" : "PATH", p.why.c_str(), pass.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "[STOP] %s", p.why.c_str());
    }
  }

  void publish_debug(
    const std_msgs::msg::Header & header, const std::vector<Point2> & pts, const std::vector<Point2> & ego_center,
    int lane, const LaneScene & scene, const std::string & caption, const DriveOverlay & ov)
  {
    std::optional<CameraBackground> bg;
    if (image_ && bev_ && (image_->encoding == "rgb8" || image_->encoding == "bgr8")) {
      const cv::Mat raw(image_->height, image_->width, CV_8UC3, const_cast<uint8_t *>(image_->data.data()),
        image_->step);
      CameraBackground b;
      if (image_->encoding == "rgb8") {
        cv::cvtColor(raw, b.bgr, cv::COLOR_RGB2BGR);
      } else {
        b.bgr = raw.clone();
      }
      b.mask_w = bev_->mask_width;
      b.mask_h = bev_->mask_height;
      for (int k = 0; k < 9; ++k) {
        b.ground_h.val[k] = bev_->ground_h[k];
      }
      bg = std::move(b);
    }
    const cv::Mat out = draw_scene(bg, pts, path_, ego_center, lane, scene, cfg_, view_, caption, ov);
    sensor_msgs::msg::Image msg;
    msg.header = header;
    msg.height = out.rows;
    msg.width = out.cols;
    msg.encoding = "bgr8";
    msg.step = out.cols * 3;
    msg.data.assign(out.data, out.data + out.total() * 3);
    pub_debug_->publish(msg);
  }

  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & ps)
  {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    PerceptionConfig c = cfg_;
    FitConfig f = fit_;
    TrackerConfig tc = tcfg_;
    PlannerConfig pc = pcfg_;
    ar_path_tracker::TrackerConfig kc = trk_cfg_;
    double bumper = bumper_x_;
    double island = island_map_;
    double end_s = end_s_;
    double gain = progress_gain_;
    int start = start_lane_;
    double conf_min = path_conf_min_;
    for (const auto & p : ps) {
      const auto & n = p.get_name();
      const auto dv = [&p]() {return p.as_double();};
      if (ar_path_tracker::update_tracker_config(kc, p)) {continue;}
      if (n == "x_max") {c.x_max = dv();}
      else if (n == "edge_margin") {c.edge_margin = dv();}
      else if (n == "cluster_dist") {c.cluster_dist = dv();}
      else if (n == "min_pts") {c.min_pts = static_cast<int>(p.as_int());}
      else if (n == "lane_width") {c.lane_width = dv(); tc.lane_width = dv();}
      else if (n == "ego_half_width") {c.ego_half_width = dv();}
      else if (n == "side_clearance") {c.side_clearance = dv();}
      else if (n == "start_lane") {start = static_cast<int>(p.as_int());}
      else if (n == "path_conf_min") {conf_min = dv();}
      else if (n == "fit_x_min") {f.x_min = dv();}
      else if (n == "fit_x_max") {f.x_max = dv();}
      else if (n == "fit_x_max_settle") {f.x_max_settle = dv();}
      else if (n == "fit_obstacle_gap") {f.obstacle_gap = dv();}
      else if (n == "track_x_ref") {tc.x_ref = dv();}
      else if (n == "free_x_min") {c.free_x_min = dv();}
      else if (n == "bumper_x") {bumper = dv();}
      else if (n == "hard_margin") {pc.hard_margin = dv();}
      else if (n == "soft_margin") {pc.soft_margin = dv();}
      else if (n == "kappa_max") {pc.kappa_max = dv();}
      else if (n == "island_s") {island = dv();}
      else if (n == "end_s") {end_s = dv();}
      else if (n == "progress_gain") {gain = dv();}
      else if (n == "island_from_sign") {island_from_sign_ = p.as_bool();}
      else if (n == "steer_limit_ratio") {steer_limit_ratio_ = dv();}
      else if (n == "steer_limit_before_island") {steer_limit_before_ = dv();}
      else if (n == "fork_left_sign") {
        const auto v = p.as_string();
        if (v != "sign_A" && v != "sign_B") {
          res.successful = false;
          res.reason = "fork_left_sign 은 sign_A | sign_B";
          return res;
        }
        fork_left_sign_ = v;
      }
      else if (n == "lane_count" || n == "mission_id" || n == "standalone" ||
        (n.size() > 6 && n.compare(n.size() - 6, 6, "_topic") == 0) || n.rfind("debug_", 0) == 0)
      {
        res.successful = false;
        res.reason = n + " 는 실행 중 바꿀 수 없다";
        return res;
      }
    }
    if (start < 0 || start >= c.lane_count) {
      res.successful = false;
      res.reason = "start_lane 은 0 ~ lane_count-1";
      return res;
    }
    if (c.x_max <= 0.0 || c.edge_margin < 0.0 || c.cluster_dist <= 0.0 || c.min_pts < 1 || c.lane_width <= 0.0 ||
      c.ego_half_width <= 0.0 || c.side_clearance < 0.0 || f.x_max <= f.x_min ||
      f.obstacle_gap < 0.0 ||
      pc.hard_margin < 0.0 || pc.soft_margin < pc.hard_margin || pc.kappa_max <= 0.0 || bumper <= 0.0)
    {
      res.successful = false;
      res.reason = "범위 밖 값 (README 의 Parameters 참고, soft_margin ≥ hard_margin)";
      return res;
    }
    cfg_ = c;
    fit_ = f;
    tcfg_ = tc;
    pcfg_ = pc;
    trk_cfg_ = kc;
    bumper_x_ = bumper;
    island_map_ = island;
    end_s_ = end_s;
    progress_gain_ = gain;
    path_conf_min_ = conf_min;
    tracker_.set_config(tcfg_);
    follow_.set_config(trk_cfg_);
    sync_planner_config();
    if (start != start_lane_) {
      start_lane_ = start;
      tracker_.reset(start_lane_);   // 시험용: 차를 옮겨 놓고 시작 차선을 바꾸면 추적을 다시 시작
    }
    return res;
  }

  PerceptionConfig cfg_{};
  FitConfig fit_{};
  TrackerConfig tcfg_{};
  PlannerConfig pcfg_{};
  ar_path_tracker::TrackerConfig trk_cfg_{};
  ViewConfig view_{};
  LaneTracker tracker_;
  PassPlanner planner_;
  ar_path_tracker::PathTracker follow_;
  ImuOdom imu_odom_;
  std::optional<Frenet> frame_;
  std::optional<Point2> origin_;   // Frenet 원점 (켜진 뒤 첫 추적 프레임의 차 위치). 축은 추적이 확실해질 때 정한다
  double origin_t_ = 0.0;
  double bumper_x_ = 0.26;
  double island_map_ = 0.0;   // 도면상 시작선 → 섬 시작 [m] (island_s 파라미터)
  double end_s_ = 0.0;        // 앞범퍼가 시작선부터 차선 방향으로 이만큼 가면 끝 [m] (end_s 파라미터)
  double progress_gain_ = 1.0;   // 계획 좌표 전진(IMU 요 + 바퀴) ÷ 실제 전진 (progress_gain 파라미터)
  double line_ahead_ = 0.0;
  bool wait_line_ = false;       // 미리 진입: 앞바퀴가 시작선에 닿기 전 (차선만 따라감)
  bool line_unseen_ = false;     // 시작선을 못 보고 켜졌다 (거리 진입): 입구 사선을 line_axis_d_min 만큼 뒤로 본다
  // 영상 시각, 앞바퀴 → 선 [m], 3차선 방향 (월드 요) [rad], 선 위치 (경로 길이) [m], 선 가운데 (월드) [m], 보이는 길이 [m]
  struct LineAxis {double t, d, th, pos, wx, wy, len;};
  double line_center_min_len_ = 0.40;
  double entrance_width_ = 0.50;
  bool entry_taper_ = true;
  double entry_half_ = 0.28, taper_s0_ = 0.07, taper_s1_ = 0.57;
  double path_len_ = 0.0;   // odom 경로 길이 (늘 셈)
  double line_pos_ = 0.0;   // 이번 3차선 시작선 위치 (odom 경로 길이)
  bool have_raw_ = false;
  std::deque<LineAxis> line_axes_;
  std::deque<std::pair<double, Pose2>> pose_hist_;   // (시각, 자세) 최근 3초
  std::optional<double> seed_axis_;   // 추적 시작 때 정한 3차선 방향 (없으면 기존 정착)
  double line_axis_d_min_ = 0.25, line_axis_d_max_ = 0.65, line_axis_max_age_ = 4.0;
  double line_axis_spread_ = 8.0 * M_PI / 180.0, line_axis_span_ = 6.0 * M_PI / 180.0;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr sub_geom_;
  double wait_dist_ = 0.0;       // 켜진 순간 앞바퀴 → 시작선 [m]      // 켜진 순간 앞바퀴가 시작선 앞 [m] (미션 매니저 미리 진입, MissionState.s_in_mission)
  int start_lane_ = 1;
  double path_conf_min_ = 0.0;
  double debug_period_ = 0.2;
  double last_debug_ = 0.0;
  double last_drive_t_ = 0.0;
  std::optional<PlanResult> plan_;
  ar_path_tracker::TrackerOutput out_;
  double v_now_ = 0.0;
  bool enabled_ = false;
  // 갈림길
  std::string fork_left_sign_ = "sign_A", fork_src_;
  int sign_left_n_ = 0, sign_right_n_ = 0;
  int sign_frames_ = kSignFrames;   // 갈림길 방향 확정에 필요한 표지판 프레임 수 (fork_sign_frames)
  bool done_sent_ = false;
  double fork_reach_t_ = -1.0;   // 섬 시작에 온 시각 (안 왔으면 음수)
  // 이동 거리 (켜진 뒤): 바퀴 속도 적분, odom 위치, IMU 요 + 바퀴 위치
  double wheel_dist_ = 0.0, last_odom_t_ = 0.0;
  IslandAnchor anchor_;
  double anchor_cam_x_ = 0.255;    // 뒷바퀴 축 → 카메라 [m]
  bool island_from_sign_ = true;   // 표지판 라이다 덩어리로 섬 위치를 다시 잡는다 (false: 도면 거리만. island_from_sign 파라미터)
  double island_shift_ = 0.0;      // 다시 잡은 섬 시작 − 도면 섬 시작 [m] (계획 좌표)
  double steer_limit_before_ = 0.7, steer_limit_ratio_ = 0.0;   // 조향 제한 (섬 시작 이만큼 앞 [m] 부터 + 방향 정해짐, 최대의 비율)
  Pose2 raw_odom_{0.0, 0.0, 0.0}, raw_start_{0.0, 0.0, 0.0};
  std::optional<Pose2> pose_start_;
  bool standalone_ = false;
  int last_state_ = -1;
  double last_pass_d_ = 1e9;
  std::optional<Pose2> pose_;
  std::vector<Point2> path_;
  bool path_ok_ = false;
  bool path_new_ = false;   // 차선 추적에 아직 안 준 경로
  bool wait_path_new_ = false;   // 시작선 대기 중 따라갈 새 경로 (path_new_ 와 따로)
  sensor_msgs::msg::Image::ConstSharedPtr image_;
  sensor_msgs::msg::Image::ConstSharedPtr ll_;
  double ll_used_ = -1.0;   // 이미 쌓은 LL 프레임 시각
  ar_msgs::msg::BevGrid::ConstSharedPtr bev_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_done_;
  rclcpp::Subscription<ar_msgs::msg::DetectionArray>::SharedPtr sub_det_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_geom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_points_;
  rclcpp::Subscription<ar_msgs::msg::LanePath>::SharedPtr sub_path_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr sub_state_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_ll_;
  rclcpp::Subscription<ar_msgs::msg::BevGrid>::SharedPtr sub_bev_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StaticObstacleNode>());
  rclcpp::shutdown();
  return 0;
}
