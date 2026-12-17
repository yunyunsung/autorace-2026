// lane_follower 노드 = control: 따라갈 경로 → 주행 명령. 판단은 ControlMux(차선 PurePursuit + 미션 PathTracker)·ImuYaw,
// 여기서는 토픽·파라미터·신호만 잇는다.
//
// 구독  input_mode == lane_path (기본, 기존 시험 launch 호환): path_topic  ar_msgs/LanePath (차선 경로만)
//       input_mode == plan_path (전체 실행):                   plan_topic  ar_msgs/PlanPath (ar_plan_switch 가 고른 경로)
//       stop_topic, slow_topic  std_msgs/Bool  (경로로 못 하는 동작: 정지 유지, 0.2 m/s 서행. flag_timeout 넘게 안 오면 꺼짐)
//       odom_topic    nav_msgs/Odometry   (지연 보상. 없어도 동작)
//       imu_topic     sensor_msgs/Imu     (자이로 적분 요. 없으면 odom 요)
//       mission_state_topic  ar_msgs/MissionState (run_state == RUN_DRIVING 이면 주행, 아니면 정지.
//                            주행 중 state_timeout 넘게 안 오면 매 틱 0: 미션 매니저가 죽어도 달리지 않게)
// 발행  cmd_topic     ackermann_msgs/AckermannDrive (rate Hz, 주행 중에만) → ar_cmd_switch (main 스위치의 lane_topic 형식)
//       status_topic  ar_msgs/LaneFollowerStatus (5Hz)
// 출발·정지는 미션 매니저가 정한다 (/ar/start → RUN_DRIVING). 출발 전 정지 중에 IMU 바이어스를 보정한다.
// 신호  SIGINT/SIGTERM: 정지 명령을 보내고 끝낸다
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <stdexcept>
#include <cmath>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <std_msgs/msg/bool.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "ar_lane_follower/control_mux.hpp"
#include "ar_lane_follower/corner_assist.hpp"
#include "ar_lane_follower/odom_turn.hpp"
#include "ar_lane_follower/imu_yaw.hpp"
#include "ar_lane_follower/mission_handoff.hpp"
#include "ar_lane_follower/speed_caps.hpp"
#include "ar_lane_follower/pose.hpp"
#include "ar_lane_follower/pure_pursuit.hpp"
#include "ar_lane_follower/runtime_params.hpp"
#include "ar_msgs/msg/lane_follower_status.hpp"
#include "ar_msgs/msg/lane_path.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "ar_msgs/msg/plan_path.hpp"
#include "ar_path_tracker/ros_params.hpp"

using namespace ar_lane_follower;
using ar_msgs::msg::LanePath;
using ar_msgs::msg::PlanPath;

namespace
{
std::atomic<bool> g_quit{false};

const char * mode_name(Mode m)
{
  switch (m) {
    case Mode::kStop: return "stop";
    case Mode::kWait: return "wait";
    case Mode::kTrack: return "track";
    case Mode::kHold: return "hold";
    case Mode::kLost: return "lost";
    case Mode::kCorner: return "corner";
  }
  return "?";
}

const char * source_name(uint8_t s)
{
  switch (s) {
    case LanePath::SOURCE_DA: return "da";
    case LanePath::SOURCE_DA_RING: return "da_ring";
    case LanePath::SOURCE_DA_EDGE: return "da_edge";
    default: return "none";
  }
}

double steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double stamp_sec(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}
}  // namespace

class LaneFollowerNode : public rclcpp::Node
{
public:
  LaneFollowerNode()
  : Node("lane_follower"), mux_(declare_config(), declare_profiles(), declare_mux_config()), odom_(1.5)
  {
    imu_ = std::make_unique<ImuYaw>(declare_parameter<double>("imu_bias_sec"));
    use_odom_ = declare_parameter<bool>("use_odom");
    dt_ = 1.0 / declare_parameter<double>("rate");
    const std::string log_path = declare_parameter<std::string>("status_log");
    if (!log_path.empty()) {log_ = std::fopen(log_path.c_str(), "a");}

    const std::string input_mode = declare_parameter<std::string>("input_mode");
    const std::string path_topic = declare_parameter<std::string>("path_topic");
    const std::string plan_topic = declare_parameter<std::string>("plan_topic");
    if (input_mode == "plan_path") {
      sub_plan_ = create_subscription<PlanPath>(plan_topic, 10, [this](PlanPath::ConstSharedPtr m) {on_plan(*m);});
    } else if (input_mode == "lane_path") {
      sub_path_ = create_subscription<LanePath>(path_topic, 10, [this](LanePath::ConstSharedPtr m) {on_path(*m);});
    } else {
      throw std::invalid_argument("input_mode 는 lane_path 또는 plan_path: " + input_mode);
    }
    sub_stop_ = create_subscription<std_msgs::msg::Bool>(declare_parameter<std::string>("stop_topic"), 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {mux_.set_stop(m->data, steady_now());});
    sub_slow_ = create_subscription<std_msgs::msg::Bool>(declare_parameter<std::string>("slow_topic"), 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {mux_.set_slow(m->data, steady_now());});
    if (use_odom_) {
      sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(declare_parameter<std::string>("odom_topic"), 50,
          [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음"); on_odom(*m);});
    }
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(declare_parameter<std::string>("imu_topic"),
        rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
    curve_zones_ = declare_parameter<std::vector<double>>("curve_zones");
    next_mission_speed_ = declare_parameter<std::vector<double>>("next_mission_speed");
    mission_speed_ = declare_parameter<std::vector<double>>("mission_speed", std::vector<double>{});
    next_mission_speed_tuned_ = declare_parameter<std::vector<double>>("next_mission_speed_tuned", std::vector<double>{});
    mission_Ld_delta_ = declare_parameter<double>("mission_speed_Ld_delta", -0.30);
    mission_steer_delta_ = declare_parameter<double>("mission_speed_steer_delta", -0.05);
    mission_Ld_abs_ = declare_parameter<double>("mission_speed_Ld", 0.0);
    if (mission_speed_.size() % 2 != 0) {
      throw std::runtime_error("mission_speed 는 [미션 번호, 속도] 쌍이어야 한다");
    }
    if (next_mission_speed_.size() % 2 != 0) {
      throw std::runtime_error("next_mission_speed 는 [미션 번호, 속도] 쌍이어야 한다");
    }
    if (next_mission_speed_tuned_.size() % 2 != 0) {
      throw std::runtime_error("next_mission_speed_tuned 는 [미션 번호, 속도] 쌍이어야 한다");
    }
    next_all_ = next_mission_speed_;
    next_all_.insert(next_all_.end(), next_mission_speed_tuned_.begin(), next_mission_speed_tuned_.end());
    if (curve_zones_.size() % 2 != 0) {
      throw std::runtime_error("curve_zones 는 [시작, 끝] 쌍이어야 한다");
    }
    // 곡선 구간마다 경로를 잃어도 돌지 (1) 아닌지 (0). 비우면 모두 끔 (지금까지와 같음)
    curve_lost_turn_ = declare_parameter<std::vector<int64_t>>("curve_lost_turn", std::vector<int64_t>{});
    if (!curve_lost_turn_.empty() && curve_lost_turn_.size() * 2 != curve_zones_.size()) {
      throw std::runtime_error("curve_lost_turn 은 curve_zones 쌍 수와 같아야 한다");
    }
    // 곡선 구간마다 속도 (11-18). 비우면 모두 curve_speed (지금까지와 같음)
    lost_straight_zone_ = declare_parameter<std::vector<double>>("lost_straight_zone", std::vector<double>{});
    test_blind_s_ = declare_parameter<std::vector<double>>("test_blind_s", std::vector<double>{});
    curve_zone_speeds_ = declare_parameter<std::vector<double>>("curve_zone_speeds", std::vector<double>{});
    if (!curve_zone_speeds_.empty() && curve_zone_speeds_.size() * 2 != curve_zones_.size()) {
      throw std::runtime_error("curve_zone_speeds 는 curve_zones 쌍 수와 같아야 한다");
    }
    // 곡선 구간마다 조향 배율 (11-18). 비우면 모두 curve_steer_scale
    curve_zone_conf_mins_ = declare_parameter<std::vector<double>>("curve_zone_conf_mins", std::vector<double>{});
    if (!curve_zone_conf_mins_.empty() && curve_zone_conf_mins_.size() * 2 != curve_zones_.size()) {
      throw std::runtime_error("curve_zone_conf_mins 는 curve_zones 쌍 수와 같아야 한다");
    }
    curve_zone_steer_scales_ = declare_parameter<std::vector<double>>("curve_zone_steer_scales", std::vector<double>{});
    if (!curve_zone_steer_scales_.empty() && curve_zone_steer_scales_.size() * 2 != curve_zones_.size()) {
      throw std::runtime_error("curve_zone_steer_scales 는 curve_zones 쌍 수와 같아야 한다");
    }
    mux_.lane().set_lost_conf_min(declare_parameter<double>("curve_lost_conf_min", 0.0));
    // 코너 보조 (11-16): 갈림길 합류 뒤 우코너, 라바콘 뒤 우코너 (corner_assist.hpp)
    {
      const auto fork = declare_parameter<std::vector<double>>("fork_corner", std::vector<double>{});
      const auto post = declare_parameter<std::vector<double>>("post_cones_corner", std::vector<double>{});
      const double give_up = declare_parameter<double>("corner_assist_give_up", 2.0);
      three_lane_from_ped_ = declare_parameter<double>("three_lane_from_ped", 90.0) * M_PI / 180.0;
      assist_k_on_ = declare_parameter<double>("corner_assist_k_on", 0.3);
      assist_radius_ = declare_parameter<double>("corner_assist_radius", 0.56);
      // 11-19 (사용자 요청): 라바콘 뒤 코너만 붙잡기 반지름을 따로 (도면 중심선 반지름). 0 이하면 corner_assist_radius
      post_radius_ = declare_parameter<double>("post_cones_corner_radius", 0.0);
      mux_.lane().set_assist_params(assist_k_on_, assist_radius_);
      auto make = [give_up](const std::vector<double> & v, const char * name, double & turn) {
        if (v.empty()) {return false;}
        if (v.size() != 3) {throw std::runtime_error(std::string(name) + " 는 [문 여는 거리, 늦을 때 거리, 회전 deg]");}
        turn = v[2] * M_PI / 180.0;
        return true;
      };
      fork_on_ = make(fork, "fork_corner", fork_turn_);
      post_on_ = make(post, "post_cones_corner", post_turn_);
      if (fork_on_) {fork_ = CornerAssist({fork[0], fork[1], give_up});}
      // 11-19 (사용자 요청): 갈림길 코너 붙잡기 중 조향각 상한 [rad]. 붙잡기 중에는 늘 조향 한계(0.50)에 붙어 있었다
      //   (arall_1119_105254·1118_185842). 0 이하면 끔. 라바콘 뒤 코너에는 안 쓴다
      fork_steer_max_ = declare_parameter<double>("fork_corner_steer_max", 0.0);
      if (post_on_) {post_ = CornerAssist({post[0], post[1], give_up});}
      // 11-19: 보행자 정지선 → 3차선 진입 코너를 odom 거리·IMU 방향만으로 (odom_turn.hpp). 빈 배열이면 끔 (예전처럼 차선 추종)
      const auto ped = declare_parameter<std::vector<double>>("ped_corner", std::vector<double>{});
      if (!ped.empty()) {
        if (ped.size() != 4) {throw std::runtime_error("ped_corner 는 [원호 시작 거리 m, 반지름 m, 다 돌 각 deg, 원호 전 진입 각 deg]");}
        ped_turn_ = OdomTurn({ped[0], ped[1], ped[2] * M_PI / 180.0, give_up, ped[3] * M_PI / 180.0});
        ped_turn_on_ = true;
      }
    }
    // 미션 → 차선 전환 (직접 운전 미션이 끝날 때 서서히)
    {
      HandoffConfig hc;
      const auto ids = declare_parameter<std::vector<int64_t>>("handoff_direct_missions", std::vector<int64_t>{4, 7, 8});
      hc.direct_missions.assign(ids.begin(), ids.end());
      hc.accel = declare_parameter<double>("handoff_accel", hc.accel);
      hc.t_min = declare_parameter<double>("handoff_t_min", hc.t_min);
      hc.t_max = declare_parameter<double>("handoff_t_max", hc.t_max);
      handoff_ = MissionHandoff(hc);
      sub_final_ = create_subscription<ackermann_msgs::msg::AckermannDrive>(
        declare_parameter<std::string>("final_cmd_topic", "/limo/ack_cmd"), 10,
        [this](ackermann_msgs::msg::AckermannDrive::ConstSharedPtr m) {
          handoff_.on_final_cmd(steady_now(), m->speed, m->steering_angle);
        });
    }
    sub_state_ = create_subscription<ar_msgs::msg::MissionState>(
      declare_parameter<std::string>("mission_state_topic"), 10,
      [this](ar_msgs::msg::MissionState::ConstSharedPtr m) {
        const bool drive = m->run_state == ar_msgs::msg::MissionState::RUN_DRIVING;
        if (drive != enabled_) {set_enabled(drive);}
        mux_.on_mission(m->mission_id, steady_now());
        on_mission_change(*m, drive);
        sample_ped_yaw(*m, drive);
        // 곡선 구간: 미션 진행 거리 s 가 [시작, 끝) 안이면 곡선 속도
        bool zone = false, lost_zone = false;
        double zone_speed = 0.0;   // 그 구간 속도 (curve_zone_speeds, 0 이면 curve_speed)
        double zone_scale = 0.0;   // 그 구간 조향 배율 (curve_zone_steer_scales, 0 이면 curve_steer_scale)
        double zone_conf = 0.0;    // 그 구간 신뢰도 기준 (curve_zone_conf_mins, 0 이면 curve_conf_min)
        for (size_t i = 0; i + 1 < curve_zones_.size(); i += 2) {
          const bool in = m->s >= curve_zones_[i] && m->s < curve_zones_[i + 1];
          zone = zone || in;
          lost_zone = lost_zone || (in && i / 2 < curve_lost_turn_.size() && curve_lost_turn_[i / 2] != 0);
          if (in && i / 2 < curve_zone_speeds_.size()) {zone_speed = curve_zone_speeds_[i / 2];}
          if (in && i / 2 < curve_zone_steer_scales_.size()) {zone_scale = curve_zone_steer_scales_[i / 2];}
          if (in && i / 2 < curve_zone_conf_mins_.size()) {zone_conf = curve_zone_conf_mins_[i / 2];}
        }
        zone = zone && drive;
        lost_zone = lost_zone && drive;
        if (zone != mux_.lane().curve_zone()) {
          RCLCPP_INFO(get_logger(), "곡선 구간 %s: s=%.2f%s", zone ? "들어감" : "나옴", m->s,
            zone && zone_speed > 0.0 ? (", 속도 " + std::to_string(zone_speed).substr(0, 4)).c_str() : "");
        }
        mux_.lane().set_curve_zone(zone, zone_speed, zone_scale, zone_conf);
        course_s_ = m->s;
        const bool keep = drive && lost_straight_zone_.size() == 2 && m->s >= lost_straight_zone_[0] &&
          m->s < lost_straight_zone_[1];
        if (keep != mux_.lane().lost_straight_zone()) {
          RCLCPP_INFO(get_logger(), "경로가 끊겨도 직진 구간 %s: s=%.2f", keep ? "들어감" : "나옴", m->s);
          mux_.lane().set_lost_straight_zone(keep);
        }
        if (lost_zone != mux_.lane().lost_turn_zone()) {
          RCLCPP_INFO(get_logger(), "경로를 잃어도 돌기 %s: s=%.2f", lost_zone ? "켬" : "끔", m->s);
          mux_.lane().set_lost_turn_zone(lost_zone);
        }
        // 다음 미션이 표에 있으면 그 미션 속도로 미리 맞춘다. 앞 미션(예: M3 보행자) 중에도 걸어 둔다:
        // 미션 밖에서만 걸면 앞 미션이 끝나는 순간 차선 명령이 곡선 속도(0.81)로 넘어갔다가 0.3 으로 줄었다 (11-15 22:17 bag)
        const double cap = mission_speed_cap(next_all_, mission_speed_, m->mission_id, m->next_mission_id, drive);
        // 지금 미션 상한(M2 갈림길 0.5)·갈림길과 같게 맞출 다음 미션(라바콘 끝 → M1 신호등)이면 따로 맞춘 가감,
        // 아니면(다음 미션 0.3) 기본 가감
        const bool cur_cap = mission_speed_cap(next_mission_speed_tuned_, mission_speed_, m->mission_id, m->next_mission_id, drive) > 0.0;
        const auto & lcfg = mux_.lane().config();
        mux_.lane().set_cap_tuning(cur_cap ? mission_Ld_delta_ : lcfg.speed_cap_Ld_delta, cur_cap ? mission_steer_delta_ : 0.0);
        mux_.lane().set_cap_ld(cur_cap ? mission_Ld_abs_ : 0.0);
        if (cap != mux_.lane().speed_cap()) {
          RCLCPP_INFO(get_logger(), "미션 속도 상한 (지금 %u, 다음 %u): %s (s=%.2f)", m->mission_id, m->next_mission_id,
            cap > 0.0 ? (std::to_string(cap) + " m/s").c_str() : "끔", m->s);
          mux_.lane().set_speed_cap(cap);
        }
        // 직접 운전 미션(주차·3차선·라바콘)이 끝난 순간: 차선 추종기를 실제 출발점으로 다시 맞추고 전환 구간 시작
        if (handoff_.on_mission(steady_now(), m->mission_id, drive, mux_.lane().target_speed())) {
          const auto st = handoff_.start();
          const auto & lc = mux_.lane().config();
          const double omega = st.v * std::tan(st.steer / mux_.lane().steer_scale()) / lc.wheelbase;
          mux_.lane().reset_corner();
          mux_.lane().seed_motion(st.v, omega);
          RCLCPP_INFO(get_logger(), "직접 운전 미션 끝: 전환 %.2f s (출발 %.2f m/s·조향 %+.2f → 목표 %.2f m/s)",
            handoff_.duration(), st.v, st.steer, mux_.lane().target_speed());
        }
      });
    pub_cmd_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(
      declare_parameter<std::string>("cmd_topic"), 10);
    pub_status_ = create_publisher<ar_msgs::msg::LaneFollowerStatus>(
      declare_parameter<std::string>("status_topic"), 10);
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {return apply_runtime_params(mux_, ps);});
    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this] {tick();});
    RCLCPP_INFO(get_logger(), "lane_follower(control) 시작: 입력 %s, 미션 상태 RUN_DRIVING 이면 주행 (출발: /ar/start)",
      input_mode == "plan_path" ? plan_topic.c_str() : path_topic.c_str());
  }

  ~LaneFollowerNode() override
  {
    if (log_) {std::fclose(log_);}
  }

  // 종료 직전: 정지 명령 (바로 끝내면 전송 전에 끊긴다)
  void send_stop()
  {
    for (int i = 0; i < 3; ++i) {
      send(0.0, 0.0);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

private:
  FollowerConfig declare_config()
  {
    auto d = [this](const char * n) {return declare_parameter<double>(n);};
    FollowerConfig c;
    c.v_max = d("v_max");
    c.k_gain = d("k_gain");
    c.steer_scale = d("steer_scale");
    c.lookahead = d("lookahead");
    c.Ld_min = d("Ld_min");
    c.Ld_max = d("Ld_max");
    c.conf_min = d("conf_min");
    c.stale_time = d("stale_time");
    c.hold_time = d("hold_time");
    c.k_on = d("k_on");
    c.on_ticks = declare_parameter<int>("on_ticks");
    c.latch_radius = d("latch_radius");
    c.k_straight = d("k_straight");
    c.off_ticks = declare_parameter<int>("off_ticks");
    c.lost_turn_max = d("lost_turn_max");
    c.v_min_ratio = d("v_min_ratio");
    c.a_max = d("a_max");
    c.d_max = d("d_max");
    c.k_max = d("k_max");
    c.dk_max = d("dk_max");
    c.wheelbase = d("wheelbase");
    c.steer_max = d("steer_max");
    c.yaw_damp = d("yaw_damp");
    c.yaw_damp_v_min = d("yaw_damp_v_min");
    c.curve_speed = d("curve_speed");
    c.curve_Ld = d("curve_Ld");
    c.curve_k_gain = d("curve_k_gain");
    c.curve_steer_scale = d("curve_steer_scale");
    c.speed_cap_Ld_delta = d("speed_cap_Ld_delta");
    c.curve_conf_min = declare_parameter<double>("curve_conf_min", 0.0);
    c.curve_lost_radius = declare_parameter<double>("curve_lost_radius", 0.0);
    c.curve_lost_stale = declare_parameter<double>("curve_lost_stale", 0.0);
    c.straight_lost_dist = declare_parameter<double>("straight_lost_dist", 0.0);
    // 속도별 조향 모델 (#28): yaml 의 v_max 가 low_speed.v_upto 이하면 저속 값으로 바꾼다
    LowSpeedModel low;
    low.v_upto = d("low_speed.v_upto");
    low.lookahead = d("low_speed.lookahead");
    low.k_gain = d("low_speed.k_gain");
    low.steer_scale = d("low_speed.steer_scale");
    const bool is_low = c.v_max <= low.v_upto;
    c = apply_speed_model(c, low);
    RCLCPP_INFO(get_logger(), "조향 모델: v_max %.2f → %s (Ld %.2f~%.2f, k_gain %.2f, steer_scale %.2f)", c.v_max,
      is_low ? "저속(라바콘 값, 곡선 로직 끔)" : "평소(차선 값, 곡선 로직 켬)", c.Ld_min, c.Ld_max, c.k_gain, c.steer_scale);
    return c;
  }

  // 미션 경로 프로파일: profiles 이름 목록 + profiles.<이름>.speed, lookahead, k_gain ... (ar_path_tracker 값)
  std::map<std::string, ar_path_tracker::TrackerConfig> declare_profiles()
  {
    std::map<std::string, ar_path_tracker::TrackerConfig> out;
    const auto names = declare_parameter<std::vector<std::string>>("profiles", std::vector<std::string>{});
    for (const auto & n : names) {
      if (n.empty()) {continue;}
      out[n] = ar_path_tracker::declare_tracker_config(*this, "profiles." + n + ".");
    }
    return out;
  }

  MuxConfig declare_mux_config()
  {
    MuxConfig c;
    c.flag_timeout = declare_parameter<double>("flag_timeout");
    c.slow_speed = declare_parameter<double>("slow_speed");
    c.state_timeout = declare_parameter<double>("state_timeout");
    return c;
  }

  void on_path(const LanePath & m)
  {
    const double wall = steady_now();
    const double t_img = stamp_sec(m.header.stamp);
    // 시험용: 이 s 구간에서는 경로를 못 받은 것으로 친다 (인지가 끊긴 상황을 연습장에서 만들 때만. 평소 빈 배열)
    if (test_blind_s_.size() == 2 && course_s_ >= test_blind_s_[0] && course_s_ < test_blind_s_[1]) {return;}
    std::vector<Point2> pts;
    for (size_t i = 0; i < m.x.size() && i < m.y.size(); ++i) {pts.push_back({m.x[i], m.y[i]});}
    const std::optional<Pose2D> pose_img = use_odom_ ? odom_.at(t_img) : std::nullopt;
    PlanInput in;
    in.pts = pts;
    in.profile = PlanInput::kLane;
    in.conf = m.conf;
    mux_.on_plan(in, pose_img, wall);
    lane_status(m.conf, m.source, m.width, offset_at(m.x, m.y, 0.3), wall, t_img);
  }

  // plan_switch 가 고른 경로 (차선이면 LanePath 와 같은 내용, 미션이면 profile_name 의 값으로 따라감)
  void on_plan(const PlanPath & m)
  {
    const double wall = steady_now();
    const double t_img = stamp_sec(m.header.stamp);
    PlanInput in;
    for (size_t i = 0; i < m.x.size() && i < m.y.size(); ++i) {in.pts.push_back({m.x[i], m.y[i]});}
    in.profile = m.profile == PlanPath::PROFILE_MISSION ? PlanInput::kMission : PlanInput::kLane;
    in.profile_name = m.profile_name;
    in.mission_id = m.mission_id;
    in.speed = m.speed;
    in.stop_at_end = m.stop_at_end;
    in.conf = m.conf;
    // 시험용: 이 s 구간에서는 차선 경로가 '없음'(점 0개, 신뢰도 0)으로 온 것으로 친다 (대회장에서 인지가 끊긴 모양 그대로)
    if (in.profile == PlanInput::kLane && test_blind_s_.size() == 2 && course_s_ >= test_blind_s_[0] &&
      course_s_ < test_blind_s_[1])
    {
      in.pts.clear();
      in.conf = 0.0;
    }
    in.world = m.header.frame_id == "odom";
    if (in.world && !use_odom_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "odom 프레임 경로인데 use_odom=false: 버림");
      return;
    }
    const std::optional<Pose2D> pose_img = (use_odom_ && !in.world) ? odom_.at(t_img) : std::nullopt;
    const size_t unknown = mux_.unknown_profiles();
    mux_.on_plan(in, pose_img, wall);
    if (mux_.unknown_profiles() != unknown) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "설정에 없는 프로파일 '%s' (미션 %u): 따라가지 않음",
        m.profile_name.c_str(), static_cast<unsigned>(m.mission_id));
    }
    if (in.profile == PlanInput::kLane) {
      lane_status(m.conf, m.source, m.width, offset_at(m.x, m.y, 0.3), wall, t_img);
    }
  }

  void lane_status(double conf, uint8_t source, double width, double offset, double wall, double t_img)
  {
    last_conf_ = conf;
    last_source_ = source;
    last_width_ = width;
    last_offset_ = offset;
    if (last_path_wall_ > 0.0) {
      const double inst = 1.0 / std::max(wall - last_path_wall_, 1e-3);
      fps_ = fps_ == 0.0 ? inst : 0.8 * fps_ + 0.2 * inst;
    }
    last_path_wall_ = wall;
    latency_ = now().seconds() - t_img;
  }

  // 경로 점 사이 선형 보간으로 x 앞의 횡위치
  static double offset_at(const std::vector<float> & px, const std::vector<float> & py, double x)
  {
    for (size_t i = 1; i < px.size() && i < py.size(); ++i) {
      if (px[i] >= x) {
        const double a = (x - px[i - 1]) / std::max<double>(px[i] - px[i - 1], 1e-6);
        return py[i - 1] + a * (py[i] - py[i - 1]);
      }
    }
    return py.empty() ? 0.0 : py.back();
  }

  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    double t = stamp_sec(m.header.stamp);
    if (t == 0.0) {t = now().seconds();}
    const auto & q = m.pose.pose.orientation;
    double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    v_now_ = m.twist.twist.linear.x;
    handoff_.on_speed(v_now_);
    const double ox = m.pose.pose.position.x, oy = m.pose.pose.position.y;
    const double ds = have_xy_ ? std::hypot(ox - last_x_, oy - last_y_) : 0.0;   // odom 이동 거리 (방향과 무관하게 믿을 만함)
    dist_ += ds;   // 누적 주행 거리 (코너 보조 거리 기준)
    have_xy_ = true;
    last_x_ = ox;
    last_y_ = oy;
    const bool was_active = imu_->active();
    if (const auto fused = imu_->fuse(yaw)) {
      yaw = *fused;
      if (!was_active) {
        RCLCPP_INFO(get_logger(), "IMU 요 사용 (바이어스 %+.4f rad/s)", imu_->bias());
        dr_x_ = ox;   // 이 순간 odom 위치에서 IMU 요로 위치를 쌓기 시작
        dr_y_ = oy;
      } else {
        // 11-16 지연 보상 버그 수정: odom 위치(x, y)는 odom 요로 쌓인 값인데 방향만 IMU 요로 바꿔 넣으면, odom 요가 IMU 와
        //   벌어진 만큼(오늘 bag 갈림길 약 90°) 지연 동안의 전진이 옆 이동으로 보여 경로가 옆으로 밀렸다 (0.5 m/s 약 5 cm,
        //   1.1 m/s 최대 약 10 cm, 주행 후반일수록 큼). odom 에서는 이동 거리만 받고 방향은 IMU 요로 위치를 직접 쌓는다
        const double sgn = v_now_ < 0.0 ? -1.0 : 1.0;
        dr_x_ += sgn * ds * std::cos(yaw);
        dr_y_ += sgn * ds * std::sin(yaw);
      }
      odom_.push(t, {dr_x_, dr_y_, yaw});
    } else {
      odom_.push(t, {ox, oy, yaw});   // IMU 바이어스 전(출발 전): odom 그대로
    }
  }

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    double t = stamp_sec(m.header.stamp);
    if (t == 0.0) {t = now().seconds();}
    imu_->on_imu(t, m.angular_velocity.z, !enabled_ && std::abs(v_now_) < 0.01);
    gz_sum_ += m.angular_velocity.z;
    ++gz_n_;
    gz_wall_ = steady_now();
  }

  // 지난 틱 이후 자이로 z 평균 − 바이어스 [rad/s]. 바이어스 학습 전이거나 IMU 가 끊겼으면 없음
  std::optional<double> yaw_rate(double wall)
  {
    if (gz_n_ > 0) {
      gz_avg_ = gz_sum_ / gz_n_;
      gz_sum_ = 0.0;
      gz_n_ = 0;
    }
    if (!imu_->ready() || wall - gz_wall_ > 0.2) {return std::nullopt;}
    return gz_avg_ - imu_->bias();
  }

  // 보행자(M3) 정지선에서 서 있는 동안 IMU 요 (차가 차로와 나란히 멈춰 있어 가장 정확한 기준)
  void sample_ped_yaw(const ar_msgs::msg::MissionState & m, bool drive)
  {
    if (m.mission_id != 3 || !drive || std::abs(v_now_) > 0.01 || !imu_->active()) {return;}
    const auto pose = odom_.latest();
    if (!pose) {return;}
    ped_sin_ += std::sin(pose->yaw);
    ped_cos_ += std::cos(pose->yaw);
    ++ped_n_;
  }

  // 코너 보조 시작·끝. 기준 방향 = 3차선 방향.
  //   11-16 15:30·15:40: 갈림길(M2) 시작 순간 차 방향을 3차선 방향으로 썼더니 그때 차가 아직 섬 쪽으로 꺾는 중이라 9°·31° 틀려
  //   라바콘 길보다 덜 돈 채 풀려 콘에 막혔다. 보행자 정지 방향 기준으로 신호등 길은 두 주행 모두 정확히 −270° (−270·−269) 였다.
  //   그래서 보행자(M3) 정지 중 요 평균 − three_lane_from_ped(90°) 를 3차선 방향으로 쓴다. 정지 기록이 없으면(up7 등) M2 시작 순간 요.
  //   갈림길 코너: 그 방향에서 fork_corner[2] 만큼 우회전하면 끝 (거리 기준도 M2 시작)
  //   라바콘 뒤 코너: 같은 3차선 방향에서 post_cones_corner[2] 만큼 (우회전 두 번). 거리 기준은 라바콘(M8)이 끝난 곳.
  //     라바콘이 끝 선이 아니라 대비 거리로 끝났으면 위치가 틀릴 수 있어 강제 시작은 하지 않는다 (경로 요구로만)
  void on_mission_change(const ar_msgs::msg::MissionState & m, bool drive)
  {
    const int id = m.mission_id;
    if (id == prev_mission_) {return;}
    const int prev = prev_mission_;
    prev_mission_ = id;
    const auto pose = odom_.latest();
    const bool yaw_ok = pose && imu_->active();
    if (prev == 2) {end_assist(fork_, "갈림길 코너", "미션 끝");}
    if (id != 0) {end_ped_turn("미션 바뀜");}
    if (prev == 3 && id == 0 && drive && ped_turn_on_) {
      if (!yaw_ok || ped_n_ < 20) {
        RCLCPP_WARN(get_logger(), "3차선 진입 odom 회전: %s → 차선 추종으로", !yaw_ok ? "IMU 요 없음" : "보행자 정지 방향 기록 없음");
      } else {
        const auto & pc = ped_turn_.config();
        ped_turn_.start(dist_, std::atan2(ped_sin_, ped_cos_));
        ped_arc_log_ = false;
        RCLCPP_INFO(get_logger(), "3차선 진입 odom 회전 시작: 보행자 정지 방향 %.1f deg, %.2f m 까지 서서히 %.1f deg, 그 뒤 반지름 "
          "%.2f m 로 %.0f deg 까지 (카메라 경로·신뢰도 안 씀)", std::atan2(ped_sin_, ped_cos_) * 180.0 / M_PI, pc.start,
          pc.pre * 180.0 / M_PI, pc.radius, pc.turn * 180.0 / M_PI);
      }
    }
    if (id != 0) {end_assist(post_, "라바콘 뒤 코너", "미션 바뀜");}
    if (id == 3) {
      ped_sin_ = ped_cos_ = 0.0;
      ped_n_ = 0;
    }
    if (id == 2 && drive) {
      yaw3_.reset();
      if (!yaw_ok) {
        RCLCPP_WARN(get_logger(), "코너 보조: IMU 요가 없어 끔 (갈림길·라바콘 뒤)");
        return;
      }
      const bool from_ped = ped_n_ >= 20;   // 20 Hz 로 1 s 이상 서 있었음
      yaw3_ = from_ped ? wrap(std::atan2(ped_sin_, ped_cos_) - three_lane_from_ped_) : pose->yaw;
      if (fork_on_) {
        fork_.start(dist_, wrap(*yaw3_ - fork_turn_), true);
        RCLCPP_INFO(get_logger(), "갈림길 코너 보조 대기: 3차선 방향 %.1f deg (%s, 지금 차와 %+.0f deg), 우회전 %.0f deg",
          *yaw3_ * 180.0 / M_PI, from_ped ? "보행자 정지 방향 기준" : "보행자 정지 기록 없음: 지금 방향",
          wrap(*yaw3_ - pose->yaw) * 180.0 / M_PI, fork_turn_ * 180.0 / M_PI);
      }
    }
    if (prev == 8 && id == 0 && drive && post_on_ && yaw3_ && yaw_ok) {
      const bool by_line = m.last_transition == "line";
      post_.start(dist_, wrap(*yaw3_ - post_turn_), by_line);
      RCLCPP_INFO(get_logger(), "라바콘 뒤 코너 보조 대기 (라바콘 끝: %s%s), 남은 우회전 %.0f deg", m.last_transition.c_str(),
        by_line ? "" : " → 강제 시작 안 함", post_.remaining(pose->yaw) * 180.0 / M_PI);
    }
  }

  void end_assist(CornerAssist & c, const char * name, const char * why)
  {
    if (!c.active()) {return;}
    c.stop(why);
    RCLCPP_INFO(get_logger(), "%s 보조 끝: %s", name, why);
  }

  void end_ped_turn(const char * why)
  {
    if (!ped_turn_.active()) {return;}
    const auto pose = odom_.latest();
    ped_turn_.stop(why);
    mux_.lane().set_odom_turn(std::nullopt);
    RCLCPP_INFO(get_logger(), "3차선 진입 odom 회전 끝: %s (출발 뒤 %.2f m, 돈 각 %.1f deg)", why, ped_turn_.traveled(dist_),
      pose ? ped_turn_.turned(pose->yaw) * 180.0 / M_PI : 0.0);
  }

  // 매 틱: odom 회전 곡률을 차선 추종기에 준다 (IMU 요가 끊기면 그만두고 차선 추종으로)
  void update_ped_turn()
  {
    if (!ped_turn_.active()) {return;}
    const auto pose = odom_.latest();
    if (!pose || !imu_->active()) {
      end_ped_turn("IMU 요 끊김");
      return;
    }
    const double d = ped_turn_.traveled(dist_);
    const auto k = ped_turn_.update(dist_, pose->yaw, v_now_);
    if (!k) {
      RCLCPP_INFO(get_logger(), "3차선 진입 odom 회전 끝: %s (출발 뒤 %.2f m, 돈 각 %.1f deg)", ped_turn_.why().c_str(), d,
        ped_turn_.turned(pose->yaw) * 180.0 / M_PI);
    }
    const bool arc = d >= ped_turn_.config().start;
    if (k && arc != ped_arc_log_) {
      ped_arc_log_ = arc;
      if (arc) {RCLCPP_INFO(get_logger(), "3차선 진입 odom 회전: 원호 시작 (출발 뒤 %.2f m, 돈 각 %.1f deg)", d, ped_turn_.turned(pose->yaw) * 180.0 / M_PI);}
    }
    mux_.lane().set_odom_turn(k);
  }

  // 매 틱: 켜진 코너 보조의 armed·force 를 차선 추종기에 알린다
  void update_assist()
  {
    const auto pose = odom_.latest();
    CornerAssist * c = fork_.active() ? &fork_ : post_.active() ? &post_ : nullptr;
    const char * name = c == &fork_ ? "갈림길 코너" : "라바콘 뒤 코너";
    if (c) {assist_last_ = c;}
    CornerAssist::Out o;
    if (c && pose && imu_->active()) {
      o = c->update(dist_, pose->yaw);
      if (!c->active()) {
        RCLCPP_INFO(get_logger(), "%s 보조 끝: %s (%.2f m, 남은 %.0f deg)", name, c->why().c_str(),
          c->traveled(dist_), c->remaining(pose->yaw) * 180.0 / M_PI);
      }
    }
    if (c) {mux_.lane().set_assist_params(assist_k_on_, c == &post_ && post_radius_ > 0.0 ? post_radius_ : assist_radius_);}
    mux_.lane().set_assist(o.armed, o.force);
    if (o.armed != assist_armed_log_) {
      assist_armed_log_ = o.armed;
      if (o.armed && c) {RCLCPP_INFO(get_logger(), "%s 보조: 문 열림 (%.2f m)", name, c->traveled(dist_));}
    }
  }

  void set_enabled(bool on)
  {
    if (!on) {
      end_assist(fork_, "갈림길 코너", "정지");
      end_assist(post_, "라바콘 뒤 코너", "정지");
      end_ped_turn("정지");
      ped_arc_log_ = false;
      yaw3_.reset();
      prev_mission_ = -1;
      ped_sin_ = ped_cos_ = 0.0;
      ped_n_ = 0;
    }
    if (enabled_ && !on) {send(0.0, 0.0);}
    enabled_ = on;
    mux_.reset_motion();
    RCLCPP_INFO(get_logger(), "enabled=%s", on ? "true" : "false");
  }

  void send(double v, double steer)
  {
    ackermann_msgs::msg::AckermannDrive m;
    m.speed = static_cast<float>(v);
    m.steering_angle = static_cast<float>(steer);
    pub_cmd_->publish(m);
  }

  void tick()
  {
    const double wall = steady_now();
    MuxOutput o;
    o.cmd.mode = Mode::kStop;
    if (enabled_) {
      update_assist();
      update_ped_turn();
      const bool was_on = mux_.lane().assist_on();
      o = mux_.step(wall, use_odom_ ? odom_.latest() : std::nullopt, dt_, yaw_rate(wall));
      if (mux_.lane().assist_on() != was_on) {
        const auto pose = odom_.latest();
        const CornerAssist & c = assist_last_ == &fork_ ? fork_ : post_;   // 방금 끝난 보조도 그 이름으로
        RCLCPP_INFO(get_logger(), "%s 보조: 붙잡기 %s (%.2f m, 남은 %.0f deg)", assist_last_ == &fork_ ? "갈림길 코너" : "라바콘 뒤 코너",
          was_on ? "풀림" : "시작", c.traveled(dist_), pose ? c.remaining(pose->yaw) * 180.0 / M_PI : 0.0);
      }
      // 코너 보조로 돌기 시작하면 라바콘 직후 조향 섞기를 멈춘다 (섞는 동안 덜 꺾어 늦어진다)
      if (mux_.lane().assist_on()) {handoff_.cancel();}
      handoff_.apply(wall, o.speed, o.steering_angle);   // 직접 운전 미션 직후 전환 구간이면 서서히
      if (fork_steer_max_ > 0.0 && mux_.lane().assist_on() && assist_last_ == &fork_) {   // 갈림길 코너 붙잡기 중 조향 상한
        o.steering_angle = std::clamp(o.steering_angle, -fork_steer_max_, fork_steer_max_);
      }
      send(o.speed, o.steering_angle);   // 미션 상태가 끊겼으면 0 (매 틱)
      if (o.state_lost) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "미션 상태(%s)가 %.1f s 넘게 안 옴: 정지 (미션 매니저 확인)",
          sub_state_->get_topic_name(), mux_.config().state_timeout);
      }
    }
    if (wall - last_status_wall_ >= 0.2) {
      last_status_wall_ = wall;
      publish_status(o);
    }
  }

  void publish_status(const MuxOutput & o)
  {
    const Command & cmd = o.cmd;
    ar_msgs::msg::LaneFollowerStatus s;
    s.header.stamp = now();
    s.enabled = enabled_;
    s.mode = static_cast<uint8_t>(cmd.mode);
    s.source = last_source_;
    s.conf = last_conf_;
    s.offset = last_offset_;
    s.width = last_width_;
    s.speed = o.speed;
    s.steering_angle = o.steering_angle;
    s.lookahead = cmd.has_target ? cmd.lookahead : 0.0;
    s.target_x = cmd.target_x;
    s.target_y = cmd.target_y;
    s.latched = cmd.latched;
    s.imu_yaw = imu_->active();
    s.path_fps = fps_;
    s.latency_ms = latency_ * 1000.0;
    s.mission_path = mux_.mission();
    pub_status_->publish(s);
    if (log_) {
      // 주행 기록 JSON 줄 (옛 autorace_control 과 같은 키 + mission: 미션 경로 중이면 conf~latency 는 마지막 차선 값)
      const double t_wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
      std::fprintf(log_,
        "{\"t\": %.2f, \"enabled\": %s, \"mode\": \"%s\", \"conf\": %.2f, \"src\": \"%s\", \"offset_m\": %.3f, "
        "\"width_m\": %.3f, \"v\": %.3f, \"w\": %.3f, \"steer\": %.3f, \"latched\": %s, \"imu\": %s, "
        "\"fps\": %.1f, \"latency_ms\": %.0f, \"mission\": %s}\n",
        t_wall, enabled_ ? "true" : "false", mode_name(cmd.mode), last_conf_, source_name(last_source_), last_offset_,
        last_width_, o.speed, cmd.omega, s.steering_angle, cmd.latched ? "true" : "false",
        imu_->active() ? "true" : "false", fps_, latency_ * 1000.0, s.mission_path ? "true" : "false");
      std::fflush(log_);
    }
  }

  ControlMux mux_;
  OdomBuffer odom_;
  std::unique_ptr<ImuYaw> imu_;
  double gz_sum_ = 0.0, gz_avg_ = 0.0, gz_wall_ = -1e9;   // 요레이트 감쇠용 자이로 평균
  int gz_n_ = 0;
  bool enabled_ = false, use_odom_ = true;
  double dt_ = 0.05, v_now_ = 0.0;
  double last_conf_ = 0.0, last_width_ = 0.0, last_offset_ = 0.0;
  uint8_t last_source_ = LanePath::SOURCE_NONE;
  double fps_ = 0.0, latency_ = 0.0, last_path_wall_ = 0.0, last_status_wall_ = 0.0;
  std::FILE * log_ = nullptr;
  rclcpp::Subscription<LanePath>::SharedPtr sub_path_;
  rclcpp::Subscription<PlanPath>::SharedPtr sub_plan_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_stop_, sub_slow_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr sub_state_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDrive>::SharedPtr sub_final_;
  MissionHandoff handoff_{HandoffConfig{}};
  // 코너 보조 (11-16)
  CornerAssist fork_, post_;
  OdomTurn ped_turn_;   // 보행자 정지선 → 3차선 진입 코너 odom 회전 (11-19)
  bool ped_turn_on_ = false, ped_arc_log_ = false;
  const CornerAssist * assist_last_ = nullptr;   // 마지막으로 켜져 있던 보조 (로그 이름)
  bool fork_on_ = false, post_on_ = false, assist_armed_log_ = false, have_xy_ = false;
  double assist_k_on_ = 0.3, assist_radius_ = 0.56, post_radius_ = 0.0;   // 코너 보조 시작 곡률·붙잡기 반지름 (라바콘 뒤는 따로)
  double fork_steer_max_ = 0.0;   // 갈림길 코너 붙잡기 중 조향각 상한 [rad] (0 이하면 끔)
  double fork_turn_ = 0.0, post_turn_ = 0.0;   // 3차선 방향 기준 우회전 [rad]
  double dist_ = 0.0, last_x_ = 0.0, last_y_ = 0.0;   // odom 누적 주행 거리 [m]
  double dr_x_ = 0.0, dr_y_ = 0.0;   // IMU 요 + odom 이동 거리로 쌓은 위치 (지연 보상용 포즈, odom 좌표와 다를 수 있다)
  std::optional<double> yaw3_;                 // 3차선 방향 IMU 요 (보행자 정지 방향 − 90°, 없으면 갈림길 시작 순간)
  double ped_sin_ = 0.0, ped_cos_ = 0.0, three_lane_from_ped_ = M_PI / 2.0;
  int ped_n_ = 0;
  int prev_mission_ = -1;
  std::vector<double> curve_zones_;
  std::vector<int64_t> curve_lost_turn_;
  std::vector<double> curve_zone_speeds_;
  std::vector<double> lost_straight_zone_, test_blind_s_;   // [시작, 끝] 진행 거리 s [m]
  double course_s_ = 0.0;
  std::vector<double> curve_zone_steer_scales_;
  std::vector<double> curve_zone_conf_mins_;
  std::vector<double> next_mission_speed_;
  std::vector<double> mission_speed_;
  std::vector<double> next_mission_speed_tuned_;   // [미션 번호, 속도, ...]: next_mission_speed 와 같되 전방주시·조향은 갈림길 가감
  std::vector<double> next_all_;                   // next_mission_speed + next_mission_speed_tuned
  double mission_Ld_abs_ = 0.0;   // 0.5 m/s 상한 중 전방주시 고정값 (0 = 끔, mission_speed_Ld)
  double mission_Ld_delta_ = -0.30, mission_steer_delta_ = -0.05;   // 지금 미션 상한 중 전방주시·조향 배율 가감   // [미션 번호, 속도, ...]: 지금 미션이 이것이면 그 속도 상한   // [미션 번호, 속도, ...]: 미션 밖에서 다음 미션이 이것이면 그 속도 상한   // 곡선 구간 [시작, 끝, 시작, 끝, ...] (미션 진행 거리 s) [m]
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr pub_cmd_;
  rclcpp::Publisher<ar_msgs::msg::LaneFollowerStatus>::SharedPtr pub_status_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  // 기본 SIGINT 처리는 컨텍스트를 먼저 닫아 종료 정지 명령이 안 나간다 → 직접 처리
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_quit = true;});
  std::signal(SIGTERM, [](int) {g_quit = true;});
  auto node = std::make_shared<LaneFollowerNode>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !g_quit) {
    exec.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  node->send_stop();
  rclcpp::shutdown();
  return 0;
}
