// T자 주차 미션 노드 (미션 4, MISSION 모드). 판단은 ParkingMission·GroundVision (ROS 없음),
// 여기서는 토픽 연결만 한다. 출력은 /ar/cmd/parking (ar_cmd_switch 가 미션 4 일 때만 차로 보냄).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "ar_parking/front_guard.hpp"
#include "ar_parking/ground_vision.hpp"
#include "ar_parking/gyro_bias.hpp"
#include "ar_ground_vision/mask_pair.hpp"
#include "ar_parking/parking_mission.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/imgcodecs.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace ar_parking
{

class ParkingNode : public rclcpp::Node
{
  using MaskPtr = sensor_msgs::msg::Image::ConstSharedPtr;

public:
  ParkingNode()
  : rclcpp::Node("parking")
  {
    ParkingConfig c;
    c.mission_id = static_cast<uint8_t>(declare_parameter("mission_id", 4));
    c.map.target_col = static_cast<int>(declare_parameter("target_col", 2));
    c.map.extra_lines = declare_parameter("map_extra_lines", c.map.extra_lines);
    c.l_eff = declare_parameter("l_eff", c.l_eff);
    c.steer_max = declare_parameter("steer_max", c.steer_max);
    c.front = declare_parameter("body_front", c.front);
    c.rear = declare_parameter("body_rear", c.rear);
    c.half_width = declare_parameter("body_half_width", c.half_width);
    c.radius_plan = declare_parameter("radius_plan", c.radius_plan);
    c.lane_offset = declare_parameter("lane_offset", c.lane_offset);
    c.shift_len = declare_parameter("shift_len", c.shift_len);
    c.goal_dx = declare_parameter("goal_dx", c.goal_dx);
    c.min_shift_len = declare_parameter("min_shift_len", c.min_shift_len);
    c.v_approach = declare_parameter("v_approach", c.v_approach);
    c.v_track = declare_parameter("v_track", c.v_track);
    c.v_corridor = declare_parameter("v_corridor", c.v_track);   // 기본은 v_track 과 같게
    c.a_dec = declare_parameter("a_dec", c.a_dec);
    c.turn_slow_margin = declare_parameter("turn_slow_margin", c.turn_slow_margin);
    c.v_final = declare_parameter("v_final", c.v_final);
    c.final_dist = declare_parameter("final_dist", c.final_dist);
    c.stop_lead = declare_parameter("stop_lead", c.stop_lead);
    c.k_lat = declare_parameter("k_lat", c.k_lat);
    c.k_head = declare_parameter("k_head", c.k_head);
    c.latency = declare_parameter("latency", c.latency);
    c.use_map_match = declare_parameter("use_map_match", c.use_map_match);
    c.vision_gain = declare_parameter("vision_gain", c.vision_gain);
    c.anchor_x_offset = declare_parameter("anchor_x_offset", c.anchor_x_offset);
    c.fallback_x = declare_parameter("fallback_x", c.fallback_x);
    c.fallback_consec = static_cast<int>(declare_parameter("fallback_consec", c.fallback_consec));
    c.fallback_agree = declare_parameter("fallback_agree", c.fallback_agree);
    c.fallback_odom_tol = declare_parameter("fallback_odom_tol", c.fallback_odom_tol);
    c.fallback_cell_period = declare_parameter("fallback_cell_period", c.fallback_cell_period);
    c.fallback_ambig_ratio = declare_parameter("fallback_ambig_ratio", c.fallback_ambig_ratio);
    c.search_dist = declare_parameter("search_dist", c.search_dist);
    c.max_lat_error = declare_parameter("max_lat_error", c.max_lat_error);
    c.timeout = declare_parameter("timeout", c.timeout);
    c.match.gate = declare_parameter("match_gate", c.match.gate);
    c.match.min_inliers = static_cast<int>(declare_parameter("match_min_inliers", c.match.min_inliers));
    c.vision_budget_xy = declare_parameter("vision_budget_xy", c.vision_budget_xy);
    c.vision_budget_yaw = declare_parameter("vision_budget_yaw", c.vision_budget_yaw);
    c.vision_info_full_x = declare_parameter("vision_info_full_x", c.vision_info_full_x);
    c.vision_info_zero_x = declare_parameter("vision_info_zero_x", c.vision_info_zero_x);
    c.vision_info_full_y = declare_parameter("vision_info_full_y", c.vision_info_full_y);
    c.vision_info_zero_y = declare_parameter("vision_info_zero_y", c.vision_info_zero_y);
    c.vision_info_full_yaw = declare_parameter("vision_info_full_yaw", c.vision_info_full_yaw);
    c.vision_info_zero_yaw = declare_parameter("vision_info_zero_yaw", c.vision_info_zero_yaw);
    c.consec_window = declare_parameter("consec_window", c.consec_window);
    c.reanchor_tol = declare_parameter("reanchor_tol", c.reanchor_tol);
    c.reanchor_consec = static_cast<int>(declare_parameter("reanchor_consec", c.reanchor_consec));
    c.reanchor_agree = declare_parameter("reanchor_agree", c.reanchor_agree);
    c.reanchor_before_start = declare_parameter("reanchor_before_start", c.reanchor_before_start);
    c.anchor_x_max = declare_parameter("anchor_x_max", c.anchor_x_max);
    c.anchor_near_max = declare_parameter("anchor_near_max", c.anchor_near_max);
    c.anchor_near_min = declare_parameter("anchor_near_min", c.anchor_near_min);
    c.anchor_near_consec = static_cast<int>(declare_parameter("anchor_near_consec", c.anchor_near_consec));
    c.anchor_near_agree = declare_parameter("anchor_near_agree", c.anchor_near_agree);
    c.guard_enabled = declare_parameter("guard_enabled", c.guard_enabled);
    c.guard_near_goal = declare_parameter("guard_near_goal", c.guard_near_goal);
    gp_.lidar_x = declare_parameter("lidar_x", gp_.lidar_x);
    gp_.lidar_y = declare_parameter("lidar_y", gp_.lidar_y);
    gp_.lidar_yaw_deg = declare_parameter("lidar_yaw_deg", gp_.lidar_yaw_deg);
    gp_.stop_gap = declare_parameter("guard_stop_gap", gp_.stop_gap);
    gp_.side_margin = declare_parameter("guard_side_margin", gp_.side_margin);
    gp_.min_points = static_cast<int>(declare_parameter("guard_min_points", gp_.min_points));
    gp_.front = c.front;
    gp_.half_width = c.half_width;
    // ── 빈 칸 찾기 (auto_col): 원본 스캔으로 1행의 빈 열을 정한다. 문턱은 초안 (bag 으로 보정) ──
    c.auto_col = declare_parameter("auto_col", c.auto_col);
    c.default_col = static_cast<int>(declare_parameter("default_col", c.default_col));
    c.scan_timeout = declare_parameter("scan_timeout", c.scan_timeout);
    c.scan.lidar_x = gp_.lidar_x;          // 장착값은 앞 막힘과 같은 것을 쓴다
    c.scan.lidar_y = gp_.lidar_y;
    c.scan.lidar_yaw_deg = gp_.lidar_yaw_deg;
    c.scan.cell_inset = declare_parameter("cell_inset", c.scan.cell_inset);
    c.scan.judge_range = declare_parameter("cell_judge_range", c.scan.judge_range);
    c.scan.through_len = declare_parameter("cell_through_len", c.scan.through_len);
    c.scan.cluster_dist = declare_parameter("cell_cluster_dist", c.scan.cluster_dist);
    c.scan.min_pts = static_cast<int>(declare_parameter("cell_min_pts", c.scan.min_pts));
    c.scan.blocked_ratio = declare_parameter("cell_blocked_ratio", c.scan.blocked_ratio);
    c.scan.blocked_consec = static_cast<int>(declare_parameter("cell_blocked_consec", c.scan.blocked_consec));
    c.scan.free_ratio = declare_parameter("cell_free_ratio", c.scan.free_ratio);
    c.scan.free_min_scans = static_cast<int>(declare_parameter("cell_free_min_scans", c.scan.free_min_scans));
    c.goal_shift.range = declare_parameter("goal_shift_range", c.goal_shift.range);
    c.goal_shift.step = declare_parameter("goal_shift_step", c.goal_shift.step);
    c.goal_shift.clear_ok = declare_parameter("goal_shift_clear_ok", c.goal_shift.clear_ok);
    auto_col_ = c.auto_col;
    mission_ = std::make_unique<ParkingMission>(c);   // radius_plan 이 칸에 안 맞으면 여기서 예외 → 노드 시작 안 함

    cam_.cam_x = declare_parameter("cam_x", cam_.cam_x);
    cam_.cam_y = declare_parameter("cam_y", cam_.cam_y);
    cam_.cam_h = declare_parameter("cam_height", cam_.cam_h);
    // pitch 는 내부값과 한 쌍 (cy↔pitch 축퇴). source 를 읽은 뒤 맞는 쪽을 cam_.pitch_deg 로 넣는다 (아래).
    pitch_topic_ = declare_parameter("cam_pitch_deg_topic", 6.5);
    pitch_yaml_ = declare_parameter("cam_pitch_deg_yaml", 5.6);
    vp_.tape_ratio = declare_parameter("tape_ratio", vp_.tape_ratio);
    vp_.tape_abs_min = declare_parameter("tape_abs_min", vp_.tape_abs_min);
    vp_.floor_percentile = declare_parameter("floor_percentile", vp_.floor_percentile);
    vp_.line_fill = declare_parameter("line_fill", vp_.line_fill);
    vp_.start_span_min = declare_parameter("start_span_min", vp_.start_span_min);
    vp_.start_center_half = declare_parameter("start_center_half", vp_.start_center_half);
    vp_.start_fill_min = declare_parameter("start_fill_min", vp_.start_fill_min);
    vp_.clear_before_max = declare_parameter("clear_before_max", vp_.clear_before_max);
    vision_period_ = 1.0 / declare_parameter("vision_rate_hz", 15.0);
    vision_min_hz_ = declare_parameter("vision_min_hz", 5.0);

    // 카메라 내부값 출처: "topic"(camera_info 공장값, 기본, 당시 실차와 같음) 또는 "yaml"(체커보드 교정값).
    // 최종 결정은 실차 타일 격자 정지 시험으로 (분석/fix_1112/보고서.md 4-2b). 그 전엔 당시와 같은 topic.
    intr_source_ = declare_parameter("camera_intrinsics_source", std::string("topic"));
    // pitch 를 내부값과 한 쌍으로 선택 (cy↔pitch 축퇴). 유효 pitch: 작업 14 타일·작업 15 bag d+s 일치
    // → 공장(topic) ≈ 6.5°, 체커보드(yaml) ≈ 5.6°. 4.4 는 0.75 m 한 거리 스티커 축퇴로 과소였음.
    cam_.pitch_deg = pitch_for_source(intr_source_, pitch_topic_, pitch_yaml_);
    cam_.fx = declare_parameter("cam_fx", cam_.fx);
    cam_.fy = declare_parameter("cam_fy", cam_.fy);
    cam_.cx = declare_parameter("cam_cx", cam_.cx);
    cam_.cy = declare_parameter("cam_cy", cam_.cy);
    cam_.width = static_cast<int>(declare_parameter("cam_width", cam_.width));
    cam_.height = static_cast<int>(declare_parameter("cam_height_px", cam_.height));
    const std::vector<double> dist = declare_parameter("cam_dist",
      std::vector<double>{cam_.d.begin(), cam_.d.begin() + 5});
    cam_.d.fill(0.0);
    for (size_t i = 0; i < dist.size() && i < cam_.d.size(); ++i) {cam_.d[i] = dist[i];}
    if (intr_source_ == "yaml") {
      vision_ = std::make_unique<GroundVision>(cam_, vp_);
      RCLCPP_INFO(get_logger(),
        "camera_intrinsics_source=yaml: 체커보드 내부값 + pitch %.2f° 사용 %dx%d fx=%.2f cy=%.2f → 바닥 투영표 생성 "
        "(camera_info 내부값은 무시; 영상 크기가 다르면 topic 으로 물러섬)",
        cam_.pitch_deg, cam_.width, cam_.height, cam_.fx, cam_.cy);
    } else {
      RCLCPP_INFO(get_logger(),
        "camera_intrinsics_source=topic: camera_info(공장) 내부값 + pitch %.2f° 사용", cam_.pitch_deg);
    }

    const std::string name = declare_parameter("mission_name", std::string("parking"));
    cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDrive>("/ar/cmd/" + name, 10);
    done_pub_ = create_publisher<std_msgs::msg::Bool>("/ar/mission/" + name + "/done", 10);
    debug_pub_ = create_publisher<std_msgs::msg::String>("~/debug", 10);

    state_sub_ = create_subscription<ar_msgs::msg::MissionState>(
      "/ar/mission_state", 10, [this](ar_msgs::msg::MissionState::SharedPtr m) {
        driving_ = m->run_state == ar_msgs::msg::MissionState::RUN_DRIVING;
        mission_->on_state(m->mission_id, m->next_mission_id, driving_);
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      declare_parameter("imu_topic", std::string("/imu")), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        gz_sum_ += m->angular_velocity.z;
        ++gz_n_;
        gz_last_ = m->angular_velocity.z;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter("odom_topic", std::string("/odom")), 50,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음"); on_odom(*m);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declare_parameter("scan_topic", std::string("/scan")), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(*m);});
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter("camera_info_topic", std::string("/camera/color/camera_info")), 10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {on_info(*m);});
    const std::string image_topic = declare_parameter("image_topic", std::string("/camera/color/image_raw"));
    // 영상 QoS: 밀린 프레임을 쌓지 않고 가장 최근 프레임만 처리하도록 depth 1 (SensorDataQoS = best_effort, 하지만
    // 기본 keep_last(5) 라 느릴 때 5장까지 큐에 쌓인다 — 작업 12 저녁 bag 처럼 처리가 밀리면 옛 프레임을 본다).
    const auto img_qos = rclcpp::SensorDataQoS().keep_last(1);
    // 칸 선·시작선 검출 방식. "mask": HybridNets 차선(ll)·흰 가로선(sl) 마스크 (ar_lane_perception, 대회장 조명에
    // 강함, 사용자 결정 2026-11-12). "brightness": 카메라 영상 밝기 문턱 (옛 방식, 어두운 장애물에 무너짐).
    tape_source_ = declare_parameter("tape_source", std::string("mask"));
    const bool compressed = declare_parameter("image_compressed", false);
    if (tape_source_ == "mask") {
      // ll·sl 은 같은 영상에서 잇달아 오므로 짝을 맞출 수 있게 2장까지 받는다
      const auto mask_qos = rclcpp::SensorDataQoS().keep_last(2);
      const std::string ll_topic = declare_parameter("ll_mask_topic", std::string("/ar/lane/ll_mask"));
      const std::string sl_topic = declare_parameter("sl_mask_topic", std::string("/ar/lane/sl_mask"));
      sl_mask_timeout_ = declare_parameter("sl_mask_timeout", sl_mask_timeout_);
      pairer_ = std::make_unique<ar_ground_vision::MaskPairer<MaskPtr>>(sl_mask_timeout_);
      mask_timeout_ = declare_parameter("mask_timeout", mask_timeout_);
      ll_sub_ = create_subscription<sensor_msgs::msg::Image>(ll_topic, mask_qos,
        [this](MaskPtr m) {on_mask(m, false);});
      sl_sub_ = create_subscription<sensor_msgs::msg::Image>(sl_topic, mask_qos,
        [this](MaskPtr m) {on_mask(m, true);});
      RCLCPP_INFO(get_logger(), "tape_source=mask: %s + %s (HybridNets) 로 칸 선·시작선", ll_topic.c_str(),
        sl_topic.c_str());
    } else if (compressed) {
      cimg_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
        image_topic + "/compressed", img_qos,
        [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) {on_compressed(*m);});
    } else {
      img_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic, img_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_image(*m);});
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {on_timer();});
    if (auto_col_) {
      RCLCPP_INFO(
        get_logger(), "parking: 빈 칸 찾기 켬 (라이다로 1행 빈 열 결정, 스캔 없으면 %d열), R_plan %.2f m, 왼쪽 붙기 %.2f m",
        c.default_col, c.radius_plan, c.lane_offset);
    } else {
      RCLCPP_INFO(
        get_logger(), "parking: 1행 %d열, R_plan %.2f m, 왼쪽 붙기 %.2f m, 회전 시작 x=%.2f (시작선 기준)",
        c.map.target_col, c.radius_plan, c.lane_offset, mission_->path().turn_start_x());
    }
  }

private:
  double stamp_s(const builtin_interfaces::msg::Time & t)
  {
    const double s = t.sec + t.nanosec * 1e-9;
    return s > 0.0 ? s : now().seconds();
  }

  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    const double t = stamp_s(m.header.stamp);
    const double vx = m.twist.twist.linear.x;
    const double gz = gz_n_ > 0 ? gz_sum_ / gz_n_ : gz_last_;   // 지난 odom 이후 자이로 평균
    gz_sum_ = 0.0;
    gz_n_ = 0;
    if (last_odom_t_ > 0.0) {bias_.add(gz, vx, t - last_odom_t_);}   // 멈춰 있을 때만 쌓임
    last_odom_t_ = t;
    mission_->on_motion(t, vx, gz - bias_.bias());
  }

  void on_scan(const sensor_msgs::msg::LaserScan & m)
  {
    const GuardResult g = front_guard(m.ranges, m.angle_min, m.angle_increment, gp_);
    mission_->on_front(stamp_s(m.header.stamp), g.blocked, g.min_gap);
    mission_->on_scan(stamp_s(m.header.stamp), m.ranges, m.angle_min, m.angle_increment);   // auto_col 일 때만 씀
    if (g.blocked) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "[parking] 라이다: 앞범퍼 앞 %.3f m 에 물체 (%d점)",
        g.min_gap, g.points);
    }
  }

  void on_info(const sensor_msgs::msg::CameraInfo & m)
  {
    // "yaml" 출처면 camera_info 내부값을 쓰지 않는다 (vision_ 은 이미 체커보드 값으로 만들어 둠).
    if (intr_source_ == "yaml" || vision_ || m.k[0] <= 0.0) {return;}
    cam_.fx = m.k[0];
    cam_.fy = m.k[4];
    cam_.cx = m.k[2];
    cam_.cy = m.k[5];
    cam_.width = static_cast<int>(m.width);
    cam_.height = static_cast<int>(m.height);
    cam_.d.fill(0.0);
    for (size_t i = 0; i < m.d.size() && i < cam_.d.size(); ++i) {cam_.d[i] = m.d[i];}
    vision_ = std::make_unique<GroundVision>(cam_, vp_);
    RCLCPP_INFO(get_logger(), "camera_info %dx%d fx=%.1f → 바닥 투영표 생성 (source=topic)", cam_.width, cam_.height, cam_.fx);
  }

  // 영상 크기가 cam_width/height 와 다른가. yaml 출처에서 크기가 틀리면 topic 으로 물러선다.
  bool image_size_mismatch(int w, int h)
  {
    if (intr_source_ != "yaml" || (w == cam_.width && h == cam_.height)) {return false;}
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
      "영상 크기 %dx%d 가 체커보드 내부값 %dx%d 와 다름 → camera_info(topic) 내부값으로 물러섬",
      w, h, cam_.width, cam_.height);
    intr_source_ = "topic";
    cam_.pitch_deg = pitch_for_source(intr_source_, pitch_topic_, pitch_yaml_);   // pitch 도 내부값과 한 쌍으로
    vision_.reset();   // on_info 가 topic 값으로 다시 만들게
    return true;
  }

  bool vision_due(double t)
  {
    // 주차 미션이 가까울 때만, vision_rate_hz 로
    const auto ph = mission_->phase();
    if (!vision_ || (ph != ParkPhase::kApproach && ph != ParkPhase::kTrack)) {return false;}
    if (t - last_vision_t_ < vision_period_) {return false;}
    last_vision_t_ = t;
    return true;
  }

  // 최근 1 s 수신·처리 프레임 수 갱신 (영상 처리량 계측). ROS 시간(now()) 기준 (재생 시 sim time).
  void note_frame_received()
  {
    const double now_s = now().seconds();
    recv_times_.push_back(now_s);
    while (!recv_times_.empty() && recv_times_.front() < now_s - 1.0) {recv_times_.pop_front();}
  }
  void note_frame_processed(double proc_ms)
  {
    const double now_s = now().seconds();
    vision_proc_ms_ = proc_ms;
    proc_times_.push_back(now_s);
    while (!proc_times_.empty() && proc_times_.front() < now_s - 1.0) {proc_times_.pop_front();}
    // 미션 활성 중 처리율이 vision_min_hz 보다 낮으면 경고 (작업 12: 차선 모델 부하로 ~2.5 Hz 였다)
    const auto ph = mission_->phase();
    if (ph == ParkPhase::kApproach || ph == ParkPhase::kTrack) {
      if (static_cast<double>(proc_times_.size()) < vision_min_hz_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "[parking] 영상 처리율 %zu Hz < vision_min_hz %.1f (수신 %zu Hz, 마지막 처리 %.1f ms). "
          "차선 모델 등 자원 경합 의심 (작업 12 저녁 bag)",
          proc_times_.size(), vision_min_hz_, recv_times_.size(), vision_proc_ms_);
      }
    }
  }

  void on_image(const sensor_msgs::msg::Image & m)
  {
    note_frame_received();
    const double t = stamp_s(m.header.stamp);
    if (!vision_due(t)) {return;}
    if (image_size_mismatch(static_cast<int>(m.width), static_cast<int>(m.height))) {return;}
    if (!vision_) {return;}   // topic 으로 물러섰는데 아직 camera_info 가 안 옴
    PixelOrder order;
    if (m.encoding == "rgb8") {
      order = PixelOrder::kRGB;
    } else if (m.encoding == "bgr8") {
      order = PixelOrder::kBGR;
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "지원하지 않는 영상 형식 %s (rgb8/bgr8)", m.encoding.c_str());
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    const VisionObs ob = vision_->process(m.data.data(), static_cast<int>(m.width),
      static_cast<int>(m.height), static_cast<int>(m.step), order, t);
    mission_->on_vision(ob);
    const double proc_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    note_frame_processed(proc_ms);
  }

  void on_compressed(const sensor_msgs::msg::CompressedImage & m)
  {
    note_frame_received();
    const double t = stamp_s(m.header.stamp);
    if (!vision_due(t)) {return;}
    const auto t0 = std::chrono::steady_clock::now();
    const cv::Mat img = cv::imdecode(m.data, cv::IMREAD_COLOR);   // BGR
    if (img.empty()) {return;}
    if (image_size_mismatch(img.cols, img.rows)) {return;}
    if (!vision_) {return;}
    const VisionObs ob = vision_->process(img.data, img.cols, img.rows, static_cast<int>(img.step),
      PixelOrder::kBGR, t);
    mission_->on_vision(ob);
    const double proc_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    note_frame_processed(proc_ms);
  }

  // HybridNets 마스크 (mono8, 차선 노드가 영상 header 그대로 냄). ll·sl 짝이 맞으면 한 번 처리한다.
  void on_mask(const MaskPtr & m, bool is_sl)
  {
    if (m->encoding != "mono8") {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "마스크 형식 %s (mono8 이어야 함)", m->encoding.c_str());
      return;
    }
    const int64_t ns = static_cast<int64_t>(m->header.stamp.sec) * 1000000000LL + m->header.stamp.nanosec;
    const double now_s = now().seconds();
    last_mask_rx_ = now_s;
    if (first_mask_rx_ < 0.0) {first_mask_rx_ = now_s;}
    const auto p = is_sl ? pairer_->on_sl(m, ns, now_s) : pairer_->on_ll(m, ns, now_s);
    if (!p.ll) {return;}
    note_frame_received();
    // 시작 직후 첫 sl 이 ll 보다 늦게 오는 동안(sl_mask_timeout 이내)은 정상이라 경고하지 않는다
    if (!p.sl && now_s - first_mask_rx_ > sl_mask_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[parking] 흰 가로선 마스크(sl_mask)가 안 옴 → 차선 마스크만 씀 (시작선을 못 잡음). "
        "ar_lane_perception 엔진에 sl_prob 출력이 있는지 확인 (export_trt 다시)");
    }
    const double t = stamp_s(p.ll->header.stamp);
    if (!vision_due(t)) {return;}
    if (!vision_) {return;}   // camera_info 가 아직
    const auto & ll = *p.ll;
    if (p.sl && (p.sl->width != ll.width || p.sl->height != ll.height || p.sl->step != ll.step)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "ll·sl 마스크 크기가 다름 (%ux%u, %ux%u)",
        ll.width, ll.height, p.sl->width, p.sl->height);
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    const VisionObs ob = vision_->process_masks(ll.data.data(), p.sl ? p.sl->data.data() : nullptr,
      static_cast<int>(ll.width), static_cast<int>(ll.height), static_cast<int>(ll.step), t);
    mission_->on_vision(ob);
    const double proc_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    note_frame_processed(proc_ms);
  }

  void on_timer()
  {
    const ParkingOutput out = mission_->step(now().seconds());
    const auto ph = mission_->phase();
    if (tape_source_ == "mask" && (ph == ParkPhase::kApproach || ph == ParkPhase::kTrack) &&
      now().seconds() - last_mask_rx_ > mask_timeout_)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[parking] 차선 마스크가 %.1f s 넘게 안 옴 → 영상 보정 없음. ar_lane_perception 이 켜져 있는지 확인",
        mask_timeout_);
    }
    if (mission_->last_event() != last_event_) {
      last_event_ = mission_->last_event();
      RCLCPP_INFO(get_logger(), "[parking] %s", last_event_.c_str());
    }
    if (!out.active) {return;}   // 자기 미션일 때만 명령
    ackermann_msgs::msg::AckermannDrive cmd;
    cmd.speed = static_cast<float>(out.speed);
    cmd.steering_angle = static_cast<float>(out.steer);
    cmd_pub_->publish(cmd);
    if (out.done) {
      std_msgs::msg::Bool d;
      d.data = true;
      done_pub_->publish(d);
      const CellFit f = mission_->fit_now();
      const StopPoseReport sr = mission_->stop_report();
      RCLCPP_INFO(
        get_logger(),
        "[parking] done. 추정 모서리 여유 앞왼 %.3f 앞오른 %.3f 뒤왼 %.3f 뒤오른 %.3f m (밖 %d곳) | "
        "cx=%+.3f m dyaw=%+.1f deg dy=%+.3f m",
        f.margins[0], f.margins[1], f.margins[2], f.margins[3], f.corners_out, sr.cx, sr.dyaw, sr.dy);
    }
    const Pose2D p = mission_->pose();
    // 정합: 마지막 영상의 흰 점 수, 정합 성공 여부·맞은 점 수·보정량(50% 반영 전)·방향별 정보량, 마지막 성공 뒤 경과 [s]
    const MatchResult & mr = mission_->last_match();
    const double age = mission_->last_match_ok_time() > 0.0 ? now().seconds() - mission_->last_match_ok_time() : -1.0;
    const StopPoseReport sr = mission_->stop_report();
    char buf[560];
    std::snprintf(buf, sizeof(buf),
      "%s anchored=%d x=%.3f y=%.3f yaw=%.1f s=%.2f/%.2f lat=%.3f v=%.2f steer=%.3f | "
      "white=%d match=%d n=%d d=(%+.3f %+.3f %+.1f) info=(%.0f %.0f %.0f) age=%.2f | "
      "cx=%+.3f dyaw=%+.1f dy=%+.3f | vis_proc_ms=%.1f recv_hz=%zu proc_hz=%zu | gate=(%.2f %.2f %.2f)",
      to_string(mission_->phase()).c_str(), mission_->anchored(), p.x, p.y, p.yaw * 57.29577951308232,
      mission_->progress(), mission_->path().length(), mission_->lateral_error(), out.speed, out.steer,
      mission_->last_white_points(), mr.ok, mr.inliers, mr.delta.x, mr.delta.y, mr.delta.yaw * 57.29577951308232,
      mr.info[0], mr.info[1], mr.info[2], age, sr.cx, sr.dyaw, sr.dy,
      vision_proc_ms_, recv_times_.size(), proc_times_.size(),
      mission_->last_gate_x(), mission_->last_gate_y(), mission_->last_gate_yaw());
    std_msgs::msg::String s;
    s.data = buf;
    debug_pub_->publish(s);
  }

  std::unique_ptr<ParkingMission> mission_;
  std::string tape_source_ = "mask";
  std::unique_ptr<ar_ground_vision::MaskPairer<MaskPtr>> pairer_;
  double last_mask_rx_ = -1e9;   // 마지막 마스크 수신 [s]
  double first_mask_rx_ = -1.0;  // 첫 마스크 수신 [s] (시작 직후 sl 경고 억제용)
  double sl_mask_timeout_ = 1.0; // sl 이 이만큼 [s] 안 오면 ll 만 쓴다 (sl_mask_timeout)
  double mask_timeout_ = 1.0;    // 마스크가 이만큼 [s] 안 오면 경고 (mask_timeout)
  CameraModel cam_;
  VisionParams vp_;
  GuardParams gp_;
  std::unique_ptr<GroundVision> vision_;
  GyroBias bias_;
  std::string intr_source_ = "topic";
  double pitch_topic_ = 6.5, pitch_yaml_ = 5.6;
  double vision_period_ = 1.0 / 15.0;
  double vision_min_hz_ = 5.0;
  double vision_proc_ms_ = 0.0;
  std::deque<double> recv_times_, proc_times_;   // 최근 1 s 수신·처리 시각 (ROS 시간)
  double last_vision_t_ = -1e9;
  double last_odom_t_ = -1.0;
  double gz_sum_ = 0.0, gz_last_ = 0.0;
  int gz_n_ = 0;
  bool driving_ = false;
  std::string last_event_;
  bool auto_col_ = false;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr cimg_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr ll_sub_, sl_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_parking

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ar_parking::ParkingNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("parking"), "시작 실패: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
