// 라바콘 미션 노드: 라이다 점(base_link) → 협로 중심선 → Pure Pursuit (ar_path_tracker) → /ar/cmd/cones.
// 판단은 ConeMission·plan_midline (ROS 없음), 여기서는 토픽·파라미터만 잇는다.
//
// 구독  /ar/mission_state      ar_msgs/MissionState       (standalone 이면 안 씀)
//       points_topic           sensor_msgs/PointCloud2    (ar_lidar lidar_points_node, frame base_link)
//       odom_topic             nav_msgs/Odometry          (경로를 스캔 시각 odom 에 고정, 없어도 동작)
//       imu_topic              sensor_msgs/Imu            (use_imu: 요를 자이로 적분으로. 출발 전 정지 2초로 바이어스)
//       enable_topic           std_msgs/Bool              (standalone 일 때만: true 출발, false 정지)
// 발행  cmd_topic              ackermann_msgs/AckermannDrive (cmd_stamped 면 AckermannDriveStamped), 동작 중만
//       ~/debug                std_msgs/String (스캔마다)
//       ~/bev                  sensor_msgs/Image bgr8 (debug_image 이고 구독자가 있을 때만)
// 신호  SIGUSR2 출발, SIGUSR1 정지 (standalone 일 때만, pkill -USR2 / -USR1 -f lib/ar_cones/cones_node)
//       SIGINT/SIGTERM: 동작 중이었으면 정지 명령을 보내고 끝낸다
#include <atomic>
#include <chrono>
#include <csignal>
#include <thread>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "ar_cones/cone_mission.hpp"
#include "ar_cones/cone_view.hpp"
#include "ar_cones/imu_odom.hpp"
#include "ar_cones/midline.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "ar_path_tracker/ros_params.hpp"

namespace ar_cones
{

namespace
{
std::atomic<int> g_enable_request{-1};   // -1 없음, 0 정지, 1 출발 (신호 처리기에서 씀)
std::atomic<bool> g_quit{false};

double stamp_sec(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}

const char * phase_name(Phase p)
{
  switch (p) {
    case Phase::kIdle: return "idle";
    case Phase::kApproach: return "approach";
    case Phase::kTrack: return "track";
    case Phase::kCoast: return "coast";
  }
  return "?";
}

// PointCloud2 의 x, y (float32) 만 꺼낸다
std::vector<Pt> read_xy(const sensor_msgs::msg::PointCloud2 & m)
{
  int ox = -1, oy = -1;
  for (const auto & f : m.fields) {
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {continue;}
    if (f.name == "x") {ox = static_cast<int>(f.offset);}
    if (f.name == "y") {oy = static_cast<int>(f.offset);}
  }
  std::vector<Pt> out;
  if (ox < 0 || oy < 0) {return out;}
  const size_t n = static_cast<size_t>(m.width) * m.height;
  out.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    const uint8_t * p = m.data.data() + i * m.point_step;
    float x, y;
    std::memcpy(&x, p + ox, 4);
    std::memcpy(&y, p + oy, 4);
    out.push_back({x, y});
  }
  return out;
}
}  // namespace

class ConeNode : public rclcpp::Node
{
public:
  ConeNode()
  : Node("cones")
  {
    my_id_ = static_cast<uint8_t>(declare_parameter<int>("mission_id", 8));
    const std::string name = declare_parameter<std::string>("mission_name", "cones");
    standalone_ = declare_parameter<bool>("standalone", false);
    cmd_stamped_ = declare_parameter<bool>("cmd_stamped", false);
    debug_image_ = declare_parameter<bool>("debug_image", false);
    const double rate = declare_parameter<double>("rate", 20.0);
    std::string cmd_topic = declare_parameter<std::string>("cmd_topic", "");
    if (cmd_topic.empty()) {cmd_topic = "/ar/cmd/" + name;}

    mcfg_.x_max = declare_parameter<double>("points.x_max", mcfg_.x_max);
    mcfg_.y_left = declare_parameter<double>("points.y_left", mcfg_.y_left);
    mcfg_.y_right = declare_parameter<double>("points.y_right", mcfg_.y_right);
    mcfg_.cluster_tol = declare_parameter<double>("points.cluster_tol", mcfg_.cluster_tol);
    mcfg_.cluster_min = static_cast<int>(declare_parameter<int>("points.cluster_min", mcfg_.cluster_min));
    mcfg_.cluster_near_x = declare_parameter<double>("points.cluster_near_x", mcfg_.cluster_near_x);
    mcfg_.use_gate = declare_parameter<bool>("use_gate", mcfg_.use_gate);
    mcfg_.gate_min_w = declare_parameter<double>("gate_min_w", mcfg_.gate_min_w);
    mcfg_.gate_max_w = declare_parameter<double>("gate_max_w", mcfg_.gate_max_w);
    mcfg_.gate_smooth = declare_parameter<double>("gate_smooth", mcfg_.gate_smooth);
    mcfg_.spline_step = declare_parameter<double>("spline_step", mcfg_.spline_step);
    mcfg_.pair_rows = declare_parameter<bool>("pair_rows", mcfg_.pair_rows);
    mcfg_.straighten = declare_parameter<double>("straighten", mcfg_.straighten);
    mcfg_.straighten_margin = declare_parameter<double>("straighten_margin", mcfg_.straighten_margin);
    mcfg_.straighten_max_dev = declare_parameter<double>("straighten_max_dev", mcfg_.straighten_max_dev);
    mcfg_.piece_max_y = declare_parameter<double>("piece_max_y", mcfg_.piece_max_y);
    mcfg_.extend_max_deg = declare_parameter<double>("extend_max_deg", mcfg_.extend_max_deg);
    mcfg_.extend_max_len = declare_parameter<double>("extend_max_len", mcfg_.extend_max_len);
    mcfg_.cone_max_len = declare_parameter<double>("cone_max_len", mcfg_.cone_max_len);
    mcfg_.seed_max = declare_parameter<double>("seed_max", mcfg_.seed_max);
    mcfg_.row_link = declare_parameter<double>("row_link", mcfg_.row_link);
    mcfg_.half_init = declare_parameter<double>("half_init", mcfg_.half_init);
    tcfg_ = ar_path_tracker::declare_tracker_config(*this);   // path_tracker.* (speed, lookahead ...)
    logic_ = std::make_unique<ConeMission>(my_id_, tcfg_.speed, mcfg_, tcfg_);
    cmd_delay_ = declare_parameter<double>("cmd_delay", 0.0);
    logic_->set_delay(cmd_delay_);

    if (cmd_stamped_) {
      cmd_st_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(cmd_topic, 10);
    } else {
      cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(cmd_topic, 10);
    }
    debug_pub_ = create_publisher<std_msgs::msg::String>("~/debug", 10);
    bev_pub_ = create_publisher<sensor_msgs::msg::Image>("~/bev", 2);

    if (standalone_) {
      enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        declare_parameter<std::string>("enable_topic", "/ar/cones/enable"), 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          set_enabled(m->data);
        });
    } else {
      state_sub_ = create_subscription<ar_msgs::msg::MissionState>(
        "/ar/mission_state", 10, [this](ar_msgs::msg::MissionState::ConstSharedPtr m) {
          logic_->on_state(m->mission_id, m->run_state == ar_msgs::msg::MissionState::RUN_DRIVING, v_now_);
        });
    }
    use_imu_ = declare_parameter<bool>("use_imu", true);
    imu_odom_ = ImuOdom(declare_parameter<double>("imu_bias_sec", 2.0));
    if (use_imu_) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        declare_parameter<std::string>("imu_topic", "/imu"), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          double t = stamp_sec(m->header.stamp);
          if (t == 0.0) {t = now().seconds();}
          imu_odom_.on_imu(t, m->angular_velocity.z, !logic_->active() && std::abs(v_now_) < 0.01);
        });
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter<std::string>("odom_topic", "/odom"), 50,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음"); on_odom(*m);});
    points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      declare_parameter<std::string>("points_topic", "/ar/lidar/points_base"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {on_points(*m);});
    // 주행 중에는 설정을 바꾸지 않는다: ros2 param set 은 전부 거부 (값은 config/cones.yaml 에서 고치고 다시 실행)
    param_cb_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = false;
        res.reason = "주행 중에는 바꿀 수 없다. config/cones.yaml 에서 고치고 다시 실행";
        return res;
      });

    dt_ = 1.0 / rate;
    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this]() {on_timer();});
    RCLCPP_INFO(get_logger(), "cones 시작: 미션 %d%s → %s, 상자 앞 %.2f 좌 %.2f 우 %.2f, 속도 %.2f, Ld %.2f",
      my_id_, standalone_ ? " (단독 시험)" : "", cmd_topic.c_str(), mcfg_.x_max, mcfg_.y_left, mcfg_.y_right,
      tcfg_.speed, tcfg_.lookahead);
  }

  // 종료 직전: 동작 중이었으면 정지 명령 (바로 끝내면 전송 전에 끊긴다)
  void send_stop()
  {
    if (!last_.active) {return;}
    for (int i = 0; i < 3; ++i) {
      send(0.0, 0.0);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

private:
  void set_enabled(bool on)
  {
    if (!on && last_.active) {send(0.0, 0.0);}
    logic_->on_state(on ? my_id_ : 0, on);
    RCLCPP_INFO(get_logger(), "단독 시험: %s", on ? "출발" : "정지");
  }

  void send(double v, double steer)
  {
    if (cmd_stamped_) {
      ackermann_msgs::msg::AckermannDriveStamped c;
      c.header.stamp = now();
      c.drive.speed = static_cast<float>(v);
      c.drive.steering_angle = static_cast<float>(steer);
      cmd_st_pub_->publish(c);
    } else {
      ackermann_msgs::msg::AckermannDrive c;
      c.speed = static_cast<float>(v);
      c.steering_angle = static_cast<float>(steer);
      cmd_pub_->publish(c);
    }
  }

  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    const auto & q = m.pose.pose.orientation;
    Pose2D p;
    p.x = m.pose.pose.position.x;
    p.y = m.pose.pose.position.y;
    p.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    v_now_ = m.twist.twist.linear.x;
    double t = stamp_sec(m.header.stamp);
    if (t == 0.0) {t = now().seconds();}
    if (use_imu_) {
      const bool was = imu_odom_.active();
      p = imu_odom_.on_odom(t, p, v_now_);
      if (imu_odom_.active() != was) {
        if (imu_odom_.active()) {
          RCLCPP_INFO(get_logger(), "IMU 요 사용 (바이어스 %+.4f rad/s)", imu_odom_.bias());
        } else {
          RCLCPP_WARN(get_logger(), "IMU 끊김: odom 요 사용");
        }
      }
    }
    odom_.push_back({t, p});
    while (odom_.size() > 2 && odom_.back().first - odom_.front().first > 2.0) {odom_.pop_front();}
    odom_rx_ = now().seconds();
  }

  // t 시각에 가장 가까운 odom 포즈. odom 이 0.5초 넘게 안 왔으면 없음 (그때는 경로를 차 기준으로만 씀)
  std::optional<Pose2D> pose_at(std::optional<double> t) const
  {
    if (odom_.empty() || now().seconds() - odom_rx_ > 0.5) {return std::nullopt;}
    if (!t) {return odom_.back().second;}
    const auto * best = &odom_.back();
    for (const auto & e : odom_) {
      if (std::abs(e.first - *t) < std::abs(best->first - *t)) {best = &e;}
    }
    return best->second;
  }

  void on_points(const sensor_msgs::msg::PointCloud2 & m)
  {
    const auto raw = read_xy(m);
    const Midline ml = logic_->on_scan(raw, pose_at(stamp_sec(m.header.stamp)), now().seconds());

    char buf[200];
    const Pt end = ml.path.empty() ? Pt{} : ml.path.back();
    std::snprintf(buf, sizeof(buf), "%s %s pts=%zu/%zu cl=%zu noise=%zu path=%.2fm width=%.2f v=%.2f steer=%.3f",
      logic_->active() ? "active" : "idle", phase_name(logic_->phase()), ml.points.size(), raw.size(),
      ml.clusters.size(), ml.noise.size(), end.x, ml.width, last_.cmd.speed, last_.cmd.steering_angle);
    std_msgs::msg::String dbg;
    dbg.data = buf;
    debug_pub_->publish(dbg);

    if (debug_image_ && bev_pub_->get_subscription_count() > 0) {
      const Pt tgt{last_.cmd.target.x, last_.cmd.target.y};
      const cv::Mat img = draw_cone_bev(raw, ml, mcfg_, last_.active ? &tgt : nullptr, buf);
      sensor_msgs::msg::Image out;
      out.header = m.header;
      out.height = static_cast<uint32_t>(img.rows);
      out.width = static_cast<uint32_t>(img.cols);
      out.encoding = "bgr8";
      out.step = static_cast<uint32_t>(img.step);
      out.data.assign(img.data, img.data + img.total() * img.elemSize());
      bev_pub_->publish(out);
    }
  }

  void on_timer()
  {
    const int req = g_enable_request.exchange(-1);
    if (req >= 0 && standalone_) {set_enabled(req == 1);}
    last_ = logic_->step(now().seconds(), pose_at(std::nullopt), dt_);
    if (!last_.active) {return;}
    send(last_.cmd.speed, last_.cmd.steering_angle);
  }

  uint8_t my_id_ = 8;
  bool standalone_ = false, cmd_stamped_ = false, debug_image_ = false;
  double dt_ = 0.05, odom_rx_ = 0.0, cmd_delay_ = 0.0, v_now_ = 0.0;
  bool use_imu_ = true;
  ImuOdom imu_odom_;
  MidlineConfig mcfg_;
  ar_path_tracker::TrackerConfig tcfg_;
  std::unique_ptr<ConeMission> logic_;
  MissionOutput last_;
  std::deque<std::pair<double, Pose2D>> odom_;

  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr cmd_pub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_st_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr bev_pub_;
  rclcpp::Subscription<ar_msgs::msg::MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_cones

int main(int argc, char ** argv)
{
  // 기본 SIGINT 처리는 컨텍스트를 먼저 닫아 종료 정지 명령이 안 나간다 → 직접 처리 (ar_lane_follower 와 같음)
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {ar_cones::g_quit = true;});
  std::signal(SIGTERM, [](int) {ar_cones::g_quit = true;});
  std::signal(SIGUSR1, [](int) {ar_cones::g_enable_request = 0;});
  std::signal(SIGUSR2, [](int) {ar_cones::g_enable_request = 1;});
  auto node = std::make_shared<ar_cones::ConeNode>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !ar_cones::g_quit) {
    exec.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  node->send_stop();
  rclcpp::shutdown();
  return 0;
}
