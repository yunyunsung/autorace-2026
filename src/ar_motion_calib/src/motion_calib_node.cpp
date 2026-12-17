// 저속 주행 특성 측정 노드. 정해진 시험(원·정지·직진·주차 회전)을 /ar/cmd/parking 으로 실행하고
// 결과를 YAML 로 남긴다. 판단은 전부 CalibSequencer (ROS 없음), 여기서는 토픽 연결만 한다.
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "ar_motion_calib/calib_sequencer.hpp"
#include "ar_motion_calib/parking_plan.hpp"
#include "ar_motion_calib/report.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"

namespace ar_motion_calib
{
namespace
{
std::string expand_home(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * home = std::getenv("HOME");
    return std::string(home != nullptr ? home : ".") + p.substr(1);
  }
  return p;
}

std::string local_stamp()
{
  const std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&t));
  return buf;
}
}  // namespace

class MotionCalibNode : public rclcpp::Node
{
public:
  MotionCalibNode()
  : rclcpp::Node("motion_calib")
  {
    p_.kind = parse_test(declare_parameter("test", std::string("circle")));
    p_.speed = declare_parameter("speed", 0.2);
    p_.steer = declare_parameter("steer", -0.5);
    p_.angle_deg = declare_parameter("angle_deg", 360.0);
    p_.skip_deg = declare_parameter("skip_deg", 30.0);
    p_.distance = declare_parameter("distance", 1.25);
    p_.post_distance = declare_parameter("post_distance", 0.10);
    p_.lead_deg = declare_parameter("lead_deg", 0.0);
    p_.settle_time = declare_parameter("settle_time", 2.0);
    p_.timeout = declare_parameter("timeout", 40.0);
    const double max_speed = declare_parameter("max_speed", 0.4);
    const double max_steer = declare_parameter("max_steer", 0.5);
    geom_.front = declare_parameter("body_front", 0.26);
    geom_.rear = declare_parameter("body_rear", 0.06);
    geom_.half_width = declare_parameter("body_half_width", 0.11);
    const std::string cmd_topic = declare_parameter("cmd_topic", std::string("/ar/cmd/parking"));
    const std::string odom_topic = declare_parameter("odom_topic", std::string("/odom"));
    const std::string imu_topic = declare_parameter("imu_topic", std::string("/imu"));
    const double rate_hz = declare_parameter("rate_hz", 50.0);
    sensor_timeout_ = declare_parameter("sensor_timeout", 0.2);
    result_dir_ = expand_home(declare_parameter("result_dir", std::string("~/ar_calib")));

    // 안전: 범위를 벗어나면 노드가 시작하지 않는다
    if (!(std::abs(p_.speed) > 0.0) || std::abs(p_.speed) > max_speed) {
      throw std::invalid_argument("speed must satisfy 0 < |speed| <= max_speed (" +
              std::to_string(max_speed) + ")");
    }
    if (std::abs(p_.steer) > max_steer) {
      throw std::invalid_argument("|steer| must be <= max_steer (" + std::to_string(max_steer) + ")");
    }
    seq_ = std::make_unique<CalibSequencer>(p_, geom_.front);

    cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(cmd_topic, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        vx_ = m->twist.twist.linear.x;
        odom_stamp_ = now_s();
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        gz_sum_ += m->angular_velocity.z;
        ++gz_n_;
        gz_last_ = m->angular_velocity.z;
        imu_stamp_ = now_s();
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), [this]() {on_timer();});
    RCLCPP_INFO(
      get_logger(), "motion_calib: test=%s speed=%.2f steer=%.2f angle=%.0f distance=%.2f -> %s",
      to_string(p_.kind).c_str(), p_.speed, p_.steer, p_.angle_deg, p_.distance, cmd_topic.c_str());
    RCLCPP_INFO(get_logger(), "정지 상태에서 %.1f초 자이로 바이어스를 잡은 뒤 출발합니다", p_.settle_time);
  }

  void publish_stop() {cmd_pub_->publish(ackermann_msgs::msg::AckermannDrive());}
  // 결과를 남기고 1초 동안 정지 명령을 낸 뒤 끝낸다
  bool done() {return reported_ && now_s() - report_t_ > 1.0;}

private:
  // 받은 시각과 끊김 판정은 steady clock (ar_cmd_switch 와 같음)
  double now_s() {return steady_.now().seconds();}

  void on_timer()
  {
    const double now = now_s();
    const double dt = last_tick_ < 0.0 ? 0.0 : now - last_tick_;
    last_tick_ = now;
    const double gz = gz_n_ > 0 ? gz_sum_ / gz_n_ : gz_last_;   // 지난 주기 자이로 평균
    gz_sum_ = 0.0;
    gz_n_ = 0;
    const bool ok = now - odom_stamp_ < sensor_timeout_ && now - imu_stamp_ < sensor_timeout_;

    CalibCmd c;
    if (!seq_->finished()) {
      c = seq_->update(vx_, gz, dt, ok);
    }
    ackermann_msgs::msg::AckermannDrive out;
    out.speed = static_cast<float>(c.speed);
    out.steering_angle = static_cast<float>(c.steer);
    cmd_pub_->publish(out);

    if (seq_->phase() != last_phase_) {
      RCLCPP_INFO(
        get_logger(), "[calib] %s -> %s (거리 %.3f m, 회전 %.1f°)", to_string(last_phase_).c_str(),
        to_string(seq_->phase()).c_str(), seq_->odom().path_length(),
        seq_->odom().yaw_change() * 180.0 / std::acos(-1.0));
      std_msgs::msg::String s;
      s.data = to_string(seq_->phase());
      status_pub_->publish(s);
      last_phase_ = seq_->phase();
    }
    if (seq_->phase() == Phase::kSettle && !ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "odom·imu 를 기다리는 중 (limo_base 가 켜져 있나요?)");
    }
    if (seq_->finished() && !reported_) {
      report();
      reported_ = true;
      report_t_ = now;
    }
  }

  void report()
  {
    const CalibResult & r = seq_->result();
    std::unique_ptr<ParkingPlan> plan;
    if (p_.kind == TestKind::kCircle && r.ok && p_.speed > 0.0 && p_.steer < 0.0) {
      plan = std::make_unique<ParkingPlan>(plan_front_right(geom_, r.radius));
    }
    const std::string y = to_yaml(p_, r, plan.get());
    if (r.ok) {
      RCLCPP_INFO(get_logger(), "결과\n%s", y.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "중단\n%s", y.c_str());
    }
    try {
      std::filesystem::create_directories(result_dir_);
      const std::string f = result_dir_ + "/" + local_stamp() + "_" + to_string(p_.kind) + ".yaml";
      std::ofstream out(f);
      out << y;
      RCLCPP_INFO(get_logger(), "저장: %s", f.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "결과 저장 실패 (%s): %s", result_dir_.c_str(), e.what());
    }
  }

  TestParams p_;
  ParkingGeometry geom_;
  std::unique_ptr<CalibSequencer> seq_;
  double sensor_timeout_ = 0.2;
  std::string result_dir_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  double vx_ = 0.0;
  double odom_stamp_ = -1e9;
  double gz_sum_ = 0.0;
  int gz_n_ = 0;
  double gz_last_ = 0.0;
  double imu_stamp_ = -1e9;
  double last_tick_ = -1.0;
  Phase last_phase_ = Phase::kSettle;
  bool reported_ = false;
  double report_t_ = 0.0;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ar_motion_calib

namespace
{
std::atomic<bool> g_stop_requested{false};
void on_signal(int) {g_stop_requested = true;}
}  // namespace

int main(int argc, char ** argv)
{
  // ar_cmd_switch 와 같은 방식: Ctrl+C 에도 정지 명령을 보낸 뒤 끝낸다
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  std::shared_ptr<ar_motion_calib::MotionCalibNode> node;
  try {
    node = std::make_shared<ar_motion_calib::MotionCalibNode>();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("motion_calib"), "시작 실패: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !g_stop_requested && !node->done()) {
    exec.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  for (int i = 0; i < 3; ++i) {
    node->publish_stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  rclcpp::shutdown();
  return 0;
}
