// path_tracker_test 노드: 공통 조향(PathTracker) 실차 시험. 출발 순간의 odom 포즈 기준으로 정해진 경로를 만들고
// 한 번 따라간 뒤 끝 오차를 찍는다. 3차선 차선 변경(lane_change), 직진(straight), 주차식 후진(reverse).
//
// 구독  odom_topic   nav_msgs/Odometry
//       start_topic  std_msgs/Empty   (출발. SIGUSR2 도 같음, SIGUSR1 정지)
// 발행  cmd_topic    ackermann_msgs/AckermannDrive (주행 중에만) → ar_cmd_switch (MISSION 모드 미션 토픽)
// 신호  SIGINT/SIGTERM: 정지 명령을 보내고 끝낸다
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>

#include "ar_path_tracker/path_tracker.hpp"
#include "ar_path_tracker/ros_params.hpp"

using namespace ar_path_tracker;

namespace
{
std::atomic<int> g_request{-1};   // -1 없음, 0 정지, 1 출발
std::atomic<bool> g_quit{false};

double steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

const char * state_name(TrackerState s)
{
  switch (s) {
    case TrackerState::kIdle: return "idle";
    case TrackerState::kTracking: return "track";
    case TrackerState::kArriving: return "arrive";
    case TrackerState::kReached: return "reached";
    case TrackerState::kStale: return "stale";
  }
  return "?";
}
}  // namespace

class PathTrackerTestNode : public rclcpp::Node
{
public:
  PathTrackerTestNode()
  : Node("path_tracker_test"), tracker_(declare_tracker_config(*this))
  {
    path_type_ = declare_parameter<std::string>("path_type", "lane_change");
    length_ = declare_parameter<double>("length", 3.0);
    offset_ = declare_parameter<double>("offset", 0.55);
    change_start_ = declare_parameter<double>("change_start", 0.8);
    change_length_ = declare_parameter<double>("change_length", 1.2);
    dt_ = 1.0 / declare_parameter<double>("rate", 20.0);

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(declare_parameter<std::string>("odom_topic", "/odom"), 50,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto & q = m->pose.pose.orientation;
          pose_ = Pose2D{m->pose.pose.position.x, m->pose.pose.position.y,
            std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
        });
    sub_start_ = create_subscription<std_msgs::msg::Empty>(
      declare_parameter<std::string>("start_topic", "/ar/path_test/start"), 10,
      [this](std_msgs::msg::Empty::ConstSharedPtr) {g_request = 1;});
    pub_cmd_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(
      declare_parameter<std::string>("cmd_topic", "/ar/cmd/three_lane"), 10);
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {
          TrackerConfig c = tracker_.config();
          for (const auto & p : ps) {update_tracker_config(c, p);}
          tracker_.set_config(c);
          rcl_interfaces::msg::SetParametersResult r;
          r.successful = true;
          return r;
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this] {tick();});
    const TrackerConfig & c = tracker_.config();
    RCLCPP_INFO(get_logger(), "path_tracker_test: %s, 길이 %.2fm, 옆 %.2fm | speed %.2f Ld %.2f k_gain %.2f steer_scale %.2f",
      path_type_.c_str(), length_, offset_, c.speed, c.lookahead, c.k_gain, c.steer_scale);
    RCLCPP_INFO(get_logger(), "출발: ros2 topic pub --once /ar/path_test/start std_msgs/Empty");
  }

  void send_stop()
  {
    for (int i = 0; i < 3; ++i) {
      send(0.0, 0.0);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

private:
  // 출발 포즈 기준 경로 (차 기준 좌표). 5cm 간격
  std::vector<Point2> make_path() const
  {
    std::vector<Point2> pts;
    const double step = 0.05;
    for (double s = 0.0; s <= length_ + 1e-9; s += step) {
      if (path_type_ == "reverse") {
        pts.push_back({-s, 0.0});
      } else if (path_type_ == "lane_change") {
        double y = 0.0;
        if (s >= change_start_ + change_length_) {
          y = offset_;
        } else if (s > change_start_) {
          y = offset_ * 0.5 * (1.0 - std::cos(M_PI * (s - change_start_) / change_length_));
        }
        pts.push_back({s, y});
      } else {
        pts.push_back({s, 0.0});
      }
    }
    return pts;
  }

  void start()
  {
    if (!pose_) {
      RCLCPP_WARN(get_logger(), "odom 이 없어 출발하지 않습니다");
      return;
    }
    start_pose_ = *pose_;
    path_ = make_path();
    PathOptions opt;
    opt.reverse = path_type_ == "reverse";
    opt.stop_at_end = true;
    tracker_.reset_motion();
    tracker_.set_path(path_, start_pose_, steady_now(), opt);
    running_ = true;
    max_cte_ = 0.0;
    RCLCPP_INFO(get_logger(), "출발 (%s)", path_type_.c_str());
  }

  void stop(const char * why)
  {
    if (running_) {send_stop();}
    running_ = false;
    tracker_.clear();
    RCLCPP_INFO(get_logger(), "정지: %s", why);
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
    const int req = g_request.exchange(-1);
    if (req == 1) {start();} else if (req == 0) {stop("요청");}
    if (!running_) {return;}

    const TrackerOutput o = tracker_.step(steady_now(), pose_, dt_);
    send(o.speed, o.steering_angle);
    max_cte_ = std::max(max_cte_, std::abs(o.cross_track));
    if (++tick_count_ % 4 == 0) {
      RCLCPP_INFO(get_logger(), "%-7s v %+.2f steer %+.3f | 횡오차 %+.3f 헤딩 %+5.1f° 남은 %.2fm",
        state_name(o.state), o.speed, o.steering_angle, o.cross_track, o.heading_error * 180.0 / M_PI, o.remaining);
    }
    if (o.state == TrackerState::kReached && std::abs(o.speed) < 1e-3) {
      // 끝점 기준 차 위치: 진행 방향 오차(+면 지나침), 옆 오차(+면 왼쪽), 요 오차
      const Point2 end = start_pose_.to_world(path_.back());
      const Point2 prev = start_pose_.to_world(path_[path_.size() - 2]);
      const double th = std::atan2(end.y - prev.y, end.x - prev.x);
      const Pose2D end_pose{end.x, end.y, th};
      const Point2 car = end_pose.to_base({pose_->x, pose_->y});
      const double yaw_err = std::atan2(std::sin(pose_->yaw - th), std::cos(pose_->yaw - th));
      RCLCPP_INFO(get_logger(), "도착: 진행 %+.3fm 옆 %+.3fm 요 %+.1f° | 주행 중 최대 횡오차 %.3fm",
        opt_reverse() ? -car.x : car.x, car.y, yaw_err * 180.0 / M_PI, max_cte_);
      stop("도착");
    } else if (o.state == TrackerState::kStale) {
      stop("odom 끊김");
    }
  }

  bool opt_reverse() const {return path_type_ == "reverse";}

  PathTracker tracker_;
  std::string path_type_;
  double length_, offset_, change_start_, change_length_, dt_;
  std::optional<Pose2D> pose_;
  Pose2D start_pose_;
  std::vector<Point2> path_;
  bool running_ = false;
  double max_cte_ = 0.0;
  long tick_count_ = 0;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_start_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr pub_cmd_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_quit = true;});
  std::signal(SIGTERM, [](int) {g_quit = true;});
  std::signal(SIGUSR1, [](int) {g_request = 0;});
  std::signal(SIGUSR2, [](int) {g_request = 1;});
  auto node = std::make_shared<PathTrackerTestNode>();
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
