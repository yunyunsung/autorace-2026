#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>

#include "ar_mission_manager/mission_manager_node.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/u_int8.hpp"

using ar_msgs::msg::MissionState;
using namespace std::chrono_literals;

class ManagerNode : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        {"missions_file", std::string(FIXTURE_DIR) + "/missions_test.yaml"},
        {"rate_hz", 50.0},
      });
    node_ = std::make_shared<ar_mission_manager::MissionManagerNode>(opts);
    probe_ = std::make_shared<rclcpp::Node>("probe");
    state_sub_ = probe_->create_subscription<MissionState>(
      "/ar/mission_state", 10, [this](MissionState::SharedPtr m) {last_ = *m; ++count_;});
    enable_sub_ = probe_->create_subscription<std_msgs::msg::Bool>(
      "/lane_follower/enable", 10, [this](std_msgs::msg::Bool::SharedPtr m) {enable_ = m->data;});
    start_pub_ = probe_->create_publisher<std_msgs::msg::Empty>("/ar/start", 10);
    manual_pub_ = probe_->create_publisher<std_msgs::msg::Empty>("/ar/mission/manual_next", 10);
    set_pub_ = probe_->create_publisher<std_msgs::msg::UInt8>("/ar/mission/set", 10);
    done_pub_ = probe_->create_publisher<std_msgs::msg::Bool>("/ar/mission/pedestrian/done", 10);
    odom_pub_ = probe_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    exec_.add_node(node_);
    exec_.add_node(probe_);
    spin_for(0.5);  // discovery
    count_ = 0;
  }

  void TearDown() override
  {
    exec_.remove_node(node_);
    exec_.remove_node(probe_);
  }

  void spin_for(double sec)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
    while (std::chrono::steady_clock::now() < end) {
      exec_.spin_some(10ms);
      std::this_thread::sleep_for(2ms);
    }
  }

  void send_empty(rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub)
  {
    pub->publish(std_msgs::msg::Empty());
    spin_for(0.15);
  }

  void send_odom_x(double x)
  {
    nav_msgs::msg::Odometry o;
    o.pose.pose.position.x = x;
    odom_pub_->publish(o);
    spin_for(0.03);
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<ar_mission_manager::MissionManagerNode> node_;
  rclcpp::Node::SharedPtr probe_;
  rclcpp::Subscription<MissionState>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr start_pub_, manual_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr set_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  MissionState last_;
  int count_ = 0;
  std::optional<bool> enable_;
};

TEST_F(ManagerNode, PublishesWaitingAtRate)
{
  spin_for(0.3);
  EXPECT_GE(count_, 8);
  EXPECT_EQ(last_.run_state, MissionState::RUN_WAITING);
  EXPECT_EQ(last_.next_mission_id, 5);
}

TEST_F(ManagerNode, StartDrivesAndEnablesLane)
{
  send_empty(start_pub_);
  EXPECT_EQ(last_.run_state, MissionState::RUN_DRIVING);
  ASSERT_TRUE(enable_.has_value());
  EXPECT_TRUE(*enable_);
}

TEST_F(ManagerNode, OdomForcesEntry)
{
  send_empty(start_pub_);
  for (int i = 0; i <= 8; ++i) {
    send_odom_x(0.2 * i);
  }
  spin_for(0.1);
  EXPECT_EQ(last_.mission_id, 5);
  EXPECT_EQ(last_.last_transition, "distance");
}

TEST_F(ManagerNode, DoneFalseIgnoredTrueExits)
{
  send_empty(start_pub_);
  send_empty(manual_pub_);
  send_empty(manual_pub_);
  send_empty(manual_pub_);
  ASSERT_EQ(last_.mission_id, 3);
  std_msgs::msg::Bool b;
  b.data = false;
  done_pub_->publish(b);
  spin_for(0.15);
  EXPECT_EQ(last_.mission_id, 3);
  b.data = true;
  done_pub_->publish(b);
  spin_for(0.15);
  EXPECT_EQ(last_.mission_id, 0);
  EXPECT_EQ(last_.last_transition, "done");
}

TEST_F(ManagerNode, SetStopsAndDisablesLane)
{
  send_empty(start_pub_);
  std_msgs::msg::UInt8 m;
  m.data = 3;
  set_pub_->publish(m);
  spin_for(0.15);
  EXPECT_EQ(last_.run_state, MissionState::RUN_WAITING);
  EXPECT_EQ(last_.mission_id, 3);
  ASSERT_TRUE(enable_.has_value());
  EXPECT_FALSE(*enable_);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
