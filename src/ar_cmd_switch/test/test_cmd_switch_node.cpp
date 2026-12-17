#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "ar_cmd_switch/cmd_switch_node.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

using ackermann_msgs::msg::AckermannDrive;
using ar_msgs::msg::MissionState;
using namespace std::chrono_literals;

class SwitchNode : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<ar_cmd_switch::CmdSwitchNode>();
    probe_ = std::make_shared<rclcpp::Node>("probe");
    out_sub_ = probe_->create_subscription<AckermannDrive>(
      "/limo/ack_cmd", 10, [this](AckermannDrive::SharedPtr m) {last_ = *m; ++count_;});
    state_pub_ = probe_->create_publisher<MissionState>("/ar/mission_state", 10);
    lane_pub_ = probe_->create_publisher<AckermannDrive>("/ar/cmd/lane", 10);
    three_lane_pub_ = probe_->create_publisher<AckermannDrive>("/ar/cmd/three_lane", 10);
    cones_pub_ = probe_->create_publisher<AckermannDrive>("/ar/cmd/cones", 10);
    estop_pub_ = probe_->create_publisher<std_msgs::msg::Bool>("/ar/estop", 10);
    exec_.add_node(node_);
    exec_.add_node(probe_);
    spin_for(0.5, [] {});  // discovery
  }

  void TearDown() override
  {
    exec_.remove_node(node_);
    exec_.remove_node(probe_);
  }

  // sec초 동안 spin하며 20ms마다 each_cycle 호출 (입력을 계속 보냄)
  void spin_for(double sec, const std::function<void()> & each_cycle)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
    auto next = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < end) {
      if (std::chrono::steady_clock::now() >= next) {
        each_cycle();
        next += 20ms;
      }
      exec_.spin_some(5ms);
      std::this_thread::sleep_for(1ms);
    }
  }

  static AckermannDrive cmd(double speed, double steer)
  {
    AckermannDrive c;
    c.speed = static_cast<float>(speed);
    c.steering_angle = static_cast<float>(steer);
    return c;
  }

  void send_state(uint8_t run, uint8_t mission)
  {
    MissionState s;
    s.run_state = run;
    s.mission_id = mission;
    state_pub_->publish(s);
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<ar_cmd_switch::CmdSwitchNode> node_;
  rclcpp::Node::SharedPtr probe_;
  rclcpp::Subscription<AckermannDrive>::SharedPtr out_sub_;
  rclcpp::Publisher<MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<AckermannDrive>::SharedPtr lane_pub_, three_lane_pub_, cones_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  AckermannDrive last_;
  int count_ = 0;
};

TEST_F(SwitchNode, StopsWithoutState)
{
  spin_for(0.3, [this] {lane_pub_->publish(cmd(0.4, 0.1));});
  ASSERT_GT(count_, 0);
  EXPECT_FLOAT_EQ(last_.speed, 0.0f);
}

TEST_F(SwitchNode, FollowsLaneWhenDriving)
{
  spin_for(0.6, [this] {
      send_state(MissionState::RUN_DRIVING, 0);
      lane_pub_->publish(cmd(0.4, 0.1));
    });
  EXPECT_NEAR(last_.speed, 0.4, 1e-3);
  EXPECT_NEAR(last_.steering_angle, 0.1, 1e-3);
}

TEST_F(SwitchNode, UsesCurrentMissionTopicOnly)
{
  spin_for(0.6, [this] {
      send_state(MissionState::RUN_DRIVING, 7);
      lane_pub_->publish(cmd(0.4, 0.1));
      three_lane_pub_->publish(cmd(0.3, -0.2));
      cones_pub_->publish(cmd(0.1, 0.5));
    });
  EXPECT_NEAR(last_.speed, 0.3, 1e-3);
  EXPECT_NEAR(last_.steering_angle, -0.2, 1e-3);
}

TEST_F(SwitchNode, EstopWins)
{
  auto drive = [this] {
      send_state(MissionState::RUN_DRIVING, 0);
      lane_pub_->publish(cmd(0.4, 0.1));
    };
  spin_for(0.5, drive);
  ASSERT_NEAR(last_.speed, 0.4, 1e-3);
  std_msgs::msg::Bool e;
  e.data = true;
  estop_pub_->publish(e);
  spin_for(0.1, drive);
  EXPECT_FLOAT_EQ(last_.speed, 0.0f);
}

TEST_F(SwitchNode, BadModesParamFailsToStart)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"modes", std::vector<std::string>(8, "LANE")}});
  EXPECT_ANY_THROW(std::make_shared<ar_cmd_switch::CmdSwitchNode>(opts));
}

// 끊김 판정은 steady clock: use_sim_time인데 /clock이 없거나(ROS 시각 0 고정) 시스템 시계가 보정돼도 입력이 끊기면 멈춰야 한다
TEST_F(SwitchNode, StaleDetectedWithSimTime)
{
  exec_.remove_node(node_);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"use_sim_time", true}});
  node_ = std::make_shared<ar_cmd_switch::CmdSwitchNode>(opts);
  exec_.add_node(node_);
  spin_for(0.3, [] {});
  spin_for(0.6, [this] {
      send_state(MissionState::RUN_DRIVING, 0);
      lane_pub_->publish(cmd(0.4, 0.1));
    });
  ASSERT_NEAR(last_.speed, 0.4, 1e-3);
  spin_for(0.5, [this] {send_state(MissionState::RUN_DRIVING, 0);});  // 차선 명령 끊김
  EXPECT_FLOAT_EQ(last_.speed, 0.0f);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
