#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <thread>

#include "ar_cmd_switch/cmd_switch_node.hpp"

namespace
{
std::atomic<bool> g_stop_requested{false};
void on_signal(int) {g_stop_requested = true;}
}  // namespace

int main(int argc, char ** argv)
{
  // rclcpp 기본 대신 직접 시그널을 받는다: Ctrl+C / launch 종료(SIGINT, SIGTERM) 때
  // 컨텍스트가 내려가기 전에 정지 명령을 보낸다 (limo_base가 마지막 명령을 유지할 경우 대비)
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  auto node = std::make_shared<ar_cmd_switch::CmdSwitchNode>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !g_stop_requested) {
    exec.spin_some(std::chrono::milliseconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  for (int i = 0; i < 3; ++i) {
    node->publish_stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  RCLCPP_INFO(node->get_logger(), "shutdown: sent stop to output");
  rclcpp::shutdown();
  return 0;
}
