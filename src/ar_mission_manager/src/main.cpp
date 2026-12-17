#include <memory>

#include "ar_mission_manager/mission_manager_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ar_mission_manager::MissionManagerNode>());
  rclcpp::shutdown();
  return 0;
}
