cmake_minimum_required(VERSION 3.8)
project(ar_cmd_switch)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(ar_msgs REQUIRED)

# 로직 (ROS 없음)
add_library(${PROJECT_NAME}_logic src/cmd_selector.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_library(${PROJECT_NAME}_node src/cmd_switch_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_logic)
ament_target_dependencies(${PROJECT_NAME}_node rclcpp std_msgs ackermann_msgs ar_msgs)

add_executable(cmd_switch_node src/main.cpp)
target_link_libraries(cmd_switch_node ${PROJECT_NAME}_node)

install(TARGETS ${PROJECT_NAME}_logic ${PROJECT_NAME}_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS cmd_switch_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cmd_selector test/test_cmd_selector.cpp)
  target_link_libraries(test_cmd_selector ${PROJECT_NAME}_logic)
  ament_add_gtest(test_cmd_switch_node test/test_cmd_switch_node.cpp
    SKIP_LINKING_MAIN_LIBRARIES TIMEOUT 60
    ENV ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1)  # 다른 테스트·로봇 실제 노드와 섞이지 않게
  target_link_libraries(test_cmd_switch_node ${PROJECT_NAME}_node)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_shutdown_stop test/test_shutdown_stop.py TIMEOUT 60
    ENV ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 CMD_SWITCH_EXE=$<TARGET_FILE:cmd_switch_node>)
endif()

ament_package()
