cmake_minimum_required(VERSION 3.8)
project(ar_lane_planner)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ar_msgs REQUIRED)
find_package(ar_pose REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 로직 (ROS 를 모름)
add_library(lane_planner_lib src/geometry.cpp src/lane_planner.cpp)
target_include_directories(lane_planner_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(lane_planner_lib ${OpenCV_LIBS} ar_pose::ar_pose)
target_compile_features(lane_planner_lib PUBLIC cxx_std_17)
set_target_properties(lane_planner_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 노드 (토픽 연결)
add_executable(lane_planner_node src/lane_planner_node.cpp)
target_link_libraries(lane_planner_node lane_planner_lib)
ament_target_dependencies(lane_planner_node rclcpp sensor_msgs nav_msgs ar_msgs)

install(TARGETS lane_planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(OpenCV REQUIRED COMPONENTS imgcodecs)
  find_package(yaml-cpp REQUIRED)
  ament_add_gtest(test_lane_planner test/test_lane_planner.cpp)
  target_link_libraries(test_lane_planner lane_planner_lib ${OpenCV_LIBS} yaml-cpp)
  target_compile_definitions(test_lane_planner PRIVATE TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")
endif()

ament_package()
