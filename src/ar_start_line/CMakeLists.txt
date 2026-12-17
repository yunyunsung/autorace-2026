cmake_minimum_required(VERSION 3.8)
project(ar_start_line)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ar_msgs REQUIRED)
find_package(ar_ground_vision REQUIRED)

# 로직 (ROS 없음)
add_library(${PROJECT_NAME}_logic src/start_line_detector.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_logic ar_ground_vision::ar_ground_vision_logic)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_executable(start_line_node src/start_line_node.cpp)
target_link_libraries(start_line_node ${PROJECT_NAME}_logic)
ament_target_dependencies(start_line_node rclcpp std_msgs nav_msgs sensor_msgs geometry_msgs ar_msgs)

install(TARGETS ${PROJECT_NAME}_logic
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS start_line_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_start_line_detector test/test_start_line_detector.cpp)
  target_link_libraries(test_start_line_detector ${PROJECT_NAME}_logic)
endif()

ament_package()
