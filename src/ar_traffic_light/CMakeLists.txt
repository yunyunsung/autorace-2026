cmake_minimum_required(VERSION 3.8)
project(ar_traffic_light)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ar_msgs REQUIRED)

# 로직 (ROS 없음)
add_library(${PROJECT_NAME}_logic src/traffic_light_judge.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_executable(traffic_light_node src/traffic_light_node.cpp)
target_link_libraries(traffic_light_node ${PROJECT_NAME}_logic)
ament_target_dependencies(traffic_light_node rclcpp std_msgs ar_msgs)

install(TARGETS ${PROJECT_NAME}_logic
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS traffic_light_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_traffic_light_judge test/test_traffic_light_judge.cpp)
  target_link_libraries(test_traffic_light_judge ${PROJECT_NAME}_logic)
endif()

ament_package()
