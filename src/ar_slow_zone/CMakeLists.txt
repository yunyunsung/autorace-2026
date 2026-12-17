cmake_minimum_required(VERSION 3.8)
project(ar_slow_zone)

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
find_package(sensor_msgs REQUIRED)

add_executable(slow_zone_node src/slow_zone_node.cpp)
target_include_directories(slow_zone_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(slow_zone_node rclcpp std_msgs ar_msgs sensor_msgs)

install(TARGETS slow_zone_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_slow_zone test/test_slow_zone.cpp)
  target_include_directories(test_slow_zone PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

ament_package()
