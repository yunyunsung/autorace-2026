cmake_minimum_required(VERSION 3.8)
project(ar_plan_switch)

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
add_library(${PROJECT_NAME}_logic src/plan_selector.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_executable(plan_switch_node src/plan_switch_node.cpp)
target_include_directories(plan_switch_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(plan_switch_node ${PROJECT_NAME}_logic)
ament_target_dependencies(plan_switch_node rclcpp std_msgs ar_msgs)

install(TARGETS ${PROJECT_NAME}_logic
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS plan_switch_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plan_selector test/test_plan_selector.cpp)
  target_link_libraries(test_plan_selector ${PROJECT_NAME}_logic)
  ament_target_dependencies(test_plan_selector ar_msgs)
endif()

ament_package()
