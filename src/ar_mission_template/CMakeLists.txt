cmake_minimum_required(VERSION 3.8)
project(ar_mission_template)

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

# 로직 (ROS 없음): 새 미션을 만들 때 이 부분을 바꾼다
add_library(${PROJECT_NAME}_logic src/template_mission.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_executable(template_mission_node src/template_mission_node.cpp)
target_link_libraries(template_mission_node ${PROJECT_NAME}_logic)
ament_target_dependencies(template_mission_node rclcpp std_msgs ar_msgs)

install(TARGETS ${PROJECT_NAME}_logic
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS template_mission_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_template_mission test/test_template_mission.cpp)
  target_link_libraries(test_template_mission ${PROJECT_NAME}_logic)
endif()

ament_package()
