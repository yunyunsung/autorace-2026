cmake_minimum_required(VERSION 3.8)
project(ar_pedestrian)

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
find_package(ar_msgs REQUIRED)
find_package(ar_ground_vision REQUIRED)

# 로직 (ROS 없음)
add_library(${PROJECT_NAME}_logic src/pedestrian_mission.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_logic ar_ground_vision::ar_ground_vision_logic)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_executable(pedestrian_node src/pedestrian_node.cpp)
target_link_libraries(pedestrian_node ${PROJECT_NAME}_logic)
ament_target_dependencies(pedestrian_node rclcpp std_msgs nav_msgs sensor_msgs ar_msgs)

# bag 재생 도구 (ROS 없음): scripts/replay_stopline_bag.py 가 부른다
add_executable(stopline_replay tools/stopline_replay.cpp)
target_link_libraries(stopline_replay ${PROJECT_NAME}_logic)

install(TARGETS ${PROJECT_NAME}_logic
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS pedestrian_node stopline_replay DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/replay_stopline_bag.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pedestrian_mission test/test_pedestrian_mission.cpp)
  target_link_libraries(test_pedestrian_mission ${PROJECT_NAME}_logic)
endif()

ament_package()
