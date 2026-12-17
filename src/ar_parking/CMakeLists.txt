cmake_minimum_required(VERSION 3.8)
project(ar_parking)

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
find_package(ackermann_msgs REQUIRED)
find_package(ar_msgs REQUIRED)
find_package(ar_motion_calib REQUIRED)
find_package(ar_ground_vision REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

# 로직 (ROS·OpenCV 없음)
add_library(${PROJECT_NAME}_logic
  src/parking_map.cpp
  src/ground_vision.cpp
  src/map_matcher.cpp
  src/reference_path.cpp
  src/parking_mission.cpp
  src/front_guard.cpp
  src/cell_occupancy.cpp
  src/goal_shift.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_logic ar_motion_calib::ar_motion_calib_logic
  ar_ground_vision::ar_ground_vision_logic)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결 (압축 영상 디코딩에만 OpenCV)
add_executable(parking_node src/parking_node.cpp)
target_link_libraries(parking_node ${PROJECT_NAME}_logic ${OpenCV_LIBS})
target_include_directories(parking_node PRIVATE ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(parking_node rclcpp std_msgs nav_msgs sensor_msgs ackermann_msgs ar_msgs)

# bag 재생 도구 (ROS 없음): scripts/replay_parking_bag.py 가 부른다
add_executable(parking_replay tools/parking_replay.cpp)
target_link_libraries(parking_replay ${PROJECT_NAME}_logic)

install(TARGETS ${PROJECT_NAME}_logic
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS parking_node parking_replay DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/replay_parking_bag.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t parking_mission map_matcher reference_path ground_vision front_guard speed_profile cell_occupancy column_choice goal_shift)
    ament_add_gtest(test_${t} test/test_${t}.cpp)
    target_include_directories(test_${t} PRIVATE test)
    target_link_libraries(test_${t} ${PROJECT_NAME}_logic)
  endforeach()
endif()

ament_package()
