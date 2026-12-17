cmake_minimum_required(VERSION 3.8)
project(ar_static_obstacle)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ar_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ar_path_tracker REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 로직 (ROS 를 모름): 장애물 덩어리·차선 중심 직선, 차선 추적, 통과점 경로, 자이로 요 포즈
add_library(obstacle_lanes_lib src/obstacle_lanes.cpp src/lane_tracker.cpp src/pass_planner.cpp src/imu_odom.cpp
  src/island_anchor.cpp)
target_include_directories(obstacle_lanes_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(obstacle_lanes_lib PUBLIC cxx_std_17)
set_target_properties(obstacle_lanes_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 디버그 그림 (ROS 를 모름)
add_library(debug_view_lib src/debug_view.cpp)
target_include_directories(debug_view_lib PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(debug_view_lib obstacle_lanes_lib ${OpenCV_LIBS})
set_target_properties(debug_view_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 노드 (토픽 연결)
add_executable(static_obstacle_node src/static_obstacle_node.cpp)
target_link_libraries(static_obstacle_node debug_view_lib)
target_link_libraries(static_obstacle_node ar_path_tracker::path_tracker)
ament_target_dependencies(static_obstacle_node rclcpp sensor_msgs std_msgs rcl_interfaces ar_msgs ackermann_msgs nav_msgs geometry_msgs
  ar_path_tracker)

install(TARGETS static_obstacle_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(yaml-cpp REQUIRED)
  # 로봇(Jetson)에서 63 s 걸린다 (PassPlannerSim 무작위 배치 42 s). ctest 기본 60 s 에 걸려 결과 없이 실패하던 것을 넉넉히
  ament_add_gtest(test_obstacle_lanes test/test_obstacle_lanes.cpp test/test_lane_tracker.cpp
    test/test_pass_planner.cpp TIMEOUT 300)
  target_link_libraries(test_obstacle_lanes obstacle_lanes_lib ar_path_tracker::path_tracker yaml-cpp)
  target_compile_definitions(test_obstacle_lanes PRIVATE TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")
endif()

ament_package()
