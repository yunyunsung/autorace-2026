cmake_minimum_required(VERSION 3.8)
project(ar_lidar)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ar_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 로직 (ROS 를 모름)
add_library(lidar_points_lib src/lidar_points.cpp)
target_include_directories(lidar_points_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(lidar_points_lib PUBLIC cxx_std_17)
set_target_properties(lidar_points_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 노드 (토픽 연결)
add_executable(lidar_points_node src/lidar_points_node.cpp)
target_link_libraries(lidar_points_node lidar_points_lib)
ament_target_dependencies(lidar_points_node rclcpp sensor_msgs rcl_interfaces)

# 정합 확인 화면 (보정·점검용, 주행 루프 밖): 그리기 로직 (ROS 를 모름) + 노드
add_library(lidar_overlay_lib src/lidar_overlay.cpp)
target_include_directories(lidar_overlay_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(lidar_overlay_lib PUBLIC cxx_std_17)
target_include_directories(lidar_overlay_lib PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(lidar_overlay_lib ${OpenCV_LIBS})
set_target_properties(lidar_overlay_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(lidar_overlay_node src/lidar_overlay_node.cpp)
target_link_libraries(lidar_overlay_node lidar_overlay_lib)
ament_target_dependencies(lidar_overlay_node rclcpp sensor_msgs ar_msgs)

install(TARGETS lidar_points_node lidar_overlay_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(yaml-cpp REQUIRED)
  ament_add_gtest(test_lidar_points test/test_lidar_points.cpp)
  target_link_libraries(test_lidar_points lidar_points_lib lidar_overlay_lib yaml-cpp)
  target_compile_definitions(test_lidar_points PRIVATE TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")
endif()

ament_package()
