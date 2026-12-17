cmake_minimum_required(VERSION 3.8)
project(ar_cones)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(ar_msgs REQUIRED)
find_package(ar_path_tracker REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# 로직 (ROS 를 모름): 점 거르기·중심선, 미션 판단
add_library(cones_lib src/midline.cpp src/cone_mission.cpp src/imu_odom.cpp)
target_include_directories(cones_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(cones_lib PUBLIC cxx_std_17)
target_link_libraries(cones_lib ar_path_tracker::path_tracker)
set_target_properties(cones_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 확인 그림 (ROS 를 모름, OpenCV)
add_library(cones_view_lib src/cone_view.cpp)
target_include_directories(cones_view_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_include_directories(cones_view_lib PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(cones_view_lib ${OpenCV_LIBS})
target_compile_features(cones_view_lib PUBLIC cxx_std_17)
set_target_properties(cones_view_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 노드 (토픽 연결)
add_executable(cones_node src/cone_node.cpp)
target_link_libraries(cones_node cones_lib cones_view_lib)
ament_target_dependencies(cones_node rclcpp std_msgs sensor_msgs nav_msgs ackermann_msgs ar_msgs ar_path_tracker)

install(TARGETS cones_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cones test/test_cones.cpp)
  target_link_libraries(test_cones cones_lib cones_view_lib)
endif()

ament_package()
