cmake_minimum_required(VERSION 3.8)
project(ar_path_tracker)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)

# 로직 (ROS 를 모름). 미션 노드가 find_package(ar_path_tracker) 후 ar_path_tracker::path_tracker 로 링크
add_library(path_tracker src/path_tracker.cpp)
target_include_directories(path_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(path_tracker PUBLIC cxx_std_17)
set_target_properties(path_tracker PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 실차 시험 노드 (정해진 경로를 한 번 따라가 보고 오차를 찍음)
add_executable(path_tracker_test_node src/path_tracker_test_node.cpp)
target_link_libraries(path_tracker_test_node path_tracker)
ament_target_dependencies(path_tracker_test_node rclcpp std_msgs nav_msgs ackermann_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS path_tracker EXPORT export_ar_path_tracker
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS path_tracker_test_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_ar_path_tracker HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_tracker test/test_path_tracker.cpp)
  target_link_libraries(test_path_tracker path_tracker)
endif()

ament_package()
