cmake_minimum_required(VERSION 3.8)
project(ar_motion_calib)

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

# 로직 (ROS 없음)
add_library(${PROJECT_NAME}_logic
  src/segment_odom.cpp
  src/calib_sequencer.cpp
  src/parking_plan.cpp
  src/report.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_executable(motion_calib_node src/motion_calib_node.cpp)
target_link_libraries(motion_calib_node ${PROJECT_NAME}_logic)
ament_target_dependencies(motion_calib_node rclcpp std_msgs nav_msgs sensor_msgs ackermann_msgs)

# 로직 라이브러리를 다른 패키지(ar_parking)가 쓸 수 있게 내보냄: ar_motion_calib::ar_motion_calib_logic
install(TARGETS ${PROJECT_NAME}_logic EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)
install(TARGETS motion_calib_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_segment_odom test/test_segment_odom.cpp)
  target_link_libraries(test_segment_odom ${PROJECT_NAME}_logic)
  ament_add_gtest(test_calib_sequencer test/test_calib_sequencer.cpp)
  target_include_directories(test_calib_sequencer PRIVATE test)
  target_link_libraries(test_calib_sequencer ${PROJECT_NAME}_logic)
  ament_add_gtest(test_parking_plan test/test_parking_plan.cpp)
  target_link_libraries(test_parking_plan ${PROJECT_NAME}_logic)
  ament_add_gtest(test_report test/test_report.cpp)
  target_link_libraries(test_report ${PROJECT_NAME}_logic)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()
