cmake_minimum_required(VERSION 3.8)
project(ar_mission_manager)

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
find_package(ar_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# 로직 (ROS 없음)
add_library(${PROJECT_NAME}_logic
  src/mission_table.cpp
  src/mission_sequencer.cpp
  src/odom_distance.cpp
)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_logic yaml-cpp)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_library(${PROJECT_NAME}_node src/mission_manager_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_logic)
ament_target_dependencies(${PROJECT_NAME}_node rclcpp std_msgs nav_msgs ar_msgs)

add_executable(mission_manager_node src/main.cpp)
target_link_libraries(mission_manager_node ${PROJECT_NAME}_node)

install(TARGETS ${PROJECT_NAME}_logic ${PROJECT_NAME}_node
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS mission_manager_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_table test/test_mission_table.cpp)
  target_link_libraries(test_mission_table ${PROJECT_NAME}_logic)
  ament_add_gtest(test_mission_sequencer test/test_mission_sequencer.cpp)
  target_link_libraries(test_mission_sequencer ${PROJECT_NAME}_logic)
  ament_add_gtest(test_odom_distance test/test_odom_distance.cpp)
  target_link_libraries(test_odom_distance ${PROJECT_NAME}_logic)
  # 실차 bag 의 흰 선 알림으로 ar_bringup/config/missions.yaml 을 재생 (같은 저장소의 설정 파일을 직접 읽는다)
  ament_add_gtest(test_missions_yaml_replay test/test_missions_yaml_replay.cpp)
  target_link_libraries(test_missions_yaml_replay ${PROJECT_NAME}_logic yaml-cpp)
  target_compile_definitions(test_missions_yaml_replay PRIVATE
    FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
    MISSIONS_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../ar_bringup/config/missions.yaml")
  ament_add_gtest(test_mission_manager_node test/test_mission_manager_node.cpp
    SKIP_LINKING_MAIN_LIBRARIES TIMEOUT 60
    ENV ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1)  # 다른 테스트·로봇 실제 노드와 섞이지 않게
  target_link_libraries(test_mission_manager_node ${PROJECT_NAME}_node)
  target_compile_definitions(test_mission_manager_node PRIVATE
    FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures")
endif()

ament_package()
