cmake_minimum_required(VERSION 3.8)
project(ar_ground_vision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# 로직 (ROS·OpenCV 없음): 카메라 바닥 투영, 마스크 → 바닥 격자 → 가로 띠, 횡단보도 정지선 추적, ll·sl 마스크 짝짓기
add_library(${PROJECT_NAME}_logic
  src/camera.cpp
  src/bev_mask.cpp
  src/stopline_tracker.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 다른 패키지(ar_parking, ar_pedestrian)가 쓰도록 내보냄: ar_ground_vision::ar_ground_vision_logic
install(TARGETS ${PROJECT_NAME}_logic EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t bev_mask stopline_tracker mask_pair)
    ament_add_gtest(test_${t} test/test_${t}.cpp)
    target_link_libraries(test_${t} ${PROJECT_NAME}_logic)
  endforeach()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()
