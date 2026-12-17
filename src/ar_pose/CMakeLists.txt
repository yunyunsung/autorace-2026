cmake_minimum_required(VERSION 3.8)
project(ar_pose)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)

# 2D 포즈·odom 링버퍼 (ROS 를 모름)
add_library(ar_pose src/pose.cpp)
target_include_directories(ar_pose PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(ar_pose PUBLIC cxx_std_17)
set_target_properties(ar_pose PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ar_pose EXPORT export_ar_pose ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_ar_pose HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose test/test_pose.cpp)
  target_link_libraries(test_pose ar_pose)
endif()

ament_package()
