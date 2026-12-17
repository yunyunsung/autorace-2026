cmake_minimum_required(VERSION 3.18)
if(NOT CMAKE_CUDA_COMPILER AND EXISTS /usr/local/cuda/bin/nvcc)
  set(CMAKE_CUDA_COMPILER /usr/local/cuda/bin/nvcc)
endif()
project(ar_lane_perception LANGUAGES CXX)

# CUDA·TensorRT 가 없는 PC(개발 PC)에서는 이 패키지만 건너뛴다. 전체 빌드(colcon build --base-paths src)가 막히지 않게.
include(CheckLanguage)
check_language(CUDA)
find_library(NVINFER nvinfer)
find_path(NVINFER_INCLUDE NvInfer.h)
if(NOT CMAKE_CUDA_COMPILER OR NOT NVINFER OR NOT NVINFER_INCLUDE)
  find_package(ament_cmake REQUIRED)
  message(WARNING "ar_lane_perception: CUDA 또는 TensorRT(nvinfer)가 없어 빌드하지 않습니다. 로봇(Jetson)에서 빌드하세요.")
  ament_package()
  return()
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  set(CMAKE_CUDA_ARCHITECTURES 87)      # Jetson Orin
endif()
enable_language(CUDA)
set(CMAKE_CXX_STANDARD 17)
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra>)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ar_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(CUDAToolkit REQUIRED)

# 로직 (ROS 를 모름): CUDA 전처리·후처리 + TensorRT 실행
add_library(lane_perception_lib src/seg_kernels.cu src/trt_segmenter.cpp src/detection.cpp)
target_include_directories(lane_perception_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include> ${NVINFER_INCLUDE})
target_link_libraries(lane_perception_lib ${OpenCV_LIBS} CUDA::cudart ${NVINFER})
set_target_properties(lane_perception_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 노드 (토픽 연결)
add_executable(lane_perception_node src/lane_perception_node.cpp)
target_link_libraries(lane_perception_node lane_perception_lib)
ament_target_dependencies(lane_perception_node rclcpp sensor_msgs ar_msgs)

install(TARGETS lane_perception_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(OpenCV REQUIRED COMPONENTS imgcodecs)
  find_package(yaml-cpp REQUIRED)
  ament_add_gtest(test_seg_kernels test/test_seg_kernels.cpp)
  target_link_libraries(test_seg_kernels lane_perception_lib ${OpenCV_LIBS})
  # 검출 후처리 (CUDA·엔진 없이): 실물 신호등 3장에서 학습 평가 postprocess 와 같은 결과
  ament_add_gtest(test_detection test/test_detection.cpp src/detection.cpp)
  target_include_directories(test_detection PRIVATE include test)
  ament_add_gtest(test_trt_segmenter test/test_trt_segmenter.cpp TIMEOUT 300)
  target_link_libraries(test_trt_segmenter lane_perception_lib ${OpenCV_LIBS} yaml-cpp)
  target_compile_definitions(test_trt_segmenter PRIVATE TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")
endif()

ament_package()
