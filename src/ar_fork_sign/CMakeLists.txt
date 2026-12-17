cmake_minimum_required(VERSION 3.8)
project(ar_fork_sign)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ar_msgs REQUIRED)

# 로직 (ROS·OpenCV 없음)
add_library(${PROJECT_NAME}_logic src/fork_sign_logic.cpp)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 분류기 (OpenCV dnn, ROS 없음)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)
add_library(${PROJECT_NAME}_classifier src/sign_classifier.cpp)
target_link_libraries(${PROJECT_NAME}_classifier ${PROJECT_NAME}_logic ${OpenCV_LIBS})
target_include_directories(${PROJECT_NAME}_classifier PUBLIC ${OpenCV_INCLUDE_DIRS})
# TensorRT 엔진 실행 (11-16): 로봇(Jetson)에 TensorRT·CUDA 가 있으면 .engine 을 GPU 로. 없으면 ONNX(cv::dnn CPU)만
find_package(CUDAToolkit QUIET)
find_library(NVINFER nvinfer)
find_path(NVINFER_INCLUDE NvInfer.h)
if(CUDAToolkit_FOUND AND NVINFER AND NVINFER_INCLUDE)
  target_compile_definitions(${PROJECT_NAME}_classifier PUBLIC AR_FORK_SIGN_TRT)
  target_include_directories(${PROJECT_NAME}_classifier PUBLIC ${NVINFER_INCLUDE})
  target_link_libraries(${PROJECT_NAME}_classifier CUDA::cudart ${NVINFER})
else()
  message(WARNING "ar_fork_sign: TensorRT·CUDA 가 없어 .engine 은 못 읽습니다 (ONNX cv::dnn CPU 만)")
endif()
set_target_properties(${PROJECT_NAME}_classifier PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 연결
add_executable(fork_sign_node src/fork_sign_node.cpp)
target_link_libraries(fork_sign_node ${PROJECT_NAME}_classifier)
ament_target_dependencies(fork_sign_node rclcpp sensor_msgs ar_msgs)

install(TARGETS ${PROJECT_NAME}_logic ${PROJECT_NAME}_classifier
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS fork_sign_node DESTINATION lib/${PROJECT_NAME})

# 가상 주행 도구 (bag → 노드 → M7 규칙 비교). rosbag2_cpp 가 없으면 건너뛴다
find_package(rosbag2_cpp QUIET)
if(rosbag2_cpp_FOUND)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
  add_executable(fork_sign_replay src/fork_sign_replay.cpp)
  target_link_libraries(fork_sign_replay ${PROJECT_NAME}_logic ${OpenCV_LIBS})
  target_include_directories(fork_sign_replay PRIVATE ${OpenCV_INCLUDE_DIRS})
  ament_target_dependencies(fork_sign_replay rclcpp rosbag2_cpp sensor_msgs ar_msgs)
  install(TARGETS fork_sign_replay DESTINATION lib/${PROJECT_NAME})
endif()
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_fork_sign_logic test/test_fork_sign_logic.cpp)
  target_link_libraries(test_fork_sign_logic ${PROJECT_NAME}_logic)
  ament_add_gtest(test_sign_classifier test/test_sign_classifier.cpp)
  target_link_libraries(test_sign_classifier ${PROJECT_NAME}_classifier)
endif()

ament_package()
