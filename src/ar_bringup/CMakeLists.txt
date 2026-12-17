cmake_minimum_required(VERSION 3.8)
project(ar_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/fake_mission_state.py
  scripts/fake_done.py
  scripts/drive_signals.py
  scripts/ar_ready.py
  scripts/go.py
  scripts/stop.py
  scripts/ar_drive_common.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # 차 보정값(카메라)이 config/vehicle.yaml 한 곳에만 있는지 (#28). ROS 없이 파일만 읽는다
  ament_add_pytest_test(test_vehicle_config test/test_vehicle_config.py TIMEOUT 30)
  # 미션별·차선·통합 런치 구성과 미션 순서표 생성 (노드는 안 띄움)
  ament_add_pytest_test(test_launch_files test/test_launch_files.py TIMEOUT 60)
  # 런치마다 실제로 띄워 노드 구성 · Ctrl-C 뒤 남는 프로세스 · 중복 실행 거절 확인 (약 3분). 주행 중에는 돌리지 않는다
  ament_add_pytest_test(test_launch_runtime test/test_launch_runtime.py TIMEOUT 900
    ENV ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 AR_TEST_DOMAIN=94)
  # 미션 런치에서 미션이 진짜 미션 매니저 트리거(흰 선·거리·출발)로 켜지는지, 정지·재출발 (약 1분)
  # up/go 방식: full.launch.py + 준비 확인 + go.py·stop.py (가짜 센서 토픽)
  ament_add_pytest_test(test_up_go test/test_up_go.py TIMEOUT 600
    ENV ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 AR_TEST_DOMAIN=94)
  ament_add_pytest_test(test_mission_triggers test/test_mission_triggers.py TIMEOUT 600
    ENV ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 AR_TEST_DOMAIN=94)
  add_launch_test(test/test_autorace_launch.py TIMEOUT 90
    ENV ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1)  # 다른 테스트·로봇 실제 노드와 섞이지 않게
endif()

ament_package()
