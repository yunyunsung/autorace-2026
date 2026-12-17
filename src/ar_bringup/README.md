# ar_bringup

전체 실행 launch, 설정 YAML, 가짜 시험 도구를 모은 패키지입니다.

---

## 0. 실차 준비

차에서 주행 launch 를 띄우기 전에 합니다. 저장소 위치는 `~/autorace2026` 입니다.

```bash
# 모든 터미널에서. 빠지면 같은 와이파이의 다른 LIMO 에 가짜 미션 상태가 전달될 수 있습니다 (~/.bashrc 에 넣어 두면 편함)
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash && source ~/autorace2026/install/setup.bash

# 카메라: 켜기 직전에 노출 설정 (빠지면 어두운 곳에서 30 fps → 12.5 fps). 카메라 드라이버가 꺼져 있을 때만 됩니다
cd ~/autorace2026/tools/cam_ae && ./build.sh   # 처음 한 번
./cam_ae lane
ros2 launch ar_lane_perception camera.launch.py

# 구동부
ros2 launch limo_base limo_base_ackerman.launch.py

# 라이다 (라바콘 등 라이다를 쓸 때): 띄운 뒤 configure → activate 해야 /scan 이 나옵니다
ros2 launch ydlidar_ros2_driver ydlidar.launch.py
ros2 lifecycle set /ydlidar_ros2_driver_node configure
ros2 lifecycle set /ydlidar_ros2_driver_node activate
```

---

## 1. 전체 주행

### 런치파일 한눈에

| 런치 | 하는 일 |
|---|---|
| `full.launch.py` | 센서·구동부(카메라 노출 설정 → 카메라, 차선 인지, limo_base, 라이다) + 대회 전체 주행. 이미 떠 있는 센서는 그대로 씀 |
| `autorace.launch.py` | 대회 전체 주행 로직만 (센서는 따로). `mission:=1~8\|lane`, `sensors:=true` 로 아래 런치와 같게 |
| `mission<N>_<이름>.launch.py` | 미션 N 하나만 (ar.bash `upN` 과 같은 표, 그 미션 노드만). 출발마다 그 미션 시작점에서 |
| `lane.launch.py` | 미션 없이 기본 차선 주행만 (ar.bash `up9` 과 같음) |

- 같은 ROS 도메인에 주행 노드가 이미 떠 있으면 새 런치는 아무것도 안 띄우고 끝납니다 (명령 노드 중복 방지).
- 끌 때는 Ctrl-C (SIGINT). launch 를 SIGKILL 하면 자식 노드가 고아로 남습니다.
- 시험: `test/test_launch_runtime.py` 가 런치마다 띄워 노드 구성 · Ctrl-C 뒤 남는 프로세스 · 중복 거절을 봅니다 (주행 중에는 돌리지 않기).

```bash
ros2 launch ar_bringup autorace.launch.py                         # 전부: 매니저·스위치·차선 추종·흰 시작선·미션 노드
ros2 launch ar_bringup autorace.launch.py use_missions:=false     # 미션 노드 빼고 (매니저·스위치·차선·시작선만)
pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 출발
pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 정지 (재출발은 다시 -USR2)
```

0절의 카메라·인지·구동부·라이다를 먼저 켭니다. 띄우면 **정지 상태로 기다립니다.**
띄우는 노드와 미션별 토픽은 [`ar_mission_manager` README "미션별 토픽"](../ar_mission_manager/README.md)에 있습니다.
아래 명령으로도 조작합니다.

| 하고 싶은 것 | 명령 |
|---|---|
| 출발 | `ros2 topic pub --once /ar/start std_msgs/msg/Empty` |
| 재출발 (미션 3 시작점에서 정지 → 다시 출발 대기) | `ros2 topic pub --once /ar/mission/set std_msgs/msg/UInt8 "{data: 3}"` |
| 다음 미션으로 강제 진행 | `ros2 topic pub --once /ar/mission/manual_next std_msgs/msg/Empty` |
| 비상 정지 | `ros2 topic pub --once /ar/estop std_msgs/msg/Bool "{data: true}"` |
| 지금 미션 보기 | `ros2 topic echo /ar/mission_state` |

### launch 인자

| 인자 | 기본값 | 설명 |
|---|---|---|
| `missions_file` | `config/missions.yaml` | 미션 순서표 |
| `cmd_switch_config` | `config/cmd_switch.yaml` | 미션별 모드, 속도 상한 |
| `odom_topic` | `/odom` | 진행 거리용 odom |
| `use_lane_follower` | `true` | 차선 경로(`ar_lane_planner`) → `ar_plan_switch` → control(`ar_lane_follower`, `input_mode: plan_path`, 출력 `/ar/cmd/lane`) + `ar_slow_zone`. follower 는 `RUN_DRIVING` 일 때만 주행 |
| `use_start_line` | `true` | 흰 시작선 알림(`ar_start_line`). 끄면 거리로만 미션 진입 |
| `use_missions` | `true` | 미션 노드(보행자·3차선·라바콘·신호등 판정과 정지선·주차) + 라이다 점(`ar_lidar`) |

---

## 2. 미션 하나만 시험

진짜 미션 매니저 대신 가짜 상태를 보내서, 미션 노드 하나와 스위치만 띄웁니다.

```bash
ros2 launch ar_bringup mission_test.launch.py mission:=7          # 스위치 + 가짜 미션 상태(미션 7)
ros2 launch ar_bringup mission_test.launch.py mission:=3 template:=true mission_name:=pedestrian
```

| 도구 | 하는 일 |
|---|---|
| `ros2 run ar_bringup fake_mission_state.py <번호>` | "주행 중, 미션 <번호>" 상태를 20Hz로 계속 보냄. `--wait` 면 "출발 전"으로 시작, SIGUSR2 주행 / SIGUSR1 정지 |
| `ros2 run ar_bringup fake_done.py <이름>` | `/ar/mission/<이름>/done` true 1회 |
| `ros2 run ar_bringup drive_signals.py` | 신호를 받아 바로 발행: SIGUSR2 출발(`/ar/estop` false + `/ar/start`), SIGUSR1 정지(`/ar/estop` true), SIGHUP 다음 미션(`/ar/mission/manual_next`) |

### 차선 주행만 (미션 매니저 없이)

```bash
ros2 launch ar_bringup lane_test.launch.py [v_max:=0.6] [status_log:=...]   # 스위치 + 차선 계획/추종 + 가짜 미션 0(--wait)
pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   # 출발
pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   # 정지
```

차선 → 주차 자동 전환은 `ar_parking` 의 `lane_park_test.launch.py` 입니다.
라바콘만은 `ar_cones` 의 `cones_test.launch.py` 입니다.

> 가짜 도구는 **실제 주행 중인 로봇의 ROS 도메인에서 쓰면 안 됩니다.** 차가 엉뚱한 미션 상태를 받습니다.

### 라이다·카메라 BEV 정합 확인

```bash
# 카메라·ar_lane_perception·ar_lane_planner(/ar/lane/bev)가 떠 있어야 합니다. 라이다나 lidar_points 가 이미 떠 있으면 start_lidar:=false / start_points:=false
ros2 launch ar_bringup lidar_calib.launch.py      # ydlidar → ar_lidar lidar_points → lidar_overlay (/ar/lidar/overlay)
```

주행 노드는 띄우지 않습니다. `ydlidar_ros2_driver` 는 이 저장소가 아니라 `~/wego_ws` 에 있습니다 (먼저 source).

---

## 3. 설정 파일

| 파일 | 내용 | 할 일 |
|---|---|---|
| `config/missions.yaml` | 미션 순서, 미션별 거리·종료 방식 | **거리 값은 대략값입니다.** 도면·현장에서 실측해 고칩니다 (`# TODO` 주석) |
| `config/cmd_switch.yaml` | 미션별 스위치 모드, 속도 상한 | 미션 모드를 바꿀 때 고칩니다 (9개 배열, 인덱스 = 미션 번호) |
| `config/vehicle.yaml` | 차 보정값 공통: 카메라 장착·pitch·내부값 (#28) | 카메라 값은 **여기만** 고칩니다. 차선·주차·보행자·신호등 정지·시작선이 같이 씁니다. launch 는 이 파일을 노드 설정보다 먼저 넣습니다. 복사본이 생기면 `test_vehicle_config` 가 실패합니다. 라이다·odom 배율·IMU 는 실차 주행 후 튜닝해서 옮길 예정입니다 (파일 끝 주석) |

---

## 4. 빌드와 검증 (개발 PC)

```bash
# anaconda python이 PATH에 있으면 ROS 빌드가 깨집니다 (No module named 'em'). PATH에서 뺀 뒤:
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v anaconda | paste -sd:)
source /opt/ros/humble/setup.bash
colcon build --base-paths src && source install/setup.bash
colcon test && colcon test-result --verbose
```

| 테스트 | 확인 내용 |
|---|---|
| `test_autorace_launch` | autorace.launch.py(매니저·스위치만)를 띄워 대기(정지) → 출발 → 차선 추종 → 방지턱 진입 시 0.2 제한까지. **`/limo/ack_cmd` 를 내므로 구동부가 켜진 로봇에서는 `ROS_DOMAIN_ID` 를 바꿔 돌린다** |
