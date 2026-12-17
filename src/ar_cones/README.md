# ar_cones

미션 8 라바콘 협로 통과. 규정: "차선과 무관하게 임의 배치된 라바콘의 **안쪽 경로**를 주행하여 통과" (전도·표식 이탈 시 개당 −1점,
체크포인트 거리 비례 점수, 이 구간은 차로 이탈 감점 없음). 도면상 갈림길 합류 뒤 왼쪽 직선(흰 선 두 개 사이) 구간이다.

라이다 점(`ar_lidar` 의 `/ar/lidar/points_base`, 카메라 BEV 와 같은 base_link 좌표)을 덩어리(콘)로 묶고, **마주보는 콘쌍(게이트)의
가운데를 이은 중심선**을 협로 안에서 덜 꺾이게 편 뒤, `ar_path_tracker`(Pure Pursuit)로 Ld 0.4m, 0.8m/s 로 따라간다.
요(yaw)는 odom 대신 IMU 자이로 적분을 쓴다 (`use_imu`).
**현장에서 만지는 값은 노란 상자 3개(`points.*`)뿐이다.**

- 미션 시작·끝: 미션 매니저(odom·IMU 구간)가 정한다. 이 노드는 `/ar/mission_state` 가 미션 8 + `RUN_DRIVING` 일 때만 명령을 낸다.
- 콘 인지(인지 모델 바운딩박스)는 아직 없다. 들어오면 그걸로 콘 점만 남기는 데 쓴다 (아직 안 붙임).

| 파일 | 내용 (ROS 를 모름) |
|---|---|
| `midline.hpp/cpp` | 점 거르기 → 중심선. 동작은 헤더 머리 주석 |
| `cone_mission.hpp/cpp` | 미션 상태에 따른 동작 (추종 / 정지 / 직진) |
| `cone_view.hpp/cpp` | 확인용 BEV 그림 |
| `cone_node.cpp` | 노드: 토픽·파라미터만 |

## 동작

```mermaid
flowchart LR
    P["/ar/lidar/points_base"] --> F["노란 상자 안 점만<br/>(차체 안 점은 버림)"]
    F --> C["덩어리 = 콘<br/>(붙은 콘은 나눔)"]
    C --> G["콘 줄 정하기 →<br/>마주보는 콘쌍 가운데"]
    G --> S["스무딩 · 상자 끝까지 늘이기 ·<br/>협로 안에서 펴기"]
    S --> T["ar_path_tracker<br/>Ld 0.4, v 0.8, odom·IMU 고정"]
    T --> O["/ar/cmd/cones"]
```

중심선 (`midline.cpp`, `use_gate: true`):
1. 상자 안 점을 `cluster_tol` 간격으로 묶어 덩어리를 만든다 (`cluster_min` 개 미만은 노이즈, 차 옆 `cluster_near_x` 안은 점 1개도 콘).
   대각선이 `cone_max_len` 보다 긴 덩어리는 붙은 콘으로 보고 10cm 조각으로 나누고, 차 옆 `piece_max_y` 밖의 조각은 장애물로만 쓴다.
2. 콘 줄 정하기 (`pair_rows`): 차에서 `seed_max` 안의 왼쪽·오른쪽 콘에서 시작해 줄을 잇는다. 같은 줄 콘끼리는 짝짓지 않는다.
3. 콘 줄 방향 기준으로 협로를 가로지르는 콘쌍(폭 `gate_min_w`~`gate_max_w`)의 가운데(게이트)를 잇는다.
   폭은 대각선 쌍까지 넣은 평균이라 곡선에서 넓어지는 폭을 반영한다 (직각 폭만 쓰면 곡선에서 더 불안했다, 실차).
4. 한 줄만 보이면 그 줄에서 직전에 잰 폭의 절반(없으면 `half_init`)만큼 차 쪽을 경로로 한다 (`row_link` 간격 안의 콘을 한 줄로 본다).
5. 공간 스무딩(`spline_step`) → 직전 경로와 블렌딩(`gate_smooth`) → 짧으면 상자 끝까지 늘이기(`extend_max_deg`·`extend_max_len`)
   → 협로 안에서 펴기(`straighten*`: 콘 점에서 차 반폭 + `straighten_margin` 이상, 중심선에서 `straighten_max_dev` 이내).
6. 벽·가로막힘으로 보고 서는 판정은 없다 (협로에 벽이 올 일이 없어 11-10 에 뺐다. 정면 콘을 벽으로 보고 섰었다).

| 단계 (`/cones/debug` 두 번째 칸) | 조건 | 주행 |
|---|---|---|
| `approach` | 구간에 들어왔는데 아직 중심선이 없음 | 진입할 때 방향으로 직진 |
| `track` | 중심선 있음 | 중심선 추종 (스캔마다 새로, 스캔 시각 odom 에 고정) |
| `coast` | 중심선을 본 뒤 없어짐 (출구) | 그 순간 차 방향으로 직진 |
| 정지 | 라이다 점이 0.5초 넘게 안 옴 | 감속 정지 |

## 현장에서 맞추기

```bash
ros2 launch ar_cones cones.launch.py standalone:=true debug_image:=true   # 차는 세워 둔 채로
ros2 run rqt_image_view rqt_image_view /cones/bev
# 상자 등 값은 config/cones.yaml 에서 고치고 다시 실행한다 (실행 중 ros2 param set 은 거부)
```

BEV 그림: 노란 상자 = 점 거르기 영역, 회색 = 버린 점, 흰 점 = 쓰는 점, 초록 = 중심선, 분홍 + = 목표점, 흰 사각형 = 차. 10cm 눈금.

| 파라미터 | 값 | 맞추는 법 |
|---|---|---|
| `points.y_left`, `points.y_right` | 0.5 | 양쪽 콘 줄이 다 상자 안에 들어오고, 협로 밖 벽·사람은 안 들어오게. 넓히면 오히려 나빠졌다 (아래 시뮬) |
| `points.x_max` | 1.2 | 앞으로 볼 거리 |
| `path_tracker.speed` | 0.6 | 11-19 0.8 → 0.6 (사진으로 복원한 배치 시뮬: 0.8 은 A 길 92 %, 0.6 은 97 %) |
| `path_tracker.lookahead` | 0.4 | 11-12 실차 튜닝값 (0.35 는 콘에 부딪힘) |
| `path_tracker.steer_scale` | 1.6 | 11-12 실차 튜닝값. 차가 명령보다 덜 꺾이면 굽은 협로에서 콘을 친다 |
| `path_tracker.k_gain` | 1.0 | 11-13 실차. 실제 조향이 명령의 0.85~0.94 배라 1.5 면 굽은 곳에서 안쪽 줄 콘에 붙었다 |

나머지 값(덩어리·게이트·펴기·콘 줄)은 시뮬과 bag 으로 정한 값이라 현장에서 바꾸지 않는다. 설명은 `config/cones.yaml` 주석.

`ar_path_tracker` 의 `steer_scale` 확인: `ros2 launch ar_path_tracker path_tracker_test.launch.py path_type:=lane_change offset:=0.55` 로
옆으로 0.55m 옮겨 가 보고 줄자로 잰다 (모자라면 ↑).

**YAML 없이 띄우면 조향이 `ar_path_tracker` 기본값(Ld 0.80, k_gain 2.9)이 되므로 항상 launch 로 띄운다.**

## 입출력

### Subscribes
| 토픽 (파라미터) | 타입 |
|---|---|
| `/ar/mission_state` | ar_msgs/MissionState (`standalone` 이면 안 씀) |
| `/ar/lidar/points_base` (`points_topic`) | sensor_msgs/PointCloud2 (x, y float32, base_link) |
| `/odom` (`odom_topic`) | nav_msgs/Odometry (없으면 경로를 차 기준으로만 씀) |
| `/imu` (`imu_topic`, `use_imu` 일 때) | sensor_msgs/Imu: 요를 자이로 적분으로. 출발 전 정지 `imu_bias_sec` 동안 바이어스를 잡고, 끊기면 odom 요 |
| `/ar/cones/enable` (`enable_topic`, `standalone` 일 때만) | std_msgs/Bool |

### Publishes
| 토픽 (파라미터) | 타입 | 주기 |
|---|---|---|
| `/ar/cmd/cones` (`cmd_topic`) | ackermann_msgs/AckermannDrive (main 의 ar_cmd_switch, `MISSION` 모드). `cmd_stamped` 면 AckermannDriveStamped | 20Hz, 동작 중만 |
| `~/debug` (`/cones/debug`) | std_msgs/String: 단계, 쓴 점/전체 점, 중심선 길이, 협로 폭, 속도, 조향 | 스캔마다 |
| `~/bev` (`/cones/bev`) | sensor_msgs/Image bgr8 (`debug_image` 일 때, 구독자가 있을 때만) | 스캔마다 |

## 실행

실차 시험 (미션 매니저 없이 가짜 미션 상태 8, 대회와 같은 `/ar/mission_state` 모드). 구동부(`limo_base`)와 라이다 드라이버(ydlidar)는 따로 켜 둔다. 라이다는 띄운 뒤 configure → activate 까지 해야 `/scan` 이 나온다 (`ar_bringup` README 「0. 실차 준비」):

```bash
ros2 launch ar_cones cones_test.launch.py [speed:=0.8] [lookahead:=0.4]     # 정지 상태로 대기 (비우면 cones.yaml 값)
pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'     # 출발
ros2 topic echo /cones/debug --field data   # 단계, 점 수, 중심선 길이, 협로 폭, 속도, 조향
pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'     # 정지 (콘을 치거나 협로를 벗어나면)
```
녹화 (`tools/bag_replay.sh` 로 다시 돌리려면 `/ar/lidar/points_base` 와 `/odom` 이 꼭 있어야 한다):

```bash
ros2 bag record -o ~/bags/cones_$(date +%m%d_%H%M%S) /scan /ar/lidar/points_base /odom /imu \
  /camera/color/image_raw/compressed /cones/bev /cones/debug /ar/cmd/cones /limo/ack_cmd /ar/mission_state
```
녹화 영상: `python3 src/ar_cones/tools/bag_video.py <bag 폴더>`

`cones_test.launch.py` = `ar_cmd_switch` + `lidar_points` + `cones_node` + `fake_mission_state.py 8 --wait`. 인자 `speed`, `lookahead`, `steer_scale`, `debug_image`.

손으로 띄울 때:

```bash
# 대회: 미션 매니저·main 의 ar_cmd_switch 와 같이 (라이다·lidar_points 는 따로)
ros2 launch ar_cones cones.launch.py

# 단독 실차 시험: 라이다 드라이버 + lidar_points + ar_cmd_switch + 가짜 미션 상태(미션 8, ar_bringup fake_mission_state.py) 같이 띄움
ros2 launch limo_base limo_base_ackerman.launch.py                    # 구동부 (다른 터미널)
ros2 launch ar_cones cones.launch.py standalone:=true debug_image:=true
ros2 topic pub --once /ar/cones/enable std_msgs/Bool "{data: true}"   # 출발, false 면 정지
```

## 시험

```bash
colcon build --packages-up-to ar_cones --cmake-args -DBUILD_TESTING=ON
./build/ar_cones/test_cones                                                   # 단위 + 폐루프 (배치 10 × 시작 자세 9, cones.yaml 값·0.8m/s)
SIM_GAIN=0.7 ./build/ar_cones/test_cones --gtest_filter=ConeSim.All*          # 차가 덜 꺾일 때 (기본 0.9)
SIM_RAND=60 ./build/ar_cones/test_cones --gtest_filter=ConeSim.Random         # 무작위 배치
SIM_SWEEP=1 ./build/ar_cones/test_cones --gtest_filter=*Sweep                 # Ld·속도·조향 배율 민감도 표
SIM_ONE="weave A0.20|0.08|0|1.0" ./build/ar_cones/test_cones --gtest_filter=*One   # 한 경우 틱별 기록 (배치|옆|틀어짐°|조향 배율)
src/ar_cones/tools/bag_check.sh <bag 폴더> <출력 폴더>                           # bag → [카메라 | BEV] 그림 + 디버그 줄
```

폐루프 시뮬: 콘(라이다 높이 반지름 3.5cm)에 0.5° 간격 광선을 쏘아 라이다 점을 만들고(가림 포함, 잡음 ±1cm), 20Hz 제어·10Hz 스캔·
명령 지연 100ms·뒷바퀴 축 자전거 모델로 돌린다. 성공 = 콘(바닥 반지름 4.5cm)에 안 닿고, 협로 밖으로 안 나가고, 끝까지 감.

- 배치 10: 직선 협로(폭 0.60 / 0.50 / 0.44m), 굽이 협로(±0.20m), 옆으로 0.30m 옮겨 가는 협로, 점점 휘는 협로, 좌우 엇갈림, 콘 위치 ±4cm, 콘 간격 0.8m, 협로 옆 벽
- 시작 자세 9: 협로 입구 0.6m 앞에서 가운데 / 옆 ±8cm / 틀어짐 ±12·15·25°

폐루프 시험(`ConeSim.AllLayoutsAllStarts`)은 `cones.yaml` 값(Ld 0.4, steer_scale 1.6, k_gain 1.0, 게이트·펴기)과 0.8m/s 로 돈다 (실패 1회까지 통과).

| 조건 (cones.yaml, 11-14) | 90회 중 실패 | 최소 여유 |
|---|---|---|
| 실제 조향 = 명령 × 1.0 | 1 | 3.8cm |
| 실제 조향 = 명령 × 0.9 (bag 실측, 시험 기본) | 1 | 4.8cm |
| 실제 조향 = 명령 × 0.7 | 1 | 2.5cm |
| 0.6m/s (× 0.9) | 1 | 5.3cm |

실패 1회 = 좌우 엇갈림 배치에서 25° 틀어져 출발해 협로 밖으로 나간 경우. 한 줄의 첫 콘을 정면으로 보고 반대쪽 줄은 상자 밖이라 어느 줄인지 알 수 없다.
상자를 넓히면(0.6, 0.7m) 협로 옆 벽이 들어와 실패가 4~5회로 늘었다. 차선 추종으로 들어오면 진입 각도는 보통 ±10° 안이다.

## bag 확인 (2026-11-10 실내 콘 협로 bag 8개)

차를 손·조종으로 움직인 개루프 bag 이라 "그 자리에서 어떤 중심선을 만드나"까지만 본다.

- 8개 모두 중심선이 콘 두 줄 사이 가운데에 잡힌다 (협로 폭 중앙값 0.41~0.74m). 비스듬히 들어간 장면에서도 협로 방향으로 꺾는다.
- 끝에서 벽을 마주 보면: (그때는) 0.45m 안이면 정지(bag1), 그보다 멀면 중심선을 벽 앞에서 끊었다(bag7). 11-10 에 이 정지 판정을 뺐다.
- odom (bag 7·8): 0.5초 떨어진 스캔을 odom 이동량으로 겹치면 1~2cm 로 맞는다 (안 옮기면 6~10cm). 지연 보정에 써도 된다.

## 한계

- 실차: 11-12·11-13 에 0.6·0.8m/s 로 주행했다. 게이트 x·y 평균(곡선 안쪽 치우침 줄이기)은 녹화 프레임으로만 확인했다.
- 콘 두 줄 협로를 가정한다 (규정: 콘 "안쪽 경로"). 한 줄 슬라럼이면 맞지 않는다.
- 명령은 `ar_cmd_switch` 약속대로 AckermannDrive 로 낸다. `cmd_stamped: true` 는 옛 lane-control 계열 스위치(AckermannDriveStamped)용으로만 남겨 두었다.
