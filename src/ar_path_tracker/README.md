# ar_path_tracker

미션 공통 조향. **3차선 회피(7), 라바콘(8), 주차(4)** 미션 노드가 각자 경로(점 목록)만 만들면, 이 라이브러리가 속도·조향각을 정한다. 세 미션이 조향을 따로 짜면 튜닝이 세 번이고 품질이 제각각이 되므로 한 곳에 모았다 (mission-manager 설계 11장 #1).

- 로직: `PathTracker`, `steer_to_point()` — ROS 를 모른다 (`include/ar_path_tracker/path_tracker.hpp` 머리 주석에 동작 전부)
- ROS 도우미: `ros_params.hpp` — `path_tracker.*` 파라미터 읽기 (헤더만)
- 실차 시험 노드: `path_tracker_test_node` — 정해진 경로를 한 번 따라가고 끝 오차를 찍음

## 동작 요약

| 항목 | 내용 |
|---|---|
| 조향 | Pure Pursuit (뒷바퀴 축 기준). 경로 위 투영점부터 `lookahead` 떨어진 점 → κ = `k_gain`·2y/(x²+y²) → δ = atan(wheelbase·κ) × `steer_scale` |
| 기본값 | 차선 추종 v 0.40 실차 튜닝값: `lookahead` 0.80, `k_gain` 2.9, `steer_scale` 1.4 (`ar_lane_follower/config/lane_follower.yaml` 주석) |
| 속도 | `speed` 0.4 m/s 고정. 경로마다 따로 줄 수 있음 (주차 후진 0.2 등) |
| 끝 정지 | `stop_at_end` 면 남은 거리 d 에서 √(2·`goal_decel`·d) 이하로 줄이고 `goal_tol` 안에서 정지, 상태 `kReached` 유지 |
| 끝 정렬 | 경로 끝 너머는 마지막 선분 연장선에서 목표점을 잡아, 끝에서 차가 경로 방향으로 선다 |
| 후진 | `reverse = true`. 같은 식, 목표점이 차 뒤. 전진↔후진 전환은 속도 0 을 거친다 |
| 지연 보상 | 경로를 만든 순간의 odom 포즈와 같이 주면 world 에 고정해 지금 차 기준으로 옮겨 쓴다 |
| 끊김 | 계속 갱신하는 경로(`stop_at_end = false`)가 `path_timeout` 넘게 안 오면 정지. world 경로인데 포즈가 없어도 정지 |
| 출력 제한 | 가속 `a_max`, 감속 `d_max`, 조향각 ±`steer_max`, 조향각 변화율 `steer_rate` |

차선 추종(`ar_lane_follower`)과 다른 점: 코너 래치·인식 끊김 회전이 없다. 미션 경로는 라이다·odom 으로 만든 실제 기하라서, `k_gain` 2.9 가 차선 경로의 곡률 과소를 보정하던 몫까지 들어 있다면 미션에서는 일찍 꺾을 수 있다 (아래 시뮬).

## 미션별 쓰는 법

```cpp
#include "ar_path_tracker/path_tracker.hpp"
#include "ar_path_tracker/ros_params.hpp"
using namespace ar_path_tracker;

PathTracker tracker_(declare_tracker_config(*this));   // 생성자에서. path_tracker.* 파라미터

// 경로가 새로 나올 때 (pts: 차 기준 점, 진행 순서대로, 5~10cm 간격이면 충분)
tracker_.set_path(pts, odom_at(scan_stamp), now_s, {/*reverse*/ false, /*stop_at_end*/ true, /*speed*/ 0.0});

// 제어 타이머마다
TrackerOutput o = tracker_.step(now_s, odom_latest(), dt);
ackermann_msgs::msg::AckermannDrive cmd;
cmd.speed = o.speed;
cmd.steering_angle = o.steering_angle;
pub_->publish(cmd);                                    // /ar/cmd/<미션 이름>
if (o.state == TrackerState::kReached) { /* 다음 단계 또는 done */ }
```

| 미션 | 경로 | 옵션 |
|---|---|---|
| 7 3차선 | 정차 LIMO 를 보고 옆 차로 중심으로 옮겨가는 경로 (odom 고정). 예: 시험 노드 `lane_change` 와 같은 코사인 곡선 | `stop_at_end = false` 로 매번 갱신하거나, 한 번 만든 경로를 `true` 로 |
| 8 라바콘 | 라이다 스캔마다 좌우 콘 사이 중점들 (차 기준) | `stop_at_end = false`, 포즈는 스캔 시각 odom (없으면 `nullopt`) |
| 4 주차 | 미리 계획한 world 경로 1~2개 (전진 진입, 또는 전진 후 후진) | `set_world_path`, `stop_at_end = true`, 후진은 `reverse = true, speed 0.2` 처럼 |

점 하나만 있으면 (예: 콘 사이 틈 한 점) `steer_to_point({x, y}, cfg)` 로 조향각만 받아도 된다.

CMake (미션 패키지):
```cmake
find_package(ar_path_tracker REQUIRED)
target_link_libraries(<노드> ar_path_tracker::path_tracker)
ament_target_dependencies(<노드> rclcpp ...)   # ros_params.hpp 를 쓰면 rclcpp 필요
```
`package.xml` 에 `<depend>ar_path_tracker</depend>`.

## Subscribes (시험 노드)
| 토픽 (파라미터) | 타입 |
|---|---|
| `/odom` (`odom_topic`) | nav_msgs/Odometry |
| `/ar/path_test/start` (`start_topic`) | std_msgs/Empty — 지금 위치에서 경로를 만들고 출발 |

## Publishes (시험 노드)
| 토픽 (파라미터) | 타입 |
|---|---|
| `/ar/cmd/three_lane` (`cmd_topic`) | ackermann_msgs/AckermannDrive → ar_cmd_switch (미션 7 `MISSION` 모드) |

신호: `SIGUSR2` 출발, `SIGUSR1` 정지, `SIGINT`·`SIGTERM` 정지 명령 후 종료.

## Parameters
`config/path_tracker.yaml` (`path_tracker.` 접두어, 미션 노드도 같은 이름):

| 이름 | 기본 | 뜻 |
|---|---|---|
| `speed` | 0.4 | 주행 속도 [m/s] |
| `lookahead` | 0.80 | 전방주시 [m] (차선 추종 Ld_min) |
| `k_gain` | 2.9 | 조향 이득 (차선 추종 v 0.40) |
| `wheelbase` | 0.20 | [m] |
| `steer_scale` | 1.4 | 조향각 배율 (차선 추종과 같음) |
| `steer_max` | 0.50 | 조향각 한계 [rad] |
| `steer_rate` | 1.6 | 조향각 변화율 [rad/s] |
| `a_max` / `d_max` | 0.6 / 1.5 | 가속·감속 [m/s²] |
| `goal_decel` | 0.5 | 끝 정지 감속 [m/s²] |
| `goal_tol` | 0.03 | 끝 도착 판정 [m] |
| `path_timeout` | 0.5 | 갱신 경로 끊김 판정 [s] |

시험 노드만: `config/path_tracker_test.yaml` 의 `path_type`(straight | lane_change | reverse), `length`, `offset`, `change_start`, `change_length`.

## 시험

```bash
colcon build --packages-select ar_path_tracker --cmake-args -DBUILD_TESTING=ON
./build/ar_path_tracker/test_path_tracker
```
폐루프(뒷바퀴 축 자전거 모델, 명령 지연 2틱 = 100ms, 20Hz, 기본값)로 확인한 것: 12cm 옆 출발 직진 수렴, 차선 변경 0.55m(1.2m 구간)
넘침 < 3cm·끝 2cm 안, 끝 정지 ±3cm, 5cm·5° 틀어진 후진 1.2m 끝 횡오차 < 2cm·요 < 3°, 전진→후진 0 경유, 차 기준 경로 매 틱 갱신, 끊김 정지.

차선 변경 0.55m / 1.2m, 0.4m/s 시뮬 비교 (odom 완벽 가정):

| 설정 | 최대 횡오차 | 넘침 | 비고 |
|---|---|---|---|
| Ld 0.80, k_gain 2.9, steer_scale 1.4 (기본, 배율이 실차 덜 꺾임 보정인 경우) | 11.3cm | −0.5cm | 경로보다 일찍 옆으로 감 |
| 같은 값, 배율이 추가 이득인 경우 | 12.3cm | −0.6cm | |
| Ld 0.80, k_gain 1.0 (순수 기하) | 9.1cm | +2.3cm | |
| Ld 0.45, k_gain 1.0 | 2.8cm | +1.7cm | |

## 실차 확인 (아직 안 함)

```bash
ros2 launch limo_base limo_base_ackerman.launch.py                  # 구동부 (다른 터미널)
ros2 launch ar_path_tracker path_tracker_test.launch.py path_type:=lane_change offset:=0.55
ros2 topic pub --once /ar/path_test/start std_msgs/Empty           # 출발. 끝나면 "도착: 진행 … 옆 … 요 …" 로그
```
런치는 `ar_cmd_switch`(`ar_bringup/config/cmd_switch.yaml`)와 가짜 미션 상태(`fake_mission_state.py 7`)를 같이 띄운다. 미션 7(three_lane)은 `MISSION` 모드라 시험 노드 명령이 그대로 나간다. 출발 전에는 시험 노드가 명령을 내지 않으므로 스위치가 정지를 낸다.

1. `lane_change` 를 줄자로 잰다. 실제 옆 이동이 0.55m 보다 모자라면 `steer_scale` ↑ (차선 추종은 1.4 를 쓰지만 그건 경로 곡률 보정까지 섞인 값이라 그대로 가져오지 않았다).
2. Ackermann 모드 odom 이 실제 움직임과 맞는지도 같이 본다. 로그 오차는 작은데 줄자가 다르면 odom 문제다 (차선 추종은 요를 IMU 로 바꿔 쓴다).
3. `reverse` 로 후진 직진, 끝 정지 오차.
