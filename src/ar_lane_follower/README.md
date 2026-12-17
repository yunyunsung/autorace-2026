# ar_lane_follower

**control**: 따라갈 경로 → 주행 명령. 차선 경로는 Pure Pursuit(속도 비례 전방주시) + 코너 래치, odom 지연 보상, 자이로 요 (실차 튜닝 그대로).
미션 경로(`ar_msgs/PlanPath` `PROFILE_MISSION`)는 `ar_path_tracker` 로, 미션마다 실차에서 맞춘 값(`profiles.<이름>`)으로 따라간다.
경로로 못 하는 동작은 `/ar/control/stop`(정지 유지)·`/ar/control/slow`(0.2 m/s 서행) Bool 로 받는다.
설계: [`docs/superpowers/specs/2026-11-15-plan-switch-control-design.md`](../../docs/superpowers/specs/2026-11-15-plan-switch-control-design.md).
동작은 `include/ar_lane_follower/pure_pursuit.hpp`·`control_mux.hpp` 머리 주석.

- 로직: `ControlMux`(경로 종류별 추종기 선택, 출처 전환 이어받기, stop·slow), `PurePursuit`, `ImuYaw`, `OdomBuffer` — ROS 를 모른다
- 노드: `lane_follower_node` — 토픽·파라미터만. 출발·정지는 미션 매니저 상태(`RUN_DRIVING`)로 정한다

## Subscribes
| 토픽 (파라미터) | 타입 |
|---|---|
| `/ar/lane/path` (`path_topic`) | ar_msgs/LanePath — `input_mode: lane_path`(기본, 기존 시험 launch) |
| `/ar/plan/path` (`plan_topic`) | ar_msgs/PlanPath — `input_mode: plan_path`(전체 실행, `ar_plan_switch` 가 고른 경로) |
| `/ar/control/stop`, `/ar/control/slow` (`stop_topic`, `slow_topic`) | std_msgs/Bool — `flag_timeout`(0.3 s) 넘게 안 오면 꺼짐, 미션 번호가 바뀌면 지움 |
| `/odom` (`odom_topic`) | nav_msgs/Odometry |
| `/imu` (`imu_topic`) | sensor_msgs/Imu |
| `/ar/mission_state` (`mission_state_topic`) | ar_msgs/MissionState — `RUN_DRIVING` 이면 주행, 아니면 정지. 주행 중 `state_timeout`(0.3 s) 넘게 끊기면 매 틱 0 (미션 매니저가 죽어도 달리지 않음) |

## Publishes
| 토픽 (파라미터) | 타입 | 주기 |
|---|---|---|
| `/ar/cmd/lane` (`cmd_topic`) | ackermann_msgs/AckermannDrive | `rate` (주행 중에만) → ar_cmd_switch (`lane_topic`) |
| `/ar/lane_follower/status` (`status_topic`) | ar_msgs/LaneFollowerStatus — `mission_path` true 면 미션 경로 추종 중 (차선 값 conf·offset 등은 멈춤) | 5Hz |

출발: `ros2 topic pub --once /ar/start std_msgs/msg/Empty` (미션 매니저가 `RUN_DRIVING` 으로). `SIGINT`·`SIGTERM` 은 정지 명령 후 종료.
출발 전 정지 중(`RUN_WAITING`)에 IMU 자이로 바이어스를 보정한다.

## Parameters
`config/lane_follower.yaml` 에 전부 있고 기본값은 코드에 없다. 주행 튜닝은 `v_max`, `k_gain`, `steer_scale`, `Ld_min`/`Ld_max`.
속도별 실차 튜닝 (11-07): v_max 0.40 → Ld_min 0.80, k_gain 2.9 | 0.90 이상 → 1.10, 3.1 | 1.10 → 1.20, 3.1.
속도를 바꾸면 YAML 의 Ld_min·Ld_max·k_gain 을 이 표대로 손으로 맞춘다 (`lane_drive.launch.py` 인자로도 덮어쓸 수 있다).

속도별 조향 모델 (#28): 노드를 시작할 때 `v_max` 가 `low_speed.v_upto`(0.8) 이하면 `low_speed.*`(라바콘 실차 값)로 바꾸고 곡선 로직(코너 래치·끊김 회전·요레이트 감쇠)을 끈다.

실행 중 변경 (`ros2 param set /lane_follower <이름> <값>`, 다음 틱부터): 차선 추종 값(`v_max` 제외), `flag_timeout`(> 0), `slow_speed`(≥ 0), `state_timeout`(> 0),
`profiles.<이름>.<값>` (예: `profiles.cones.speed 0.5`). 토픽·`rate`·`input_mode`·`profiles` 목록, 조향 모델을 고르는 `v_max`·`low_speed.*` 처럼
시작할 때만 읽는 값은 실패로 돌려준다 (`include/ar_lane_follower/runtime_params.hpp`). 여러 값을 같이 보내 하나라도 거부되면 하나도 안 바뀐다.

## Test
```bash
colcon build --packages-select ar_lane_follower --cmake-args -DBUILD_TESTING=ON
./build/ar_lane_follower/test_pure_pursuit
```
기준값은 옛 Python 제어기(`autorace_control/follower.py`)의 틱별 출력 (`test/make_fixtures.py`).

`test_control_mux`: 차선 경로는 PurePursuit 단독과 틱마다 같은 출력, 미션 경로(cones 값)는 PathTracker 단독과 같은 출력, 차선→미션 전환 때 0 부터 다시 가속하지 않음, 래치가 미션 경로·차선 복귀로 넘어가지 않음, stop(감속·timeout 해제)·slow(0.2 상한)·미션 번호 변경 시 해제, 모르는 프로파일 무시, 실행 중 slow_speed·flag_timeout·프로파일 값 변경 반영, `mission()` 표시, 미션 상태가 끊기면 매 틱 0 (서행 구간에서도 0.2 를 넘지 않음)·다시 오면 0 부터 재출발.

`test_runtime_params`: `ros2 param set` 이 실제 설정에 들어감 (profiles·flag_timeout·slow_speed·차선 값), 시작할 때만 읽는 값(`v_max`·`low_speed.*` 포함)·잘못된 값은 거부, 거부되면 같이 온 값도 그대로.
`test_pure_pursuit` SpeedModel: 0.8 이하는 라바콘 값·곡선 로직 끔, 1.1 은 차선 값 그대로.
