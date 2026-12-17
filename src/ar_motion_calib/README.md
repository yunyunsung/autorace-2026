# ar_motion_calib

T자 주차 오차 예산에 필요한 **저속 주행 특성**(회전반경, 정지거리, 직진 거리, 주차 회전)을 실차에서 재는 측정 도구입니다. 정해진 명령을 스스로 실행하고, 결과를 YAML로 남깁니다. 원 주행 결과로는 **1행 2열 주차 계획**(우회전 시작점과 여유)까지 계산합니다.

- 근거: [`docs/parking/T자주차_설계자료.md`](../../docs/parking/T자주차_설계자료.md) 5절 오차 예산. 가장 큰 미지수가 저속 회전반경 R입니다.
- 위치는 `/odom`의 **바퀴 속도(`twist.linear.x`) + IMU 자이로 z**로 직접 적분합니다. `/odom`의 pose와 방향은 쓰지 않습니다([`docs/parking/구간초기화_방법론.md`](../../docs/parking/구간초기화_방법론.md)).
- 명령은 `/ar/cmd/parking`으로 내고 `ar_cmd_switch`를 거칩니다. `/limo/ack_cmd`는 직접 내지 않습니다.

---

## 1. 실행

```bash
# 터미널 1: 구동부 드라이버 (/odom, /imu 를 내고 /limo/ack_cmd 를 받음)
ros2 launch limo_base limo_base_ackerman.launch.py

# 터미널 2: 시험 하나 (스위치 + 가짜 미션 상태 4 + 측정 노드). 끝나면 저절로 내려감
ros2 launch ar_motion_calib motion_calib.launch.py test:=circle speed:=0.2 steer:=-0.5

# (선택) 터미널 3: 원자료 녹화. 보내 주면 bag 으로 더 자세히 분석
ros2 bag record -o calib_$(date +%m%d_%H%M) /odom /imu /limo/ack_cmd /ar/cmd/parking
```

1. 시작하면 **2초 동안 정지**해서 자이로 바이어스를 잽니다. 이때 차를 건드리지 마세요.
2. 출발 → 시험 → 정지 → 결과 출력 순서로 진행합니다.
3. 결과는 화면과 `~/ar_calib/<날짜_시각>_<시험>.yaml`에 남습니다.

> 가짜 미션 상태를 쓰므로 **대회 주행 중인 ROS 도메인에서 쓰면 안 됩니다** (`ar_bringup` 가짜 도구와 같은 주의).

---

## 2. 측정 순서 (각 2번씩, 총 약 20분)

| # | 목적 | 명령 (`ros2 launch ar_motion_calib motion_calib.launch.py` 뒤에) | 공간 | 줄자 |
|---|---|---|---|---|
| 1 | **R, 오른쪽 전진** (주차에 쓰는 조합) | `test:=circle speed:=0.2 steer:=-0.5` | 지름 약 1.2 m | |
| 2 | R, 왼쪽 전진 | `test:=circle speed:=0.2 steer:=0.5` | 〃 | |
| 3 | R, 오른쪽 후진 | `test:=circle speed:=-0.2 steer:=-0.5` | 〃 | |
| 4 | R, 왼쪽 후진 | `test:=circle speed:=-0.2 steer:=0.5` | 〃 | |
| 5 | R, 오른쪽 전진 0.3 m/s (속도 영향) | `test:=circle speed:=0.3 steer:=-0.5` | 〃 | |
| 6 | 정지거리 0.2 m/s | `test:=stop speed:=0.2 distance:=0.6` | 직선 1 m | |
| 7 | 정지거리 0.3 m/s | `test:=stop speed:=0.3 distance:=0.6` | 직선 1 m | |
| 8 | **직진 거리** (odom 배율) | `test:=straight speed:=0.2 distance:=1.25` | 직선 1.6 m | ✔ |
| 9 | **주차 회전** (실제 동작) | `test:=turn speed:=0.2 steer:=-0.5 distance:=0.3 post_distance:=0.1 angle_deg:=90` | 1 m × 1 m | ✔ |

- 바닥은 **실제 트랙(현수막)** 위에서 재야 합니다. 바닥 재질에 따라 미끄러짐이 달라집니다.
- 9번 결과로 오차가 보이면 `lead_deg:=2`처럼 조향을 일찍 푸는 값을 바꿔 다시 잽니다.

### 줄자로 재는 법 (8, 9번)

1. 출발 전 **앞범퍼 중앙** 바로 아래 바닥에 테이프로 점을 찍고, 차 진행 방향으로 30 cm 앞에도 점을 하나 더 찍습니다(처음 방향 기준선).
2. 끝난 뒤 앞범퍼 중앙 바로 아래 바닥 위치를 잽니다.
   - **8번:** 두 점 사이 거리를 결과 YAML의 `tape.distance`에 적습니다.
   - **9번:** 처음 방향 기준선을 따라 앞으로 간 거리를 `tape.bumper_x`에, 기준선에서 왼쪽으로 떨어진 거리를 `tape.bumper_y`에 적습니다. 오른쪽이면 음수입니다. 가능하면 차 방향 변화 각(오른쪽 회전이면 음수)을 `tape.yaw_deg`에 적습니다.

### 결과 보내기

`~/ar_calib/` 폴더의 YAML 전부(줄자 값 적은 것)와, 녹화했다면 bag을 보내 주세요. 이 값으로 다음을 계산합니다.
- 회전반경 R의 평균과 흔들림
- 바퀴 거리의 배율 오차 (8번 줄자 대비)
- 주차 회전의 예측 대비 실제 오차 (9번 줄자 대비)
- 최종 주차 오차 예산

---

## 3. 결과 항목

| 시험 | 항목 | 뜻 |
|---|---|---|
| 공통 | `ok`, `reason` | 성공 여부, 중단 이유 |
| 공통 | `gyro_bias` | 출발 전 정지 2초 동안 자이로 평균 [rad/s] |
| circle | `radius` | 뒷축 중앙 회전반경 = 거리 / 회전각 (처음 30° 뺀 360°) [m] |
| circle | `l_eff` | 유효 축거 = R · tan\|steer\| [m] (드라이버 값 0.20과 비교) |
| circle | `mean_speed`, `yaw_rate`, `measured_deg` | 측정 구간 평균 속도, 회전 속도(왼쪽 +), 실제 측정한 회전량 |
| circle (오른쪽 전진만) | `parking_plan.*` | 이 R로 1행 2열 전면 진입할 때 우회전 시작점(시작선 기준), 북쪽 차선 여유, 양옆 칸 선 여유, 칸 여유, 허용 R 오차 |
| stop·straight·turn | `dist_at_stop_cmd`, `stop_distance`, `stop_time`, `total_distance` | 정지 명령까지 거리, 정지 명령 → 완전 정지 거리·시간, 전체 거리 |
| turn | `final_pose`, `final_yaw_deg`, `turn_deg` | 출발 기준 뒷축 최종 위치(x 앞, y 왼쪽)와 방향 |
| turn | `bumper` | 출발 때 앞범퍼 중앙 기준 최종 앞범퍼 중앙 (줄자 `tape`와 비교) |

---

## 4. 안전

| 상황 | 동작 |
|---|---|
| `\|speed\|`가 0이거나 `max_speed`(0.4) 초과, `\|steer\|` > `max_steer`(0.5) | 노드가 시작하지 않음 |
| 출발 전 odom·imu가 안 옴 | 정지한 채 기다림 (2초마다 경고) |
| 주행 중 odom·imu가 `sensor_timeout`(0.2초) 넘게 끊김 | 즉시 정지 명령 + 중단 |
| 전체 시간이 `timeout`(40초) 초과 | 즉시 정지 명령 + 중단 |
| Ctrl+C, 시험 끝 | 정지 명령 3번 후 종료. 스위치도 0.3초 입력이 없으면 정지 |
| 그 밖 비상 | `ros2 topic pub --once /ar/estop std_msgs/msg/Bool "{data: true}"` (스위치가 정지) |

---

## 5. 입출력 인터페이스

### Subscribed Topics (입력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/odom` (`odom_topic`) | `nav_msgs/msg/Odometry` | `twist.twist.linear.x`만 씀 (바퀴 속도) |
| `/imu` (`imu_topic`) | `sensor_msgs/msg/Imu` | `angular_velocity.z` (주기마다 평균) |

### Published Topics (출력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/ar/cmd/parking` (`cmd_topic`) | `ackermann_msgs/msg/AckermannDrive` | 시험 명령, 50 Hz. `ar_cmd_switch`가 미션 4일 때 받아서 `/limo/ack_cmd`로 보냄 |
| `~/status` | `std_msgs/msg/String` | 단계: `settle` `run` `turn` `post` `stopping` `done` `aborted` |

### Parameters

| 이름 | 기본값 | 설명 |
|---|---|---|
| `test` | `circle` | `circle` / `stop` / `straight` / `turn` |
| `speed` | `0.2` | [m/s], 음수 = 후진 |
| `steer` | `-0.5` | [rad], + = 왼쪽 (circle, turn) |
| `angle_deg` | `360.0` | circle: 측정 회전량 / turn: 목표 회전 |
| `skip_deg` | `30.0` | circle: 앞부분 버리는 회전량 |
| `distance` | `1.25` | straight: 거리 / stop: 정지 명령 전 거리 / turn: 회전 전 직진 [m] |
| `post_distance` | `0.10` | turn: 회전 뒤 직진 [m] |
| `lead_deg` | `0.0` | turn: 목표보다 일찍 조향을 푸는 각 (지연 보상) |
| `settle_time` | `2.0` | 출발 전 정지 [s] |
| `timeout` | `40.0` | 전체 시간 상한 [s] |
| `max_speed`, `max_steer` | `0.4`, `0.5` | 안전 상한 |
| `body_front`, `body_rear`, `body_half_width` | `0.26`, `0.06`, `0.11` | 차체 (뒷축 기준) [m] |
| `cmd_topic`, `odom_topic`, `imu_topic` | `/ar/cmd/parking`, `/odom`, `/imu` | |
| `rate_hz`, `sensor_timeout` | `50.0`, `0.2` | |
| `result_dir` | `~/ar_calib` | 결과 YAML 폴더 |

---

## 6. 구성 (로직과 ROS 분리)

| 파일 | 내용 |
|---|---|
| `segment_odom.hpp/.cpp` | **구간 odom**: 바퀴 속도 + 자이로 적분, 기준점 reset. 빠른 코너 보정(`SlipModel`) 선택. 주차 미션 노드에서 그대로 쓸 수 있음 |
| `calib_sequencer.hpp/.cpp` | 시험 상태 기계: 정지(바이어스) → 주행 → 정지 확인, 측정값 계산, 안전 중단 |
| `parking_plan.hpp/.cpp` | 회전반경 R로 1행 2열 전면 진입 계획·여유 계산 (도면 값) |
| `report.hpp/.cpp` | 결과 YAML 문자열 |
| `motion_calib_node.cpp` | 토픽 연결만 |

## 7. 검증

```bash
colcon build --base-paths src --packages-up-to ar_motion_calib
colcon test --packages-select ar_motion_calib && colcon test-result --verbose
```

| 테스트 | 확인 내용 |
|---|---|
| `test_segment_odom` | 직진·후진·반원 적분, reset, 끊긴 dt 무시, 코너 보정 |
| `test_calib_sequencer` | 기구학 sim 차로 원 주행 R(전진·후진), 정지거리, 직진 거리, 90° 회전 최종 위치, 조향 일찍 풀기, 바이어스 추정, 센서 대기·끊김·시간 초과 중단 |
| `test_parking_plan` | 설계 문서 5절 표 값(R 0.37·0.50), 회랑 치우침, 불가능 판정 |
| `test_report` | YAML 항목, 중단 이유, NaN → null |
