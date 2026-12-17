# ar_cmd_switch

지금 미션 상태를 보고, 차선 추종 명령과 미션 노드 명령 중 **하나만** `/limo/ack_cmd`로 보내는 패키지입니다. 차에 가는 명령은 이 노드 한 곳에서만 나갑니다.

## 핵심 규칙

- **`/limo/ack_cmd`는 이 노드만 publish합니다.** 다른 노드는 각자 `/ar/cmd/...`로 냅니다.
- **지금 미션의 토픽만** 씁니다. 다른 미션 토픽에 온 값은 무시합니다.
- **감속은 언제나 즉시** 나갑니다. 부드럽게 바꾸는 것은 조향과 가속뿐입니다. 그래야 ±5cm 정지 정밀도(미션 1, 3)를 미션 노드가 맞출 수 있습니다.
- 판단은 전부 `CmdSelector`(ROS 없음)가 하고, 노드는 토픽 연결만 합니다.

---

## 1. 명령 선택 흐름

```mermaid
flowchart TD
    S{"주행 중? estop 아님?<br/>미션 상태 0.5초 안에 옴?"} -- 아니오 --> STOP["정지 {0, 0}"]
    S -- 예 --> M{"지금 미션의 모드"}
    M -- LANE --> A["차선 명령 그대로"]
    M -- LANE_SPEED_CAP --> B["차선 조향<br/>속도 = min(차선, 상한)"]
    M -- LANE_MISSION_SPEED --> C["차선 조향<br/>속도 = min(차선, 미션 노드 제한)"]
    M -- MISSION --> D["미션 노드 명령 그대로<br/>(음수 속도 = 후진)"]
    A --> H["부드러운 전환<br/>(조향·가속만, 감속은 즉시)"]
    B --> H
    C --> H
    D --> H
    H --> OUT["/limo/ack_cmd"]
    STOP --> OUT
```

### 미션별 모드 (기본값, `ar_bringup/config/cmd_switch.yaml`)

| 미션 | 모드 | 조향 | 속도 |
|---|---|---|---|
| 0 구간 밖 | `LANE` | 차선 | 차선 |
| 5 방지턱, 6 서행 유도선 | `LANE_SPEED_CAP` | 차선 | min(차선, **0.2**) |
| 1 신호등, 3 보행자 | `LANE_MISSION_SPEED` | 차선 | min(차선, `/ar/speed_limit/<이름>`) |
| 2 갈림길, 4 주차, 7 3차선, 8 라바콘 | `MISSION` | 미션 노드 | 미션 노드 |

---

## 2. 안전 규칙

| 상황 | 출력 |
|---|---|
| 출발 전(`RUN_WAITING`), 주차 완료(`RUN_FINISHED`) | 정지 |
| `/ar/estop` true | 정지 |
| 미션 상태가 0.5초 넘게 안 옴 | 정지 |
| 차선 명령이 0.3초 넘게 끊김 (차선을 쓰는 모드만) | 정지 |
| 미션 노드 입력이 0.3초 넘게 끊김 | `on_stale`: `stop`(기본)이면 정지, `lane`이면 차선 명령(속도 상한) |
| 입력에 NaN/inf | 정지 |
| **구간 진입 직후 0.3초**, 미션 노드가 아직 안 보냄 | 차선 명령 유지 (진입 유예: 정지 펄스·조향 튐 방지) |
| Ctrl+C, launch 종료 (SIGINT/SIGTERM) | 정지 명령을 3번 보내고 종료 |

### 부드러운 전환 (handoff)

명령의 출처가 바뀌면(예: 차선 → 3차선 미션 노드) 0.3초 동안 이전 출력에서 새 출력으로 섞어서 바꿉니다.

| 값 | 0.3초 동안 | 이유 |
|---|---|---|
| 조향 | 이전 → 새 값으로 서서히 | 조향 튐 → 흔들림·차로 이탈 방지 |
| 속도 증가 | 서서히 | 급가속 방지 |
| **속도 감소** | **즉시** | 정지 거리가 늘어나면 ±5cm 정지를 못 맞춤 |
| 전진 ↔ 후진 | 먼저 0으로 멈춘 뒤 반대 방향으로 | 모터 급반전 방지 |

받은 시각과 끊김 판정은 **steady clock**을 씁니다. 시스템 시계가 보정되거나 `use_sim_time`을 써도 끊김 정지가 꺼지지 않습니다.

---

## 3. 입출력 인터페이스

### Subscribed Topics (입력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/ar/mission_state` | `ar_msgs/msg/MissionState` | 지금 미션, 주행 상태 |
| `/ar/cmd/lane` (`lane_topic`) | `ackermann_msgs/msg/AckermannDrive` | 차선 추종 명령 |
| `/ar/cmd/<이름>` (미션 1~8) | `ackermann_msgs/msg/AckermannDrive` | `MISSION` 모드 미션 노드 명령 |
| `/ar/speed_limit/<이름>` (미션 1~8) | `std_msgs/msg/Float32` | `LANE_MISSION_SPEED` 모드 속도 제한 (0 = 정지) |
| `/ar/estop` | `std_msgs/msg/Bool` | 비상 정지 |

### Published Topics (출력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/limo/ack_cmd` (`output_topic`) | `ackermann_msgs/msg/AckermannDrive` | 차로 가는 최종 명령, 50Hz |

---

## 4. 파라미터

| 이름 | 기본값 | 설명 |
|---|---|---|
| `rate_hz` | `50.0` | 출력 주기 |
| `state_timeout` | `0.5` | 미션 상태가 이 시간 넘게 없으면 정지 [s] |
| `stale_timeout` | `0.3` | 입력 끊김 판정, 진입 유예 시간 [s] |
| `handoff_time` | `0.3` | 부드러운 전환 시간 [s] |
| `output_topic` | `/limo/ack_cmd` | |
| `lane_topic` | `/ar/cmd/lane` | |
| `mission_names` | `["", traffic_light, fork, pedestrian, parking, bump, slow_guide, three_lane, cones]` | 인덱스 = 미션 번호, 토픽 이름에 쓰임 |
| `modes` | 위 모드 표 | 9개 |
| `speed_caps` | 미션 5·6만 `0.2` | 9개 [m/s] |
| `on_stale` | 전부 `stop` | 9개, `stop` 또는 `lane` |

배열이 9개가 아니거나 값이 틀리면 노드가 시작하지 않습니다.

---

## 5. 검증

```bash
colcon build --base-paths src --packages-up-to ar_cmd_switch
colcon test --packages-select ar_cmd_switch && colcon test-result --verbose
```

| 테스트 | 확인 내용 |
|---|---|
| `test_cmd_selector` | 정지 조건, 모드 4종, 입력 끊김, NaN, 진입 유예, 부드러운 전환, 전진↔후진 |
| `test_cmd_switch_node` | 실제 토픽으로 차선 추종, 지금 미션 토픽만 사용, estop, sim time에서도 끊김 정지 |
| `test_shutdown_stop` | SIGINT/SIGTERM으로 끝날 때 마지막 출력이 정지 |
