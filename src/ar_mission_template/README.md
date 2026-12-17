# ar_mission_template

새 미션 노드를 만들 때 복사해서 쓰는 뼈대 패키지입니다. 대회용 launch에는 들어가지 않습니다.

## 미션 노드가 지킬 약속

```mermaid
sequenceDiagram
    participant MM as ar_mission_manager
    participant N as 미션 노드 (예: pedestrian)
    participant SW as ar_cmd_switch
    MM->>N: /ar/mission_state (next_mission_id = 3)
    Note over N: 미리 인식 켜기 (선택)
    MM->>N: /ar/mission_state (mission_id = 3, RUN_DRIVING)
    loop 자기 미션인 동안
        N->>SW: /ar/speed_limit/pedestrian 또는 /ar/cmd/pedestrian
    end
    N->>MM: /ar/mission/pedestrian/done (true, 1번)
    MM->>N: /ar/mission_state (mission_id = 0)
    Note over N: 출력 멈춤
```

1. `mission_id`가 **자기 번호**이고 `run_state == RUN_DRIVING`일 때만 동작합니다. 재출발 대기 중에는 쉽니다.
2. 출력은 `ar_bringup/config/cmd_switch.yaml`의 모드에 맞춥니다.
   - `LANE_MISSION_SPEED` → `/ar/speed_limit/<이름>` (`std_msgs/Float32`, 0 = 정지)
   - `MISSION` → `/ar/cmd/<이름>` (`ackermann_msgs/AckermannDrive`)
3. 끝나면 `/ar/mission/<이름>/done` true를 **한 번** 보냅니다.
4. 스위치는 진입 직후 0.3초 동안 차선 명령을 유지하므로, 진입하자마자 바로 보내지 않아도 차가 서지 않습니다.

---

## 새 미션 만드는 법

1. 이 폴더를 `src/ar_<미션>`으로 복사하고 `package.xml`, `CMakeLists.txt`의 패키지 이름을 바꿉니다.
2. `TemplateMission`(`template_mission.hpp/.cpp`, ROS 없음)을 미션 로직으로 바꿉니다. **테스트부터** 씁니다 (`test/`).
3. 노드(`template_mission_node.cpp`)의 출력 토픽을 모드에 맞게 고칩니다.
4. 혼자 시험합니다: `ros2 launch ar_bringup mission_test.launch.py mission:=<번호>`

---

## 입출력 인터페이스

### Subscribed Topics (입력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/ar/mission_state` | `ar_msgs/msg/MissionState` | 지금 미션, 주행 상태 |

### Published Topics (출력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/ar/speed_limit/<mission_name>` | `std_msgs/msg/Float32` | 동작 중 속도 제한 |
| `/ar/mission/<mission_name>/done` | `std_msgs/msg/Bool` | 완료, true 1회 |
| `~/debug` | `std_msgs/msg/String` | 디버그 상태 (미션 노드는 목표점을 rviz 마커로 내도 좋음) |

### 파라미터

| 이름 | 기본값 | 설명 |
|---|---|---|
| `mission_id` | `5` | 내 미션 번호 |
| `mission_name` | `bump` | 토픽 이름에 쓰는 내 미션 이름 |
| `speed_limit` | `0.1` | 데모: 동작 중 보낼 속도 제한 |
| `done_after` | `0.0` | 데모: 동작 몇 초 뒤 done (0 = done 안 냄) |

## 검증

```bash
colcon test --packages-select ar_mission_template && colcon test-result --verbose
```
