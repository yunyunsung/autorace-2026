# ar_msgs

Autorace2026 공용 메시지 패키지입니다. 메시지를 바꿀 때는 문영 승인이 필요합니다.

| 메시지 | 보내는 쪽 → 받는 쪽 | 토픽 |
|---|---|---|
| `MissionState` | ar_mission_manager → 미션 노드, ar_cmd_switch, ar_lane_follower | `/ar/mission_state` |
| `LanePath` | ar_lane_planner → ar_lane_follower | `/ar/lane/path` |
| `PlanPath` | 미션 노드·ar_plan_switch → control(ar_lane_follower) | `/ar/plan/<이름>`, `/ar/plan/path` |
| `BevGrid` | ar_lane_planner → 화면·보정 도구 (live_bev, ar_lidar 등) | `/ar/lane/bev` |
| `LaneFollowerStatus` | ar_lane_follower → 상태 확인, 녹화 | `/ar/lane_follower/status` |

차선 주행 메시지(`LanePath`, `BevGrid`, `LaneFollowerStatus`)는 필드마다 단위와 의미를 `.msg` 주석에 적었습니다.

## MissionState (`/ar/mission_state`)

`ar_mission_manager`가 20Hz로 계속 보내는 현재 미션 상태입니다. 미션 노드와 `ar_cmd_switch`가 이것을 보고 동작합니다.

### 미션 번호 (`mission_id`, `next_mission_id`)

번호는 **규정집 미션 번호**와 같습니다. 주행 순서는 5 → 6 → 3 → 7 → 2 → 8 → 1 → 4 입니다.

| 코드 | 상수 | 미션 | 토픽 이름 |
|---|---|---|---|
| **0** | `MISSION_NONE` | 미션 구간 밖 (일반 차선 주행) | - |
| **1** | `MISSION_TRAFFIC_LIGHT` | 신호등 정지·발진 | `traffic_light` |
| **2** | `MISSION_FORK` | 갈림길 A/B | `fork` |
| **3** | `MISSION_PEDESTRIAN` | 보행자 표지판 정지 | `pedestrian` |
| **4** | `MISSION_PARKING` | T자 주차 | `parking` |
| **5** | `MISSION_BUMP` | 서행 구간 (방지턱) | `bump` |
| **6** | `MISSION_SLOW_GUIDE` | 서행 유도선 | `slow_guide` |
| **7** | `MISSION_THREE_LANE` | 3차선 정적 장애물 회피 | `three_lane` |
| **8** | `MISSION_CONES` | 라바콘 회피 | `cones` |

### 주행 상태 (`run_state`)

| 코드 | 상수 | 뜻 | 스위치 출력 |
|---|---|---|---|
| **0** | `RUN_WAITING` | 출발 신호 전, 또는 재출발 대기 | 정지 |
| **1** | `RUN_DRIVING` | 주행 중 | 미션별 모드 |
| **2** | `RUN_FINISHED` | 마지막 미션(주차) 완료 | 정지 |

### 필드

| 필드 | 타입 | 설명 |
|---|---|---|
| `header` | `std_msgs/Header` | 발행 시각 |
| `run_state` | `uint8` | 주행 상태 (위 표) |
| `mission_id` | `uint8` | 지금 구간의 미션 번호 (0이면 구간 밖) |
| `next_mission_id` | `uint8` | 다음 미션 번호. 미리 인식을 켤 때 쓴다 |
| `mission_name` | `string` | 사람이 읽는 이름 (로그·rviz용) |
| `seq_index` | `uint8` | 순서표 위치 (0부터, 끝나면 미션 개수) |
| `s` | `float32` | 출발선부터 코스 위 진행 거리 [m] |
| `s_in_mission` | `float32` | 이번 구간 진입 후 거리 [m] |
| `t_in_mission` | `float32` | 이번 구간 진입 후 시간 [s] |
| `last_transition` | `string` | 마지막 전환 이유: `start` `start_line` `distance` `manual` `done` `timeout` `set` |

완료 신호는 별도 메시지 없이 미션마다 `std_msgs/Bool` 토픽 `/ar/mission/<이름>/done`을 씁니다.
