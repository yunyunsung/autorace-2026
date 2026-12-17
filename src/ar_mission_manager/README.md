# ar_mission_manager

순서표(`missions.yaml`)를 따라 미션 8개를 차례로 진행시키고, 지금 미션 상태(`/ar/mission_state`)를 20Hz로 방송하는 패키지입니다. LIMO에는 GPS가 없으므로 **odom 진행 거리 + 흰 시작선**으로 미션 구간을 판단합니다.

## 핵심 규칙

- **진입은 구간 밖에서만** 일어납니다. 흰 시작선(거리 창 안) / 거리 강제 진입 / 수동 중 하나.
- **종료는 구간 안에서만** 일어납니다. 지금 미션의 `done` / 구간 길이 / 시간 초과(`max_duration`) / 수동 중 하나.
- **구간 안에서는 흰 선과 거리 강제 진입을 무시합니다.** 3차선·라바콘에서 좌우로 움직이면 odom 거리가 실제보다 길게 쌓이는데, 그 때문에 회피 도중 다음 미션으로 넘어가지 않게 하기 위해서입니다.
- 흰 선을 창 안에서 보면 진행 거리 s를 순서표 값(`s_start`)으로 **다시 맞춥니다**. 바퀴 미끄러짐 오차가 미션 하나 구간 안에서만 쌓입니다.
- `s_start` 는 odom 이 세는 거리입니다 (실차 bag 실측, 2026-11-15). 도면 거리와 다릅니다: 차가 커브를 안쪽으로 돌아 odom 은 도면의 0.951 배입니다.
- odom이 한 번에 `max_odom_jump`(1.0m)보다 크게 튀거나 NaN이면 거리로 치지 않습니다 (드라이버 재시작 대비).
- 판단은 전부 `MissionSequencer`(ROS 없음)가 하고, 노드는 토픽 연결만 합니다. 전환마다 로그 한 줄: `[mission] <이전> -> <새> (<이유>) s=<거리>`

---

## 1. 미션 순서

```mermaid
stateDiagram-v2
    [*] --> 대기: 노드 시작
    대기 --> M5: /ar/start
    M5: 5 방지턱 (2초 뒤 종료)
    M6: 6 서행 유도선 (거리 종료)
    M3: 3 보행자 (done)
    M7: 7 3차선 회피 (done, 표지판 방향 차선으로 섬 앞까지)
    M2: 2 갈림길 (거리 종료, 차선 추종, 끝에서 s 보정)
    M8: 8 라바콘 (거리 종료)
    M1: 1 신호등 (done)
    M4: 4 T주차 (done)
    M5 --> M6
    M6 --> M3
    M3 --> M7
    M7 --> M2
    M2 --> M8
    M8 --> M1
    M1 --> M4
    M4 --> 완료: 주차 done
    완료 --> [*]
```

미션 사이 구간은 `MISSION_NONE`(0)이며 일반 차선 주행입니다. 화살표 하나는 "이전 미션 종료 → 구간 밖 → 다음 미션 진입"을 뜻합니다.

| 순서 | 미션 | 종료 방식 | 스위치 모드 | 비고 |
|---|---|---|---|---|
| 1 | **5 방지턱** | 시간 (2초) | `LANE_SPEED_CAP` 0.2 | 미션 노드 없음 (`ar_slow_zone` 이 서행 신호). 규정: 0.2m/s 이하 서행. 진입 후 2초 서행하면 종료 |
| 2 | **6 서행 유도선** | 거리 (1.0 m) | `LANE_SPEED_CAP` 0.2 | 미션 노드 없음 (main 기준). 규정 구간 1677mm 중 끝 0.7 m 는 M3 가 같은 서행으로 이어 감 |
| 3 | **3 보행자** | done (최대 20초) | `LANE_MISSION_SPEED` | 정지선(실측 s 10.93) 약 1 m 앞(s 9.95)에서 거리로 진입. ±5cm 정지, 3초 이상 대기 |
| 4 | **7 3차선 회피** | done (최대 40초) | `MISSION` | 정차 LIMO 7대 회피 + **갈림길 표지판 방향 차선으로 섬 앞까지 가서 done** |
| 5 | **2 갈림길** | 거리 (2.4 m) | `LANE` | 미션 노드 없음. M7 done(섬 시작)에서 바로 진입. M7 이 이미 고른 차선이라 **일반 차선 추종**으로 감. 끝(합류)에서 s 를 `s_on_exit`(19.10)로 보정 (M7 회피·A/B 길이 차이. 임시값) |
| 6 | **8 라바콘** | 거리 (3.0 m) | `MISSION` | |
| 7 | **1 신호등** | done (최대 60초) | `LANE_MISSION_SPEED` | ±5cm 정지, 녹색 후 15초 안에 출발 |
| 8 | **4 T주차** | done (최대 90초) | `MISSION` | 끝나면 `RUN_FINISHED` |

값은 `ar_bringup/config/missions.yaml`(종료·길이)과 `cmd_switch.yaml`(모드)이 기준입니다. 표와 다르면 YAML 이 맞습니다.

### 미션별 토픽

규칙 (설계 [`docs/superpowers/specs/2026-11-15-plan-switch-control-design.md`](../../docs/superpowers/specs/2026-11-15-plan-switch-control-design.md)):
미션은 이 매니저 혼자 정하고, 미션 노드는 **자기 미션 번호 + `RUN_DRIVING`** 일 때만 일합니다.
결과는 경로(`/ar/plan/<이름>`, `ar_msgs/PlanPath`)로 내고 `ar_plan_switch` 가 하나를 골라 control(`ar_lane_follower`)로 넘깁니다.
경로로 못 하는 동작만 `/ar/control/stop`·`/ar/control/slow` 로, 끝은 `/ar/mission/<이름>/done` 으로.

**지금은 전환 기간**입니다. plan switch 표가 전부 `lane` 이고, 아래 "출력" 열의 `/ar/cmd/<이름>`·`/ar/speed_limit/<이름>` 은
아직 `ar_cmd_switch` 가 고릅니다 (`/limo/ack_cmd` 는 cmd_switch 만). 미션을 하나씩 경로로 옮깁니다: 라바콘 → 3차선 → (서행 확인 뒤) M5·M6.
예외: M4 주차는 직접 명령, M3·M1 정지는 숫자 속도 제한 유지 (팀 결정).
전체 실행은 `ar_bringup/launch/autorace.launch.py` 가 아래 노드를 모두 띄웁니다.

| 미션 | 노드 (패키지) | 주요 입력 | 출력 → 스위치 | 끝 알림 |
|---|---|---|---|---|
| 구간 밖 (0) | `lane_planner` → `plan_switch` → `lane_follower`(control) | `/ar/lane/path` → `/ar/plan/path` | `/ar/cmd/lane` | — |
| 5 방지턱 | `slow_zone` (`ar_slow_zone`) | `/ar/mission_state` | `/ar/control/slow` (+ 전환 기간엔 스위치 0.2 상한도) | 거리 |
| 6 서행 유도선 | `slow_zone` (`ar_slow_zone`) | `/ar/mission_state` | `/ar/control/slow` (+ 전환 기간엔 스위치 0.2 상한도) | 거리 |
| 3 보행자 | `pedestrian` (`ar_pedestrian`) | `/ar/lane/sl_mask`, `/odom` | `/ar/speed_limit/pedestrian` | `/ar/mission/pedestrian/done` |
| 7 3차선 | `static_obstacle` (`ar_static_obstacle`) | `/ar/lidar/points_base`, `/ar/lane/path`, `/ar/lane/ll_mask`, `/ar/perception/fork_signs`(표지판, `ar_fork_sign`. `use_fork_sign:=false` 면 `/ar/perception/detections`), `/odom`, `/imu` | `/ar/cmd/three_lane` | `/ar/mission/three_lane/done` |
| 2 갈림길 | 없음 | — | `/ar/cmd/lane` 그대로 (차선 추종) | 거리 |
| 8 라바콘 | `cones` (`ar_cones`) | `/ar/lidar/points_base`, `/odom`, `/imu` | `/ar/cmd/cones` | 거리 |
| 1 신호등 | `traffic_light` (`ar_traffic_light`) → `traffic_light_stop` (`ar_pedestrian` 노드, M1 설정) | `/ar/perception/detections` → `/traffic_light/go`, `/ar/lane/sl_mask`, `/odom` | `/ar/speed_limit/traffic_light` | `/ar/mission/traffic_light/done` |
| 4 T주차 | `parking` (`ar_parking`) | `/ar/lane/ll_mask`, `/ar/lane/sl_mask`, `/scan`, `/odom` | `/ar/cmd/parking` | `/ar/mission/parking/done` |

미션 매니저 입력 쪽: 흰 시작선은 `start_line` (`ar_start_line`) 이 `/ar/perception/start_line` 으로 알립니다 (앞바퀴가 흰 가로선에 닿는 순간 한 번).

### 재출발 (`/ar/mission/set`)

규정상 미션에 실패하면 사람이 차를 들어 그 미션 시작점에 놓고 다시 출발합니다.

```mermaid
stateDiagram-v2
    주행중 --> 대기_미션k: /ar/mission/set k (정지, s = s_start_k)
    대기_미션k --> 주행중: /ar/start (미션 k 안에서 다시 시작)
```

사람이 차를 만지는 동안 움직이지 않도록, `set`을 받으면 **항상 먼저 정지**합니다.

---

## 2. 입출력 인터페이스

### Subscribed Topics (입력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/odom` (`odom_topic`) | `nav_msgs/msg/Odometry` | 위치 변화량을 진행 거리 s에 더함 |
| `/ar/start` | `std_msgs/msg/Empty` | 출발 (대기 → 주행) |
| `/ar/perception/start_line` | `std_msgs/msg/Bool` | 흰 시작선 (true만, `ar_start_line`). 거리 창 안이면 진입 + s 보정, 창 밖이면 무시 |
| `/ar/mission/manual_next` | `std_msgs/msg/Empty` | 구간 밖: 다음 미션 진입 / 구간 안: 지금 미션 종료 (시험용) |
| `/ar/mission/set` | `std_msgs/msg/UInt8` | 재출발: 그 미션 시작점에서 정지 |
| `/ar/mission/<이름>/done` | `std_msgs/msg/Bool` | 미션 완료 (true만, **지금 미션 것만** 인정) |

### Published Topics (출력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/ar/mission_state` | `ar_msgs/msg/MissionState` | 지금 미션 상태. 20Hz + 전환 순간 즉시 1회 |
| `/lane_follower/enable` (`lane_enable_topic`) | `std_msgs/msg/Bool` | 주행 시작 시 true, 재출발 대기·완료 시 false |

---

## 3. 파라미터

| 이름 | 기본값 | 설명 |
|---|---|---|
| `missions_file` | (필수) | 순서표 YAML 경로 (`ar_bringup/config/missions.yaml`) |
| `odom_topic` | `/odom` | 진행 거리용 odom (`/odometry/filtered`도 가능) |
| `rate_hz` | `20.0` | 상태 방송 주기 |
| `lane_enable_topic` | `/lane_follower/enable` | 차선 추종 출발/정지 토픽 |
| `max_odom_jump` | `1.0` | 한 번에 이보다 크게 변한 odom [m]은 무시 |

### 순서표 형식 (`missions.yaml`)

```yaml
missions:   # 리스트 순서 = 주행 순서
  - {id: 5, name: bump, s_start: 1.5, entry_window: [0.5, 0.5], force_entry_after: 0.8,
     exit: distance, length: 1.5}
  - {id: 2, name: fork, s_start: 18.0, entry_window: [0.5, 0.5], force_entry_after: 0.8,
     exit: done, max_duration: 30.0, s_on_exit: 22.0}
```

| 키 | 설명 |
|---|---|
| `id`, `name` | 규정집 미션 번호, 토픽 이름 |
| `s_start` | 출발선부터 이 미션 흰 시작선까지 odom 이 세는 거리 [m] (실차 bag 의 흰 선 알림. 알림이 없는 선은 도면 × 0.951) |
| `entry_window` | `[앞, 뒤]` [m]. s가 이 범위일 때만 흰 선을 진입으로 인정 |
| `force_entry_after` | 흰 선을 못 보고 `s_start + 이 값`을 지나면 거리만으로 진입 [m] |
| `exit` | `done` 또는 `distance` |
| `length` | `exit: distance`의 구간 길이 [m] (필수) |
| `max_duration` | 구간 최대 시간 [s]. `exit: done`이면 필수 (done이 안 오면 갇히므로) |
| `s_on_exit` | (선택) 종료 시 s를 이 값으로 보정 [m] |

규칙에 어긋난 순서표는 노드가 시작할 때 거부합니다.

---

## 4. 검증

```bash
colcon build --base-paths src --packages-up-to ar_mission_manager
colcon test --packages-select ar_mission_manager && colcon test-result --verbose
```

| 테스트 | 확인 내용 |
|---|---|
| `test_mission_table` | YAML 읽기, 키 누락·잘못된 값 거부 |
| `test_mission_sequencer` | 진입(흰 선 창·거리·수동), 종료(done·거리·시간), 구간 안 진입 무시, s 보정, 재출발 |
| `test_odom_distance` | odom 점프·NaN 무시 |
| `test_mission_manager_node` | 실제 토픽으로 출발·진입·done·재출발, 차선 enable |
| `test_missions_yaml_replay` | `ar_bringup/config/missions.yaml` 을 실차 bag 8개의 흰 선 알림(`test/fixtures/real_runs_1109_1112.yaml`)으로 재생: 정지선·건너편 선으로 진입하지 않음, M3·M8·M1·M4 가 제자리에서 진입. 미션 주행 가정(M7 회피·A/B 경로), odom ±3%, 선 놓침까지. `missions.yaml` 을 고치면 이 시험부터 돌린다 (`REPLAY_PRINT=1` 이면 표, `MISSIONS_YAML=<파일>` 로 다른 표) |
