# 미션 매니저 토대 설계 (A안: 명령 선택)

- 작성: 2026-11-09, 문영 확인 대기
- 범위: 미션 8개를 순서대로 진행시키는 뼈대. 미션 노드 각각의 실제 기능(주차 경로, 신호등 인식 등)은 범위 밖.
- 관련 문서: `docs/architecture/package-structure-v1.html`(패키지 초안), `docs/architecture/foscar-structure-guide.html`(참고 구조), `docs/Autorace2026_규정집.pdf`(10/8, 기준 문서)

## 1. 왜 만드는가

지금은 차선 추종 노드(허재, `lane-control` 브랜치)가 `/limo/ack_cmd`로 직접 차를 몹니다. 미션 구간에서 멈추거나, 서행하거나, 다른 노드가 차를 몰게 할 방법이 없습니다. 미션 노드를 만들기 전에 다음 세 가지를 먼저 깔아야 합니다.

1. 지금 어느 미션 구간인지 모두가 같은 값으로 알 수 있어야 합니다. (미션 상태 방송)
2. 미션 노드는 자기 구간에서만 움직이고, 차에 가는 명령은 하나만 있어야 합니다. (명령 선택)
3. 미션 노드 하나를 로봇 전체 없이 따로 시험할 수 있어야 합니다. (가짜 상태 도구)

판단 기준은 **감점 없이 8개 미션을 모두 수행하는 것**입니다(문영, 11/9). 구조를 고를 때 이 기준을 우선했습니다.

## 2. 목표 / 비목표 / 반목표

**목표**
- 출발 신호를 받으면 규정 순서(5 → 6 → 3 → 7 → 2 → 8 → 1 → 4)대로 미션 상태를 넘긴다.
- 미션 상태를 20Hz로 계속 보낸다.
- 미션마다 정한 방식(차선 그대로 / 속도 제한 / 미션 노드 속도 / 미션 노드 전체 명령)으로 `/limo/ack_cmd` 명령을 고른다.
- 허재 차선 추종 노드는 코드 수정 없이 launch의 토픽 이름 변경만으로 붙인다.
- 판단 로직은 ROS 없이 테스트할 수 있다.

**비목표 (이번에 안 함)**
- 미션 노드 실제 구현 (빈 템플릿만)
- 흰색 가로선(미션 시작선) 검출 노드. 받을 토픽 자리만 만든다.
- 기존 패키지(`lane_perception`, `autorace_control`) 이름 변경
- 2D 전역 위치 추정, 전역 경로
- 공통 조향 함수(허재 Pure Pursuit 분리). 허재와 상의 후 별도 작업.

**반목표 (돌아가도 이러면 실패)**
- 출발 신호 전에 차가 움직인다.
- `/limo/ack_cmd`에 둘 이상이 publish한다.
- 입력이 끊겼는데 마지막 명령으로 계속 달린다.
- 미션이 조용히 건너뛰어지거나 순서가 꼬인다(전환마다 이유가 로그에 남아야 한다).

## 3. 결정된 사항 (문영 확인)

| 항목 | 결정 | 근거 |
|---|---|---|
| 구조 | **A안**: 각 노드가 명령을 내고 `ar_cmd_switch`가 하나를 고른다 | 허재 노드가 이미 AckermannDrive를 직접 냄(`lane_follower_node.py:108`), 출력 토픽이 파라미터(`params.py:20`). 정지·서행 미션은 속도만 덮으면 됨. 회의 결정 "3차선은 별도 조향"(kickoff-notes.md:18) |
| 언어 | 미션 매니저·스위치 C++17, ROS 2 Humble, ament_cmake | 회의 결정 "메인 노드 C++"(kickoff-notes.md:12) |
| 패키지 접두어 | `ar_` | 문영 결정(11/6) |
| 미션 진입 | 코스 위 진행 거리 s(odom) + 흰 선 보정. 흰 선 검출 전까지는 수동 트리거와 거리만 | GPS 없음. 규정 III-마 "미션 시작 지점은 하얀색 라인 앞부분" |
| IMU | 진입 판단에 쓰지 않음 | 1차원 거리에는 바퀴 odom만 필요 |

## 4. 패키지

`package-structure-v1.html`의 폴더 구조를 따릅니다. 저장소 `src/` 아래에 둡니다.

```
src/
├── ar_msgs/              메시지
├── ar_mission_manager/   미션 순서 진행 (C++)
├── ar_cmd_switch/        명령 선택 (C++)
├── ar_mission_template/  미션 노드 빈 템플릿 (C++, launch에 안 넣음)
└── ar_bringup/           launch, YAML, 가짜 상태 도구 (Python 스크립트)
```

각 C++ 패키지는 v1 초안처럼 **로직(`*.cpp`, ROS 없음)과 ROS 연결(`*_node.cpp`)을 나눕니다.** 패키지마다 README에 Subscribes / Publishes / Parameters를 적습니다.

## 5. 메시지: `ar_msgs/MissionState`

```
# 미션 번호 = 규정집 미션 번호
uint8 MISSION_NONE=0          # 미션 구간 밖 (일반 차선 주행)
uint8 MISSION_TRAFFIC_LIGHT=1
uint8 MISSION_FORK=2
uint8 MISSION_PEDESTRIAN=3
uint8 MISSION_PARKING=4
uint8 MISSION_BUMP=5
uint8 MISSION_SLOW_GUIDE=6
uint8 MISSION_THREE_LANE=7
uint8 MISSION_CONES=8

uint8 RUN_WAITING=0           # 출발 신호 전. 스위치는 정지 명령만 낸다
uint8 RUN_DRIVING=1
uint8 RUN_FINISHED=2          # 주차 완료. 정지 유지

std_msgs/Header header
uint8 run_state
uint8 mission_id              # 지금 구간 (0이면 구간 밖)
uint8 next_mission_id         # 다음 구간 (미리 인식을 켤 수 있게)
string mission_name           # 사람이 읽는 이름 (로그·rviz용)
uint8 seq_index               # 순서표 위치 0~7
float32 s                     # 출발선부터 코스 위 진행 거리 [m]
float32 s_in_mission          # 이번 구간 진입 후 거리 [m]
float32 t_in_mission          # 이번 구간 진입 후 시간 [s]
string last_transition        # 마지막 전환 이유: start_line / distance / manual / done / timeout
```

완료 신호는 미션마다 `std_msgs/Bool` 토픽 하나(`/ar/mission/<이름>/done`)로 받습니다. 별도 메시지를 만들지 않습니다.

## 6. `ar_mission_manager`

**순서표**는 `ar_bringup/config/missions.yaml`에 둡니다. 미션마다 다음을 적습니다.

| 키 | 뜻 |
|---|---|
| `id` | 규정집 번호 |
| `s_start` | 출발선부터 이 미션 시작선까지 거리 [m]. **도면 DXF에서 잰 값** (처음엔 대략값, 실측 후 수정) |
| `entry_window` | `[앞, 뒤]` [m]. s가 이 범위일 때만 흰 선을 진입으로 인정 |
| `force_entry_after` | s가 `s_start + 이 값`을 넘도록 흰 선을 못 보면 거리만으로 진입 [m] |
| `exit` | `done` / `distance` 중 하나 |
| `length` | `exit: distance`일 때 구간 길이 [m] |
| `max_duration` | 구간 안에 이 시간 넘게 있으면 강제 종료하고 다음으로 [s]. `exit: done` 미션은 0보다 커야 함(완료 신호가 안 오면 영원히 갇히므로) |
| `s_on_exit` | (선택) 이 미션이 끝날 때 s를 이 값으로 다시 맞춤 [m]. 갈림길(2)처럼 A/B 길이가 다른 구간 뒤에 쓴다. 갈림길 미션은 합류 지점에서 `done`을 내고, s는 합류 지점의 도면 거리로 맞춘다. 어느 쪽으로 갔는지 몰라도 된다 |

**동작**

- 시작: `RUN_WAITING`에서 `/ar/start`(std_msgs/Empty)를 받으면 `RUN_DRIVING`, s = 0.
- 진행 거리: `/odom`의 위치 변화량을 더해 s를 갱신한다(후진 구간은 주차뿐이므로 절댓값 누적).
- 진입: **미션 구간 밖(`MISSION_NONE`)일 때만** 다음 미션 k에 대해
  1. s가 `entry_window` 안이고 `/ar/perception/start_line`(std_msgs/Bool, 지금은 아무도 안 냄)이 true → 진입, **s를 `s_start`로 다시 맞춘다**
  2. s > `s_start + force_entry_after` → 거리로 진입
  3. `/ar/mission/manual_next`(std_msgs/Empty) → 즉시 진입 (시험용)
- 종료: `done` 토픽 true, 또는 `s_in_mission ≥ length`, 또는 `max_duration` 초과 → `MISSION_NONE`으로, 다음 미션 대기. `s_on_exit`가 있으면 s를 맞춘다. 순서표의 마지막 항목 종료 → `RUN_FINISHED`. (마지막 항목은 지금 주차(4). 주차 뒤 도착선까지 가야 한다면 순서표 끝에 `exit: distance` 구간 하나를 더 넣으면 된다. 코드 수정 불필요)
- 미션 구간 안에서는 흰 선 검출과 거리 강제 진입을 무시한다. 3차선·라바콘에서 좌우로 움직이면 odom 거리가 도면보다 길게 쌓이는데, 그 때문에 기동 중간에 다음 미션으로 넘어가면 안 되기 때문이다. 구간 안에서 다음으로 넘기는 방법은 그 미션의 종료 조건, `max_duration`, 수동 트리거뿐이다.
- 모든 전환은 이유와 함께 INFO 로그 한 줄.
- 출력: `/ar/mission_state` 20Hz(타이머), 전환 순간에는 즉시 한 번 더.

**로직 클래스** `MissionSequencer` (ROS 없음): 순서표를 받고 `start()`, `add_distance(ds)`, `tick(dt)`, `on_start_line()`, `on_done(id)`, `on_manual_next()`를 받아 현재 상태를 돌려준다. 이 클래스에 단위 테스트를 붙인다.

## 7. `ar_cmd_switch`

**입력**
- `/ar/mission_state`
- `/ar/cmd/lane` (ackermann_msgs/AckermannDrive): 허재 노드 출력을 launch에서 이 이름으로 바꿈
- `/ar/cmd/<미션 이름>` (AckermannDrive): 전체 명령을 내는 미션 노드마다 하나
- `/ar/speed_limit/<미션 이름>` (std_msgs/Float32): 속도만 정하는 미션 노드마다 하나
- `/ar/estop` (std_msgs/Bool): true면 무조건 정지

**출력**: `/limo/ack_cmd` (AckermannDrive), 50Hz 타이머. **이 토픽은 이 노드만 publish한다.**

**미션별 모드** (`ar_bringup/config/cmd_switch.yaml`, 미션 번호 → 모드)

| 모드 | 조향 | 속도 | 기본 배정 |
|---|---|---|---|
| `LANE` | 차선 | 차선 | 0 (구간 밖) |
| `LANE_SPEED_CAP` | 차선 | min(차선, 고정 상한) | 5 방지턱(0.2), 6 서행 유도선 |
| `LANE_MISSION_SPEED` | 차선 | min(차선, 미션 노드 속도 제한) | 3 보행자, 1 신호등 |
| `MISSION` | 미션 노드 | 미션 노드 | 7 3차선, 2 갈림길, 8 라바콘, 4 주차 |

**안전 규칙**
- `RUN_WAITING`, `RUN_FINISHED`, estop → 속도 0.
- 미션 상태가 0.5초 넘게 안 오면 속도 0.
- 지금 모드가 쓰는 입력이 `stale_timeout`(기본 0.3초) 넘게 안 오면, 미션별 `on_stale` 설정에 따라 `stop`(기본) 또는 `lane`(차선 명령으로 대체, 속도 상한 적용).
- 모드가 바뀌는 순간 조향각이 튀지 않게 `handoff_time`(기본 0.3초) 동안 조향각 변화량과 **속도 증가량**만 제한한다.
- 구간 진입 직후(`stale_timeout` 동안) 미션 노드 입력이 아직 없으면 정지하지 않고 차선 명령을 유지한다(진입 유예). 미션 노드는 미션 상태를 본 뒤에야 보내기 시작하므로, 유예가 없으면 진입마다 정지 펄스와 조향 0 튐이 생긴다(최종 리뷰에서 발견).
- 지금 모드가 쓰지 않는 입력의 끊김은 무시한다(예: `MISSION` 모드에서 차선 명령 끊김).
- NaN/inf 명령은 정지로 처리한다.
- 받은 시각과 끊김 판정은 steady clock으로 한다(시스템 시계 보정, `use_sim_time`에 영향받지 않게).
- 노드가 SIGINT/SIGTERM으로 끝날 때 `/limo/ack_cmd`에 정지 명령을 보낸 뒤 종료한다.
- **속도를 줄이는 쪽은 언제나 제한 없이 바로 내보낸다.** 위의 모든 안전 정지와, `LANE_MISSION_SPEED`에서 미션 노드가 속도 제한을 0으로 내리는 경우(빨간불, 보행자)가 여기에 해당한다. 스위치가 정지 거리를 늘리면 ±5cm 정지(미션 1, 3)를 미션 노드가 맞출 수 없기 때문이다.

**로직 클래스** `CmdSelector` (ROS 없음): 모드, 입력값과 받은 시각, 현재 시각을 받아 내보낼 명령 하나를 돌려준다. 단위 테스트를 붙인다.

## 8. 허재 차선 추종 노드 연결

- 코드는 고치지 않는다. launch에서 `ack_cmd_topic` 파라미터를 `/ar/cmd/lane`으로 준다.
- `autostart: false`를 유지하고, 미션 매니저가 `RUN_DRIVING`이 될 때 `/lane_follower/enable`에 true, `RUN_FINISHED`에 false를 보낸다.
- 미션 구간(`MISSION` 모드) 동안에도 차선 노드는 계속 돈다. 출력만 스위치에서 버린다. 구간이 끝나면 바로 다시 쓸 수 있게 하기 위해서다.
- 차선 노드는 아직 `lane-control` 브랜치에 있으므로, `ar_bringup` launch는 `use_lane_follower` 인자로 켜고 끌 수 있게 한다.

## 9. 시험 도구 (`ar_bringup/scripts`, Python)

- `fake_mission_state.py <미션번호>`: 미션 상태를 20Hz로 계속 보낸다. 미션 노드 하나만 시험할 때.
- `fake_done.py <미션 이름>`: 완료 신호 한 번.
- ~~`fake_start_line.py`: 흰 선 검출 true 한 번.~~ 2026-11-15 삭제 (PR #15): 실제 흰 시작선 노드 `ar_start_line` 이 대신한다.
  손으로 한 번 보낼 때는 `ros2 topic pub --once /ar/perception/start_line std_msgs/msg/Bool "{data: true}"`.
- launch `mission_test.launch.py mission:=<번호>`: 스위치 + 가짜 상태 + 해당 미션 노드만.

## 10. 미션 노드 템플릿 (`ar_mission_template`)

새 미션 노드를 만들 때 복사해서 쓰는 C++ 뼈대. 다음만 들어 있다.
- `/ar/mission_state`를 받아 자기 번호이고 `run_state == RUN_DRIVING`일 때만 동작 (재출발 대기 중에는 쉼)
- 자기 모드에 맞게 `/ar/cmd/<이름>` 또는 `/ar/speed_limit/<이름>` publish
- 끝나면 `/ar/mission/<이름>/done` true
- 로직/ROS 분리, 빈 단위 테스트 하나

## 11. A안이 불리할 수 있는 경우와 대응

| # | 경우 | 무엇이 나빠지나 | 이번 토대의 대응 |
|---|---|---|---|
| 1 | 미션 노드 3개(3차선, 라바콘, 주차)가 조향을 각자 짬 | 튜닝이 세 번, 조향 품질이 제각각 → 차로 이탈 | 공통 조향 함수로 해결(허재와 상의, 별도 작업). 토대에서는 미션 노드가 AckermannDrive를 내는 계약만 고정 |
| 2 | 구간 경계에서 명령 출처가 바뀜 | 조향각이 한 번에 튐 → 흔들림, 이탈 | 스위치 `handoff_time` 변화량 제한 |
| 3 | 미션 구간 동안 차선 노드가 이상한 입력(3차선, 라바콘)을 계속 봄 | 복귀 순간 차선 노드 내부 상태가 엉망이라 첫 명령이 틀림 | 차선 노드 `~/status`의 신뢰도를 보고 복귀를 늦추는 기능은 **나중 과제**로 남김. 우선 handoff 제한으로 완화 |
| 4 | 미션 노드가 죽거나 멈춤 | 명령 없음 → 정지 → 15초 실패 | `on_stale` 미션별 설정(`stop` 또는 `lane`). 라바콘처럼 차선이 의미 없는 구간은 `stop` |
| 5 | 경로를 화면에서 못 봄 | 왜 그렇게 꺾었는지 디버깅 어려움 | 템플릿에 디버그 토픽(`~/debug`) 자리. 미션 노드가 목표점을 rviz 마커로 내도록 권장 |
| 6 | 나중에 위치 추정이 생겨 B안이 유리해짐 | 구조를 다시 바꿔야 함 | 미션 노드 안에서 경로 + 공통 Pure Pursuit를 쓰면 되므로 A안이 막지 않음 |
| 7 | 스위치를 한 번 더 거치는 지연 | 명령이 최대 20ms(50Hz 한 주기) 늦음 | 카메라 33ms, 인지 50ms보다 작아 무시 가능 |

**진입 방식의 위험** (A/B와 무관하지만 같은 토대에 들어감)

| # | 경우 | 대응 |
|---|---|---|
| 8 | 심사위원이 시설물 위치를 바꿈(규정 III-가) → 도면 거리와 다름 | `entry_window`를 넉넉히, 흰 선 보정 우선. 현장 첫날 실측해 YAML 수정 |
| 9 | 흰 선 오검출(반사, 횡단보도, 다른 선) | 거리 창 밖의 검출은 무시 |
| 10 | 흰 선을 놓침 | `force_entry_after`로 거리만으로 진입 |
| 11 | 바퀴 미끄러짐으로 s 오차 누적 | 흰 선마다 s 재설정. 실측 bag으로 오차 크기 확인 필요 |
| 12 | 재출발(규정 III-라·바: 사람이 차를 들어 미션 시작 지점에 놓음) | `/ar/mission/set`(std_msgs/UInt8, 미션 번호 k)을 이번 토대에 넣는다. 받으면 **`RUN_WAITING`으로 가서 정지**하고, `mission_id = k`(구간 안), `s = s_start_k`로 준비한다. 차를 내려놓은 뒤 `/ar/start`를 다시 보내야 출발한다(차선 노드 enable도 이때 다시 보냄). `RUN_FINISHED` 뒤에도 받는다. 사람이 차를 만지는 중에 움직이지 않게 하기 위해서다 |

## 12. 제약

- 개발 PC(guest6)에 로봇과 같은 ROS 2 Humble을 설치했다(2026-11-09). colcon 빌드, ament_cmake_gtest 단위 테스트, 노드 실행과 가짜 입력 시험은 PC에서 한다. 카메라·라이다·모터가 필요한 시험만 로봇(`ssh wego@192.168.0.200`)에서 한다.
- 작업은 `main`에서 새로 딴 브랜치 `mission-manager`에서. 커밋·푸시는 문영이 요청할 때만.
- 차선 노드(`autorace_control`)는 `main`에 없으므로 `ar_bringup`의 package.xml에 의존성으로 넣지 않는다. launch에서 `use_lane_follower:=true`일 때만 패키지 이름으로 찾아 실행한다(기본 false). 실제 차선 노드와 묶은 시험은 브랜치들을 합친 뒤 로봇에서 한다.
- 토픽 `/ar/...` 네임스페이스는 내 기본값이다(아직 팀 확정 아님). 바꾸려면 launch remap으로 바꿀 수 있다.

## 13. 리뷰 후 내가 정한 것 (문영 확인 필요)

리뷰어가 짚은 빈틈 중 결과가 크게 달라지지 않는 것은 내가 정했다.

1. 갈림길 뒤 s 보정: 갈림길 미션이 합류 지점에서 `done` → s를 합류 지점 도면 거리로(`s_on_exit`). A/B 어느 쪽인지 몰라도 됨.
2. 미션 구간 안에서는 다음 미션 진입을 받지 않음(흰 선, 거리 모두 무시). 이전 초안의 "앞 미션을 timeout으로 닫고 넘어감" 규칙은 삭제.
3. `exit: done` 미션은 `max_duration`이 반드시 있어야 함.
4. 재출발 `/ar/mission/set`은 이번 토대에 포함하고, 받으면 정지 후 `/ar/start`를 기다림.
5. 스위치는 속도 감소를 절대 늦추지 않음. handoff 제한은 조향각과 속도 증가에만.
6. 브랜치는 `main`에서 따고, 차선 노드는 launch 인자로만 연결.
7. 순서표의 마지막 항목이 끝나면 `RUN_FINISHED`. 주차 뒤 구간이 필요하면 YAML에 한 줄 추가.

## 14. 만드는 사람에게 맡기는 것

- `/odom` 대신 `/odometry/filtered`(EKF)를 쓸지: 파라미터로 두고 기본값 `/odom`.
- 각 YAML 값의 초기 숫자(도면에서 잴 수 있는 `s_start`는 재고, 못 재는 건 표시해 둠).
- QoS 세부값.
