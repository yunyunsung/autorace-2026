# 미션 매니저 토대 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking. 모든 코드는 superpowers:test-driven-development 순서(실패하는 테스트 → 실행해 실패 확인 → 최소 구현 → 통과 확인)로 쓴다.

**Goal:** 미션 8개를 규정 순서대로 진행시키는 상태 방송(`ar_mission_manager`)과, `/limo/ack_cmd`에 명령 하나만 보내는 선택기(`ar_cmd_switch`)를 ROS 2 Humble C++로 만든다.

**Architecture:** 판단은 ROS를 모르는 클래스(`MissionSequencer`, `CmdSelector`, `MissionTable`, `OdomDistance`)에 두고 gtest로 먼저 고정한다. 노드(`*_node.cpp`)는 토픽과 타이머를 이 클래스에 연결만 하고, rclcpp 프로세스 내 gtest로 확인한다. 마지막에 launch_testing으로 두 노드를 함께 띄워 전체 흐름을 확인한다.

**Tech Stack:** ROS 2 Humble, C++17, ament_cmake, ament_cmake_gtest, yaml-cpp(`yaml_cpp_vendor`), ackermann_msgs, launch_testing(Python).

**Spec:** `docs/superpowers/specs/2026-11-09-mission-manager-foundation-design.md`

## Global Constraints

- 브랜치: `main`에서 딴 `mission-manager`. **커밋·푸시는 문영이 요청할 때만** (각 태스크 끝은 커밋 대신 `git status` 확인).
- 패키지 위치: 저장소 `src/` 아래. 접두어 `ar_`.
- 빌드·테스트는 저장소 루트에서: `source /opt/ros/humble/setup.bash && colcon build --base-paths src ...`. `build/ install/ log/`는 `.gitignore`.
- 로직 파일(`*.cpp`)은 rclcpp를 include하지 않는다. ROS 연결은 `*_node.cpp`에만.
- `/limo/ack_cmd`는 `cmd_switch` 노드만 publish한다.
- 미션 번호 = 규정집 번호. 미션 이름(토픽에 쓰임): 1 `traffic_light`, 2 `fork`, 3 `pedestrian`, 4 `parking`, 5 `bump`, 6 `slow_guide`, 7 `three_lane`, 8 `cones`.
- 순서: 5 → 6 → 3 → 7 → 2 → 8 → 1 → 4.
- 미션 상태 20Hz, 스위치 출력 50Hz. 상태 끊김 0.5초, 입력 끊김 0.3초, handoff 0.3초.
- 패키지마다 README.md에 Subscribes / Publishes / Parameters 표.
- 허재 차선 노드(`autorace_control`)는 package.xml 의존성에 넣지 않는다.

## Review Focus

1. **odom 점프** (드라이버 재시작으로 odom이 0으로 돌아감, 순간 튐) → 진행 거리가 한 번에 몇 m 늘어 미션을 건너뛰면 안 된다. 한 번에 `max_jump`(1.0m)보다 크게 변하면 버리고 기준점만 옮긴다. → Task 5 `OdomDistance` 테스트.
2. **늦게 오거나 계속 오는 완료 신호** (끝난 미션의 done이 다음 미션 중에 도착, done이 latch되어 true가 반복) → 지금 미션 번호와 다른 done, false 값은 무시. → Task 3·5 테스트.
3. **아무 입력도 안 온 시작 직후** → 스위치는 정지를 내야 한다(상태, 차선 명령 모두 한 번도 안 받음). → Task 6 테스트.
4. **이상한 속도 제한 값** (음수, NaN) → 음수는 0, NaN은 정지. → Task 6 테스트.
5. **재출발 명령 오남용** (모르는 번호, 주행 중 수신) → 모르는 번호는 무시하고 상태 유지, 주행 중이면 즉시 정지 상태로. → Task 4 테스트.

---

### Task 1: 브랜치, 워크스페이스, `ar_msgs`

**Files:**
- Create: `.gitignore` (루트, 기존 파일 없으면 생성: `build/`, `install/`, `log/`)
- Create: `src/ar_msgs/package.xml`, `src/ar_msgs/CMakeLists.txt`, `src/ar_msgs/msg/MissionState.msg`, `src/ar_msgs/README.md`

**Interfaces:**
- Produces: `ar_msgs/msg/MissionState` (설계 문서 5절 그대로. 상수 `MISSION_NONE..MISSION_CONES`, `RUN_WAITING/RUN_DRIVING/RUN_FINISHED`, 필드 `header, run_state, mission_id, next_mission_id, mission_name, seq_index, s, s_in_mission, t_in_mission, last_transition`)

- [ ] **Step 1: 브랜치 만들기**

Run: `cd /home/guest6/Desktop/smoony/autorace2026 && git switch -c mission-manager`
Expected: `Switched to a new branch 'mission-manager'`

- [ ] **Step 2: 실패 확인 (메시지 없음)**

Run: `source /opt/ros/humble/setup.bash && ros2 interface show ar_msgs/msg/MissionState`
Expected: 오류 (`Unknown package 'ar_msgs'` 류)

- [ ] **Step 3: `ar_msgs` 패키지 작성**

rosidl 패키지(`rosidl_default_generators`, depend `std_msgs`, `member_of_group rosidl_interface_packages`). msg 파일 내용은 설계 문서 5절 블록을 주석 포함 그대로 복사.

- [ ] **Step 4: 빌드하고 통과 확인**

Run: `colcon build --base-paths src --packages-select ar_msgs && source install/setup.bash && ros2 interface show ar_msgs/msg/MissionState | grep -E "MISSION_CONES=8|RUN_FINISHED=2|last_transition"`
Expected: 세 줄 모두 출력

- [ ] **Step 5: `git status`로 `.gitignore`, `src/ar_msgs/`만 새로 생겼는지 확인**

---

### Task 2: `MissionTable` (순서표 YAML 읽기)

**Files:**
- Create: `src/ar_mission_manager/package.xml`, `CMakeLists.txt` (logic 라이브러리 `ar_mission_manager_logic` + 이후 노드)
- Create: `src/ar_mission_manager/include/ar_mission_manager/mission_table.hpp`, `src/mission_table.cpp`
- Test: `src/ar_mission_manager/test/test_mission_table.cpp`

**Interfaces:**
- Produces:
```cpp
namespace ar_mission_manager {
enum class ExitType { kDone, kDistance };
struct MissionSpec {
  uint8_t id; std::string name;
  double s_start; double window_before; double window_after;  // entry_window: [앞, 뒤]
  double force_entry_after; ExitType exit; double length; double max_duration;
  std::optional<double> s_on_exit;
};
std::vector<MissionSpec> parse_mission_table(const std::string & yaml_text);  // 형식 오류 시 std::runtime_error (메시지에 키 이름과 항목 순번)
std::vector<MissionSpec> load_mission_table(const std::string & path);       // 파일 못 읽으면 std::runtime_error
}
```
YAML 형식 (최상위 `missions:` 리스트, 순서 = 주행 순서):
```yaml
missions:
  - {id: 5, name: bump, s_start: 1.0, entry_window: [0.3, 0.3], force_entry_after: 0.5,
     exit: distance, length: 1.0, max_duration: 0.0}
  - {id: 2, name: fork, s_start: 6.0, entry_window: [0.3, 0.3], force_entry_after: 0.5,
     exit: done, max_duration: 30.0, s_on_exit: 9.0}
```
`length`는 `exit: distance`일 때만 필수(없으면 0.0), `max_duration` 없으면 0.0, `s_on_exit` 없으면 `nullopt`. 값 범위 검사는 하지 않는다(Task 3 생성자가 함).

- [ ] **Step 1: 실패하는 테스트 작성**

```cpp
TEST(MissionTable, ParsesAllFields) {  // 위 YAML 두 항목
  auto t = parse_mission_table(kTwoMissions);
  ASSERT_EQ(t.size(), 2u);
  EXPECT_EQ(t[0].id, 5); EXPECT_EQ(t[0].name, "bump");
  EXPECT_DOUBLE_EQ(t[0].window_before, 0.3); EXPECT_DOUBLE_EQ(t[0].window_after, 0.3);
  EXPECT_EQ(t[0].exit, ExitType::kDistance); EXPECT_DOUBLE_EQ(t[0].length, 1.0);
  EXPECT_FALSE(t[0].s_on_exit.has_value());
  EXPECT_EQ(t[1].exit, ExitType::kDone); EXPECT_DOUBLE_EQ(t[1].max_duration, 30.0);
  ASSERT_TRUE(t[1].s_on_exit.has_value()); EXPECT_DOUBLE_EQ(*t[1].s_on_exit, 9.0);
}
TEST(MissionTable, UnknownExitThrows)        // exit: banana → runtime_error, what()에 "exit"
TEST(MissionTable, MissingSStartThrows)      // s_start 없음 → what()에 "s_start"
TEST(MissionTable, EntryWindowNeedsTwoNumbers) // entry_window: [0.3] → runtime_error
TEST(MissionTable, MissingMissionsKeyThrows)   // "foo: 1" → runtime_error
TEST(MissionTable, LoadMissingFileThrows)      // load_mission_table("/nonexistent.yaml")
```

- [ ] **Step 2: 실행해 실패 확인**

Run: `colcon build --base-paths src --packages-up-to ar_mission_manager; colcon test --packages-select ar_mission_manager --ctest-args -R test_mission_table; colcon test-result --verbose`
Expected: 빌드 실패(헤더 없음) 또는 테스트 FAIL

- [ ] **Step 3: `mission_table.hpp/.cpp` 구현** (yaml-cpp, `ament_target_dependencies(... yaml_cpp_vendor)` + `yaml-cpp` 링크)

- [ ] **Step 4: 같은 명령으로 통과 확인** — Expected: `0 errors, 0 failures`

- [ ] **Step 5: `git status` 확인**

---

### Task 3: `MissionSequencer` — 진입·종료

**Files:**
- Create: `src/ar_mission_manager/include/ar_mission_manager/mission_sequencer.hpp`, `src/mission_sequencer.cpp`
- Test: `src/ar_mission_manager/test/test_mission_sequencer.cpp`

**Interfaces:**
- Consumes: `MissionSpec`, `ExitType` (Task 2)
- Produces:
```cpp
enum class RunState : uint8_t { kWaiting = 0, kDriving = 1, kFinished = 2 };  // MissionState RUN_* 와 같은 값
struct SequencerState {
  RunState run; uint8_t mission_id; uint8_t next_mission_id; std::string mission_name;
  uint8_t seq_index; double s; double s_in_mission; double t_in_mission; std::string last_transition;
};
class MissionSequencer {
 public:
  explicit MissionSequencer(std::vector<MissionSpec> table);  // 잘못된 표면 std::invalid_argument
  bool start(); bool add_distance(double ds); bool tick(double dt);
  bool on_start_line(); bool on_done(uint8_t id); bool on_manual_next();
  bool set_mission(uint8_t id);                  // Task 4
  const SequencerState & state() const;
};  // 각 on_*/add/tick는 상태 전환이 일어났을 때만 true
```
규칙 (설계 6절):
- `last_transition` 값: `"start" "start_line" "distance" "manual" "done" "timeout" "set"`, 처음엔 `""`.
- `seq_index`: 구간 안이면 지금 미션의 순번, 밖이면 다음 미션의 순번. 끝나면 표 크기.
- `next_mission_id`: 구간 밖이면 다가올 미션, 안이면 그다음 미션(없으면 0). `mission_name`: 구간 안이면 그 이름, 밖이면 `"none"`.
- `kDriving`이 아니면 `add_distance`, `tick`, `on_start_line`, `on_done`, `on_manual_next` 모두 무시(false).
- `add_distance`는 `|ds|`를 더한다. 구간 밖: `s > s_start + force_entry_after`면 진입(`"distance"`, s 유지). 구간 안: `s_in_mission`도 더하고, `exit == kDistance && s_in_mission >= length`면 종료(`"distance"`).
- `on_start_line`: 구간 밖이고 `s_start - window_before <= s <= s_start + window_after`일 때만 진입, `s = s_start`. 구간 안이면 무시.
- `on_manual_next`: 구간 밖이면 다음 미션 진입, 안이면 지금 미션 종료(둘 다 `"manual"`).
- `on_done(id)`: 구간 안이고 `id == mission_id`일 때만 종료(종료 방식과 무관).
- `tick`: 구간 안에서 `t_in_mission += dt`, `max_duration > 0 && t_in_mission >= max_duration`면 종료(`"timeout"`).
- 종료 시: `s_on_exit`가 있으면 `s = *s_on_exit`. 다음 순번으로. 마지막이었으면 `kFinished`, `mission_id = 0`, `next_mission_id = 0`.
- 진입 시 `s_in_mission = t_in_mission = 0`.
- 생성자 거부: 빈 표, id가 1~8 밖, id 중복, `kDone && max_duration <= 0`, `kDistance && length <= 0`, 창·force 값 음수.

- [ ] **Step 1: 실패하는 테스트 작성**

공통 표 `kTable`: A `{5,"bump",1.0,0.3,0.3,0.5,kDistance,1.0,0}`, B `{3,"pedestrian",4.0,0.3,0.3,0.5,kDone,0,20}`, C `{2,"fork",6.0,0.3,0.3,0.5,kDone,0,30,9.0}`, D `{4,"parking",10.0,0.3,0.3,0.5,kDone,0,60}`. 헬퍼 `enter_b(seq)` = start, manual(A 진입), manual(A 종료), manual(B 진입).

```cpp
TEST(Sequencer, WaitsUntilStart)       // add_distance(5) → false; run kWaiting, s 0, mission_id 0, next 5
TEST(Sequencer, StartBeginsDriving)     // start() true; kDriving, s 0, next 5, seq_index 0, last "start"; 두 번째 start() false
TEST(Sequencer, StartLineInWindowEntersAndResnaps)  // add 0.8, on_start_line() true → mission 5, s 1.0, last "start_line", next 3, name "bump"
TEST(Sequencer, StartLineOutsideWindowIgnored)      // add 0.5 → on_start_line() false, mission 0
TEST(Sequencer, ForceEntryByDistance)  // add 1.6 → mission 5, last "distance", s 1.6, s_in_mission 0
TEST(Sequencer, DistanceExit)          // start_line로 진입 후 add 0.99 → 5 유지; add 0.02 → mission 0, last "distance", next 3, seq_index 1
TEST(Sequencer, InsideIgnoresStartLineAndForceEntry)  // enter_b; add_distance(100) → mission 3 유지; on_start_line() false
TEST(Sequencer, DoneOnlyForCurrentMission)  // enter_b; on_done(5) false; on_done(3) true → mission 0, last "done"
TEST(Sequencer, TimeoutExit)           // enter_b; tick(19.9) → 3; tick(0.2) → mission 0, last "timeout"
TEST(Sequencer, SOnExitResnaps)        // C까지 진입(manual 반복) 후 on_done(2) → s 9.0
TEST(Sequencer, LastMissionFinishes)   // D까지 진입 후 on_done(4) → kFinished, mission 0, next 0, seq_index 4; start() false; add_distance(1) false
TEST(Sequencer, ManualInsideExits)     // A 진입 후 manual → mission 0, last "manual", next 3
TEST(Sequencer, TickBeforeStartIgnored)  // tick(100) false
TEST(Sequencer, RejectsBadTables)      // 빈 표 / id 0 / id 9 / id 중복 / kDone+max 0 / kDistance+length 0 / window -0.1 → 각각 EXPECT_THROW(..., std::invalid_argument)
```

- [ ] **Step 2: 실행해 실패 확인** — `colcon test ... -R test_mission_sequencer` → FAIL/빌드 실패
- [ ] **Step 3: `mission_sequencer.hpp/.cpp` 구현** (`set_mission`은 `return false;`만)
- [ ] **Step 4: 통과 확인** — `0 failures`
- [ ] **Step 5: `git status` 확인**

---

### Task 4: `MissionSequencer` — 재출발 (`set_mission`)

**Files:**
- Modify: `src/ar_mission_manager/src/mission_sequencer.cpp`
- Test: `src/ar_mission_manager/test/test_mission_sequencer.cpp` (추가)

**Interfaces:**
- Produces: `bool MissionSequencer::set_mission(uint8_t id)` — 어떤 run 상태에서든 받는다. 표에 없는 id면 false, 상태 그대로. 있으면 `kWaiting`, 그 미션 구간 안(`mission_id = id`, `seq_index` = 그 순번), `s = s_start`, `s_in_mission = t_in_mission = 0`, `last "set"`. 이후 `start()`는 s를 0으로 되돌리지 않고 그 미션 안에서 `kDriving`으로(`last "start"`).

- [ ] **Step 1: 실패하는 테스트 작성**

```cpp
TEST(SequencerSet, ArmsAndWaitsWhileDriving)  // A 진입 중 set_mission(3) true → kWaiting, mission 3, s 4.0, last "set"; add_distance(1) false
TEST(SequencerSet, StartResumesInsideArmedMission)  // 이어서 start() true → kDriving, mission 3, s 4.0, s_in_mission 0
TEST(SequencerSet, WorksAfterFinished)        // 끝까지 간 뒤 set_mission(4) true → kWaiting, mission 4
TEST(SequencerSet, UnknownIdIgnored)          // set_mission(7) false, state() 전후 동일 (run, mission_id, s)
TEST(SequencerSet, WorksBeforeFirstStart)     // 생성 직후 set_mission(2) → mission 2, s 6.0; start() 후 on_done(2) → s 9.0
```

- [ ] **Step 2: 실패 확인** · **Step 3: 구현** · **Step 4: 통과 확인** · **Step 5: `git status`**

---

### Task 5: `OdomDistance`와 `mission_manager_node`

**Files:**
- Create: `src/ar_mission_manager/include/ar_mission_manager/odom_distance.hpp`, `src/odom_distance.cpp`
- Create: `src/ar_mission_manager/include/ar_mission_manager/mission_manager_node.hpp`, `src/mission_manager_node.cpp`, `src/main.cpp`
- Create: `src/ar_mission_manager/README.md`
- Test: `src/ar_mission_manager/test/test_odom_distance.cpp`, `test/test_mission_manager_node.cpp`

**Interfaces:**
- Consumes: `MissionSequencer`, `load_mission_table`, `ar_msgs/msg/MissionState`
- Produces:
```cpp
class OdomDistance {  // ROS 없음
 public:
  explicit OdomDistance(double max_jump = 1.0);
  double update(double x, double y);  // 첫 샘플 0. 직전 대비 거리 > max_jump면 0을 돌려주고 기준점만 옮김
  void reset();                       // 다음 샘플을 첫 샘플로
};
class MissionManagerNode : public rclcpp::Node {
 public: explicit MissionManagerNode(const rclcpp::NodeOptions & options = {});
};  // 실행 파일 이름: mission_manager_node, 노드 이름: mission_manager
```
노드 계약:
- Parameters: `missions_file`(string, 필수), `odom_topic`(`/odom`), `rate_hz`(20.0), `lane_enable_topic`(`/lane_follower/enable`), `max_odom_jump`(1.0)
- Subscribes: odom(`nav_msgs/Odometry`), `/ar/start`(Empty), `/ar/perception/start_line`(Bool, true만), `/ar/mission/manual_next`(Empty), `/ar/mission/set`(UInt8), 표의 미션마다 `/ar/mission/<name>/done`(Bool, true만)
- Publishes: `/ar/mission_state`(타이머 `rate_hz` + 전환 순간 즉시 1회), lane enable(Bool): `kDriving`으로 바뀔 때 true, `kWaiting`(set)·`kFinished`로 바뀔 때 false
- 타이머마다 `tick(dt)` (dt = steady clock 차이). `set`을 받으면 `OdomDistance::reset()`.
- 전환마다 `RCLCPP_INFO`: `"[mission] <이전 이름> -> <새 이름> (<last_transition>) s=<s>"`.

- [ ] **Step 1: 실패하는 테스트 작성 (`OdomDistance`)**

```cpp
TEST(OdomDistance, FirstSampleIsZero)       // update(3,4) == 0
TEST(OdomDistance, ReturnsStepLength)       // (0,0) → (0.3,0.4) == 0.5
TEST(OdomDistance, JumpIgnoredAndRebased)   // (0,0) → (5,0) == 0; → (5.1,0) ≈ 0.1
TEST(OdomDistance, ResetMakesNextFirst)     // (0,0), reset(), (0.5,0) == 0
```

- [ ] **Step 2: 실패하는 테스트 작성 (노드, rclcpp 프로세스 내)**

테스트용 표는 `test/fixtures/missions_test.yaml`(Task 3의 A~D와 같은 값, 이름 bump/pedestrian/fork/parking). `main()`에서 `rclcpp::init`. 픽스처는 노드(`missions_file` = 픽스처 경로, `rate_hz` 50)와 도우미 노드를 `SingleThreadedExecutor`에 넣고, `spin_for(秒)` 헬퍼로 돌린다. 도우미 노드는 마지막 MissionState와 받은 개수, 마지막 enable 값을 기록한다.

```cpp
TEST_F(ManagerNode, PublishesWaitingAtRate)     // spin 0.3s → 받은 개수 >= 8, run RUN_WAITING, next_mission_id 5
TEST_F(ManagerNode, StartDrivesAndEnablesLane)  // /ar/start → run RUN_DRIVING, enable == true
TEST_F(ManagerNode, OdomForcesEntry)            // start 후 odom x = 0.0, 0.2, ..., 1.6 (y 0) 차례로 → mission_id 5, last_transition "distance"
TEST_F(ManagerNode, DoneFalseIgnoredTrueExits)  // start, manual_next 3번(B 진입) → /ar/mission/pedestrian/done false → 3 유지; true → mission_id 0
TEST_F(ManagerNode, SetStopsAndDisablesLane)    // start 후 /ar/mission/set 3 → RUN_WAITING, mission_id 3, enable == false
```

- [ ] **Step 3: 실행해 실패 확인** — `colcon test --packages-select ar_mission_manager; colcon test-result --verbose` → FAIL
- [ ] **Step 4: `OdomDistance`, `MissionManagerNode`, `main.cpp` 구현.** 노드 클래스를 별도 라이브러리로 만들어 테스트와 실행 파일이 함께 링크.
- [ ] **Step 5: 통과 확인** — `ar_mission_manager` 전체 `0 failures`
- [ ] **Step 6: README 작성** (위 계약 표) · `git status`

---

### Task 6: `CmdSelector` (명령 선택 로직)

**Files:**
- Create: `src/ar_cmd_switch/package.xml`, `CMakeLists.txt`
- Create: `src/ar_cmd_switch/include/ar_cmd_switch/cmd_selector.hpp`, `src/cmd_selector.cpp`
- Test: `src/ar_cmd_switch/test/test_cmd_selector.cpp`

**Interfaces:**
- Produces:
```cpp
namespace ar_cmd_switch {
enum class Mode { kLane, kLaneSpeedCap, kLaneMissionSpeed, kMission };
enum class OnStale { kStop, kLane };
Mode parse_mode(const std::string & s);          // "LANE" "LANE_SPEED_CAP" "LANE_MISSION_SPEED" "MISSION", 그 외 std::invalid_argument
OnStale parse_on_stale(const std::string & s);   // "stop" "lane"
struct ModeConfig { Mode mode = Mode::kLane; double speed_cap = 0.0; OnStale on_stale = OnStale::kStop; };
struct Cmd { double speed = 0.0; double steer = 0.0; };
struct SelectorInputs {
  uint8_t run_state = 0; uint8_t mission_id = 0; double state_stamp = -1e9;  // 초 단위, 한 번도 안 받으면 -1e9
  bool estop = false;
  Cmd lane; double lane_stamp = -1e9;
  Cmd mission; double mission_stamp = -1e9;
  double speed_limit = 0.0; double speed_limit_stamp = -1e9;
};
struct SelectorParams { double state_timeout = 0.5; double stale_timeout = 0.3; double handoff_time = 0.3; };
class CmdSelector {
 public:
  CmdSelector(SelectorParams p, std::array<ModeConfig, 9> modes);  // 인덱스 = 미션 번호 0~8
  Cmd select(const SelectorInputs & in, double now);
};
}
```
규칙 (설계 7절):
- 정지 `{0, 0}`: `run_state != 1`, estop, `now - state_stamp > state_timeout`.
- 목표 명령: `kLane` → lane / `kLaneSpeedCap` → `{min(lane.speed, cap), lane.steer}` / `kLaneMissionSpeed` → `{min(lane.speed, max(limit, 0)), lane.steer}`, limit이 NaN이면 정지 / `kMission` → mission 그대로(음수 속도 허용).
- 끊김(`now - stamp > stale_timeout`): lane이 끊기면 정지. 모드가 쓰는 미션 입력(mission 또는 speed_limit)이 끊기면 `on_stale`이 `kStop`이면 정지, `kLane`이면 `{min(lane.speed, speed_cap), lane.steer}` (이때 `speed_cap`이 0이면 정지와 같음).
- handoff: "출처 키" = (정지 여부, mission_id, 끊김 대체 여부). 키가 바뀌는 순간의 직전 출력 `from`과 시각 `t0`를 기억. `a = clamp((now - t0) / handoff_time, 0, 1)`.
  `out.steer = from.steer + (target.steer - from.steer) * a`.
  `blend = from.speed + (target.speed - from.speed) * a`; `|target.speed| <= |blend|`이면 `out.speed = target.speed`(감속은 즉시), 아니면 `blend`.
- 정지 출력은 blend를 거치지 않는다. 생성 직후의 직전 출력은 `{0, 0}`.

- [ ] **Step 1: 실패하는 테스트 작성**

기본 모드 표 `kModes`: 0 LANE, 1 LANE_MISSION_SPEED, 2 MISSION, 3 LANE_MISSION_SPEED, 4 MISSION, 5 LANE_SPEED_CAP(0.2), 6 LANE_SPEED_CAP(0.2), 7 MISSION, 8 MISSION. 헬퍼 `fresh(in, now)`는 모든 stamp를 now로. `settle(sel, in, t)`는 t-1.0에서 같은 입력으로 한 번 select해 handoff를 끝내 둔다.

```cpp
TEST(CmdSelector, NothingReceivedStops)      // 기본 SelectorInputs, now 0 → {0,0}
TEST(CmdSelector, StopsWhenNotDriving)       // run 0, run 2 → speed 0
TEST(CmdSelector, StopsOnEstop)
TEST(CmdSelector, StopsWhenStateStale)       // state_stamp = now - 0.6
TEST(CmdSelector, LanePassThrough)           // mission 0, lane {0.4, 0.1}, settle 후 → {0.4, 0.1}
TEST(CmdSelector, SpeedCapKeepsSteer)        // mission 5 → {0.2, 0.1}
TEST(CmdSelector, MissionSpeedUsesMin)       // mission 3, limit 0.15 → speed 0.15; limit 0.9 → 0.4
TEST(CmdSelector, NegativeLimitIsZeroNanStops)  // limit -1 → speed 0; limit NaN → {0,0}
TEST(CmdSelector, MissionModeAllowsReverse)  // mission 4, mission {-0.2, 0.3} settle 후 → {-0.2, 0.3}
TEST(CmdSelector, LaneStaleStops)            // mission 0, lane_stamp = now - 0.31 → speed 0
TEST(CmdSelector, MissionStaleStopsByDefault) // mission 7, mission_stamp 끊김 → speed 0
TEST(CmdSelector, MissionStaleFallsBackToLane) // modes[8].on_stale = kLane, speed_cap 0.2, mission 8 끊김 → {0.2, lane.steer}
TEST(CmdSelector, HandoffBlendsSteer)        // t<0 동안 mission 0 lane steer 0.0 settle; t=0에 mission 7, mission {0.4, 0.4}, lane {0.4, 0.0}
                                             // → t=0 steer 0.0, t=0.15 steer 0.2, t=0.3 steer 0.4 (EXPECT_NEAR 1e-6)
TEST(CmdSelector, HandoffNeverDelaysDecrease) // lane speed 0.4 settle → mission 7 speed 0.1 → t=0 speed 0.1
TEST(CmdSelector, HandoffLimitsIncrease)     // mission 7 speed 0.1 settle → mission 0 lane speed 0.4 → t=0.15 speed 0.25
TEST(CmdSelector, HandoffLimitsReverseStart) // 정지 상태 settle(run 0) → run 1, mission 4, mission speed -0.2 → t=0.15 speed -0.1
TEST(CmdSelector, ParseModeAndOnStale)       // 네 모드 문자열 OK, "lane_x" throw; "stop" "lane" OK, "x" throw
```

- [ ] **Step 2: 실패 확인** · **Step 3: 구현** · **Step 4: 통과 확인** (`colcon test --packages-select ar_cmd_switch --ctest-args -R test_cmd_selector`) · **Step 5: `git status`**

---

### Task 7: `cmd_switch_node`

**Files:**
- Create: `src/ar_cmd_switch/include/ar_cmd_switch/cmd_switch_node.hpp`, `src/cmd_switch_node.cpp`, `src/main.cpp`, `README.md`
- Test: `src/ar_cmd_switch/test/test_cmd_switch_node.cpp`

**Interfaces:**
- Consumes: `CmdSelector` 등 (Task 6), `ar_msgs/msg/MissionState`
- Produces: `class CmdSwitchNode : public rclcpp::Node` (실행 파일 `cmd_switch_node`, 노드 이름 `cmd_switch`)

노드 계약:
- Parameters: `rate_hz`(50.0), `state_timeout`(0.5), `stale_timeout`(0.3), `handoff_time`(0.3), `output_topic`(`/limo/ack_cmd`), `lane_topic`(`/ar/cmd/lane`), `mission_names`(string[9], 기본 `["", "traffic_light", "fork", "pedestrian", "parking", "bump", "slow_guide", "three_lane", "cones"]`), `modes`(string[9], 기본은 Task 6 `kModes`), `speed_caps`(double[9], 기본 5·6만 0.2), `on_stale`(string[9], 기본 전부 `"stop"`). 배열 길이가 9가 아니거나 문자열이 틀리면 생성자에서 예외(노드 시작 실패).
- Subscribes: `/ar/mission_state`, lane_topic, 미션 1~8마다 `/ar/cmd/<name>`(AckermannDrive)와 `/ar/speed_limit/<name>`(Float32), `/ar/estop`(Bool). 받은 시각은 노드 clock(`now().seconds()`).
- 입력 채우기: `SelectorInputs.mission`/`speed_limit`에는 **지금 `mission_id`에 해당하는 토픽의 값만** 넣는다(다른 미션 토픽은 무시).
- Publishes: output_topic `AckermannDrive{speed, steering_angle}`를 타이머 `rate_hz`로.

- [ ] **Step 1: 실패하는 테스트 작성** (Task 5와 같은 프로세스 내 방식, 도우미 노드가 `/limo/ack_cmd` 기록)

```cpp
TEST_F(SwitchNode, StopsWithoutState)        // lane {0.4,0.1}만 계속 publish, 0.3s → 마지막 출력 speed 0
TEST_F(SwitchNode, FollowsLaneWhenDriving)   // state(run 1, mission 0) + lane 계속, 0.6s → speed 0.4, steer 0.1 (NEAR 1e-3)
TEST_F(SwitchNode, UsesCurrentMissionTopicOnly) // mission 7: /ar/cmd/three_lane {0.3,-0.2}, /ar/cmd/cones {0.1,0.5} → 출력 {0.3,-0.2}
TEST_F(SwitchNode, EstopWins)                // 주행 중 /ar/estop true → 다음 출력 speed 0
TEST_F(SwitchNode, BadModesParamFailsToStart) // modes 8개짜리로 생성 → EXPECT_ANY_THROW
```

- [ ] **Step 2: 실패 확인** · **Step 3: 구현** · **Step 4: 통과 확인** (`ar_cmd_switch` 전체) · **Step 5: README** · `git status`

---

### Task 8: `ar_mission_template`

**Files:**
- Create: `src/ar_mission_template/package.xml`, `CMakeLists.txt`, `README.md`
- Create: `include/ar_mission_template/template_mission.hpp`, `src/template_mission.cpp`, `src/template_mission_node.cpp`, `src/main.cpp`
- Test: `test/test_template_mission.cpp`

**Interfaces:**
- Produces:
```cpp
struct TemplateOutput { bool active = false; double speed_limit = 0.0; bool done = false; };
class TemplateMission {  // ROS 없음. 새 미션은 이 클래스를 고쳐 쓴다
 public:
  TemplateMission(uint8_t my_id, double speed_limit, double done_after);  // done_after 0이면 done 안 냄
  TemplateOutput update(uint8_t current_mission_id, double dt);
};
```
노드(`template_mission_node`): Parameters `mission_id`(5), `mission_name`(`bump`), `speed_limit`(0.1), `done_after`(0.0). `/ar/mission_state`를 받아 20Hz로 `update`. active일 때만 `/ar/speed_limit/<name>` publish, done이 처음 true가 될 때 `/ar/mission/<name>/done` true 1회. 디버그 자리 `~/debug`(String, 지금은 상태 문자열). README에 "복사해서 새 미션 만드는 법" 5줄.

- [ ] **Step 1: 실패하는 테스트**
```cpp
TEST(TemplateMission, InactiveForOtherMission)  // my 5, update(3, 0.05) → active false
TEST(TemplateMission, ActivePublishesLimit)     // update(5, 0.05) → active, speed_limit 0.1, done false
TEST(TemplateMission, DoneAfterTime)            // done_after 1.0: 0.05씩 19번 → done false, 21번째까지 → done true
TEST(TemplateMission, TimerResetsWhenReentered) // 5에서 0.5s, 0으로 한 번, 다시 5에서 0.6s → done false
```
- [ ] **Step 2: 실패 확인** · **Step 3: 구현** · **Step 4: 통과 확인** · **Step 5: `git status`**

---

### Task 9: `ar_bringup` (설정, launch, 가짜 도구, 전체 흐름 시험)

**Files:**
- Create: `src/ar_bringup/package.xml`, `CMakeLists.txt`, `README.md`
- Create: `config/missions.yaml`, `config/cmd_switch.yaml`
- Create: `launch/autorace.launch.py`, `launch/mission_test.launch.py`
- Create: `scripts/fake_mission_state.py`, `scripts/fake_done.py`, `scripts/fake_start_line.py` (2026-11-15 삭제 → `ar_start_line` 노드, PR #15)
- Test: `test/test_autorace_launch.py` (launch_testing, `test/missions_e2e.yaml`)

**Interfaces:**
- Consumes: 실행 파일 `ar_mission_manager/mission_manager_node`, `ar_cmd_switch/cmd_switch_node`, `ar_mission_template/template_mission_node`

내용:
- `missions.yaml`: 8개 미션을 규정 순서로. 모드와 무관하게 종료 방식은 5 `distance`, 6 `distance`, 3 `done`(max 20), 7 `distance`, 2 `done`(max 30, `s_on_exit` 있음), 8 `distance`, 1 `done`(max 60), 4 `done`(max 90). `s_start`·`length`·`s_on_exit`는 **대략값**이며 각 줄에 `# TODO 도면 실측` 주석. 값은 단조 증가하게.
- `cmd_switch.yaml`: Task 7 기본값을 그대로 적은 파일(팀이 고칠 곳).
- `autorace.launch.py`: 인자 `missions_file`(기본 패키지 config), `use_lane_follower`(false). 노드: mission_manager, cmd_switch. `use_lane_follower:=true`면 `autorace_control/lane_follower`를 파라미터 `ack_cmd_topic:=/ar/cmd/lane`, `autostart:=false`로 실행.
- `mission_test.launch.py`: 인자 `mission`(int). cmd_switch + `fake_mission_state.py <mission>`.
- 스크립트: `fake_mission_state.py <id>` (20Hz, run 1, 해당 id), `fake_done.py <name>` (`/ar/mission/<name>/done` true 1회), `fake_start_line.py` (`/ar/perception/start_line` true 1회, 2026-11-15 삭제 → `ar_start_line` 노드). CMake `install(PROGRAMS ...)`.

- [ ] **Step 1: 실패하는 launch 테스트 작성** — `test_autorace_launch.py`가 mission_manager(`missions_e2e.yaml`) + cmd_switch를 띄우고, 테스트 안에서 `/ar/cmd/lane` {0.4, 0.1}을 50Hz로 publish:
```python
def test_waiting_outputs_zero(self):      # 1초 동안 /limo/ack_cmd 마지막 speed == 0.0
def test_start_follows_lane(self):        # /ar/start → 1초 뒤 speed ≈ 0.4, /ar/mission_state run_state == 1
def test_bump_caps_speed(self):           # /ar/mission/manual_next → mission_id 5, 1초 뒤 speed ≈ 0.2
```
- [ ] **Step 2: 실패 확인** — `colcon build --base-paths src && colcon test --packages-select ar_bringup; colcon test-result --verbose` → FAIL
- [ ] **Step 3: 패키지·설정·launch·스크립트 작성**
- [ ] **Step 4: 통과 확인** — `ar_bringup` `0 failures`
- [ ] **Step 5: 수동 확인** — 터미널 1 `ros2 launch ar_bringup mission_test.launch.py mission:=7`, 터미널 2 `ros2 topic pub -r 20 /ar/cmd/three_lane ackermann_msgs/msg/AckermannDrive "{speed: 0.3, steering_angle: -0.2}"`, 터미널 3 `ros2 topic echo /limo/ack_cmd --once` → speed 0.3, steering_angle -0.2
- [ ] **Step 6: README** · `git status`

---

### Task 10: 전체 확인

- [ ] **Step 1:** `rm -rf build install log && colcon build --base-paths src && colcon test && colcon test-result --verbose` → 모든 패키지 `0 errors, 0 failures`
- [ ] **Step 2:** `grep -rn "rclcpp" src/*/src/*.cpp | grep -v _node.cpp | grep -v main.cpp` → 출력 없음 (로직 파일 ROS 분리 확인)
- [ ] **Step 3:** `grep -rln "/limo/ack_cmd" src` → `ar_cmd_switch`와 문서·설정만
- [ ] **Step 4:** `git status` 결과와 테스트 요약을 문영에게 보고하고 커밋 여부를 묻는다
