# Autorace2026 ROS 2 패키지

WeGo LIMO Pro (ROS 2 Humble, Jetson) 자율주행 패키지 모음입니다. 패키지 접두어는 `ar_`, 토픽은 `/ar/...` 입니다.

> ### 개발 환경
> - **OS** : Ubuntu 22.04 LTS
> - **ROS** : ROS 2 Humble
> - **언어** : C++17 (인지 모델 노드는 Python 허용)
> - **빌드** : colcon

---

## 시스템 흐름

팀 규칙 다섯 개로 움직입니다 (설계: [`docs/superpowers/specs/2026-11-15-plan-switch-control-design.md`](../docs/superpowers/specs/2026-11-15-plan-switch-control-design.md)).

1. **미션은 미션 매니저 혼자 정합니다.** `/ar/mission_state` 하나를 20 Hz 로 뿌리고, 미션 번호는 `MissionState.msg` 안 상수입니다.
2. **미션 노드는 자기 상태일 때만 일합니다** (자기 미션 번호 + `RUN_DRIVING`).
3. **미션 결과는 경로로 내고, 고르는 건 plan switch 입니다.** 미션 노드는 `/ar/plan/<이름>`(`ar_msgs/PlanPath`), `ar_plan_switch` 가 미션 번호마다 하나를 골라 control 로.
4. **경로로 못 하는 동작만 Bool 로 control 에 직접**: `/ar/control/stop`(정지 유지), `/ar/control/slow`(0.2 m/s 서행).
5. **끝은 `/ar/mission/<이름>/done` (Bool) 로 알립니다.**

```mermaid
flowchart LR
    CAM["카메라"] --> PER["ar_lane_perception<br/>DA·LL·흰 가로선 마스크"]
    PER --> PLAN["ar_lane_planner<br/>/ar/lane/path"]
    PER --> SL["ar_start_line"]
    SL -- "/ar/perception/start_line" --> MM["ar_mission_manager<br/>미션 순서 진행"]
    ODOM["/odom"] --> MM
    MM -- "/ar/mission_state" --> MN["미션 노드들"]
    MM -- "/ar/mission_state" --> PS["ar_plan_switch<br/>경로 하나 선택"]
    MN -- "/ar/mission/#lt;이름#gt;/done" --> MM
    PLAN --> PS
    MN -- "/ar/plan/#lt;이름#gt;" --> PS
    PS -- "/ar/plan/path" --> CTL["control<br/>ar_lane_follower"]
    MN -- "/ar/control/stop·slow" --> CTL
    CTL -- "/ar/cmd/lane" --> SW["ar_cmd_switch<br/>(전환 기간)"]
    MN -. "/ar/cmd/#lt;이름#gt;, /ar/speed_limit/#lt;이름#gt;<br/>(아직 안 옮긴 미션·예외)" .-> SW
    SW -- "/limo/ack_cmd" --> BASE["limo_base<br/>모터"]
```

**control** 은 실차 튜닝된 차선 추종 노드(`ar_lane_follower`)를 키운 것입니다. 차선 경로는 기존 튜닝 그대로, 미션 경로는 미션마다 실차에서 맞춘 값(`profiles.<이름>`)으로 따라갑니다.

**전환 기간 (지금)**: plan switch 표는 전부 `lane` 이고, 미션 노드는 아직 `/ar/cmd/<이름>`·`/ar/speed_limit/<이름>` 으로 내며 `ar_cmd_switch` 가 고릅니다.
미션을 하나씩 경로로 옮깁니다 (라바콘 → 3차선 → …). 다 옮기면 cmd_switch 를 없애고 control 이 `/limo/ack_cmd` 를 냅니다.

**예외 (팀 결정)**: M4 주차는 자체 제어기로 직접 명령, M3 보행자·M1 신호등 정지는 숫자 속도 제한(정지선까지 남은 거리에 맞춘 감속, 실차 오차 1 cm 안).

---

## 패키지 구조

| 패키지 | 기능 요약 |
|---|---|
| **`ar_msgs`** | 공용 메시지 (`MissionState`, `PlanPath`, `LanePath`, `BevGrid`, `LaneFollowerStatus`, `Detection*`) |
| **`ar_mission_manager`** | 미션 순서 진행 (진입·종료·재출발), 상태 방송 |
| **`ar_plan_switch`** | plan switch: 미션 번호마다 따라갈 경로(차선/미션 경로)를 골라 `/ar/plan/path` |
| **`ar_cmd_switch`** | 미션별 명령 선택, 안전 정지, `/limo/ack_cmd` 단일 발행 (전환 기간, 미션이 다 경로로 옮겨 오면 은퇴) |
| **`ar_slow_zone`** | 미션 5·6 주행 중이면 `/ar/control/slow` (미션 노드가 없는 서행 구간) |
| **`ar_mission_template`** | 새 미션 노드를 만들 때 복사하는 뼈대 |
| **`ar_motion_calib`** | 저속 회전반경·정지거리·주차 회전 측정 도구, 구간 odom (`SegmentOdom`) |
| **`ar_ground_vision`** | 바닥 영상 공용 로직: 카메라 바닥 투영, 마스크 → 바닥 격자 → 가로 띠, 횡단보도 정지선 추적 (주차·M3·M1) |
| **`ar_parking`** | 미션 4 T자 주차: 시작선 초기화 + 칸 흰 선 정합으로 경로 추종, 1행 2열 전면 주차 |
| **`ar_start_line`** | 흰 시작선 알림: 흰 가로선 마스크 → 앞바퀴가 선에 닿으면 `/ar/perception/start_line` (미션 진입·거리 보정) |
| **`ar_traffic_light`** | 미션 1 신호등 판정: 검출(몸체·불빛) → 최근 0.5 s 창으로 GO 확정·해제, 정지선(ar_pedestrian 노드)에 선 뒤 GO 면 출발 |
| **`ar_fork_sign`** | 갈림길 A/B 표지판 확인: M7 동안 표지판류 후보를 원본에서 잘라 분류기(A/B/없음)로 확인 → `/ar/perception/fork_signs` (M7 입력) |
| **`ar_pedestrian`** | 미션 3 보행자 정지: 흰 가로선 마스크로 횡단보도 정지선을 잡아 앞바퀴 ±5 cm 정지, 3.5 s 대기 뒤 출발 → `/ar/speed_limit/pedestrian` |
| **`ar_bringup`** | 전체 실행 launch, 설정 YAML, 가짜 시험 도구 |
| **`ar_lane_planner`** | DA 마스크 → BEV → 차로 중심 경로 `/ar/lane/path` |
| **`ar_lane_follower`** | **control**: 고른 경로 → 명령 `/ar/cmd/lane`. 차선은 Pure Pursuit(실차 튜닝), 미션 경로는 `ar_path_tracker` + 미션별 값, `/ar/control/stop·slow`. `RUN_DRIVING` 일 때만 |
| **`ar_pose`** | 차선 주행 공용 좌표·포즈 유틸 |
| `autorace_control` | 옛 Python 차선 추종 (오프라인 도구·테스트 기준값용) |
| **`ar_lane_perception`** | 차선 인지 (C++, TensorRT FP16): 카메라 → DA·LL 마스크 |

---

## 패키지 개발 규칙

1. **로직과 ROS를 나눕니다.** 판단은 ROS를 모르는 클래스(`*.cpp`)에, 토픽 연결은 `*_node.cpp`에 둡니다. 로직은 gtest로 먼저 테스트합니다.
2. **README에 입출력을 적습니다.** 다른 팀원이 내부를 몰라도 쓸 수 있게 Subscribed Topics(입력) / Published Topics(출력) / Parameters 표를 적습니다.
3. **토픽 하나에 publisher 하나.** `/limo/ack_cmd`는 `ar_cmd_switch`만, `/ar/cmd/lane`은 control(`ar_lane_follower`)만 냅니다. 새 미션 노드는 `/ar/plan/<이름>`(PlanPath)으로 경로를 내고, 경로로 못 하는 동작만 `/ar/control/stop·slow` 로 보냅니다.
4. **새 미션 노드**는 `ar_mission_template`을 복사해서 시작합니다.

## 빌드와 테스트

```bash
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v anaconda | paste -sd:)   # anaconda가 있는 PC
source /opt/ros/humble/setup.bash
colcon build --base-paths src && source install/setup.bash
colcon test && colcon test-result --verbose
```
