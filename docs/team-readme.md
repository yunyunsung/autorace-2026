# Autorace 2026 · LIMO 자율주행

WeGo-Robotics × 국민대학교 **Autorace 2026** LIMO 자율주행 대회 준비 저장소입니다.

> ### 개발 환경
> - **차량** : WeGo LIMO Pro (Jetson Orin Nano, Dabai DC1 카메라, YDLidar, Ackermann 모드)
> - **OS** : Ubuntu 22.04 LTS
> - **ROS** : ROS 2 Humble
> - **언어** : C++17 (`ament_cmake`). 인지 모델(YOLO·HybridNets 계열)은 Python 혼용 허용
> - **빌드** : colcon

---

## 대회 한눈에 보기

10m × 6m 트랙을 **시계방향으로 한 바퀴** 돌며 미션 8개를 순서대로 수행합니다. (기준: [`docs/Autorace2026_규정집_v3.pdf`](Autorace2026_규정집_v3.pdf), 11/12 v3)

| 주행 순서 | 미션 | 배점 | 핵심 판정 |
|:---:|---|:---:|---|
| 1 | **5. 서행 구간 (방지턱)** | 10 | 0.2m/s 이하로 감속 |
| 2 | **6. 서행 유도선** | 15 / 10 / 5 | 0.2m/s 이하 서행, 직전 헤딩 유지, 체크포인트마다 균등 배점 |
| 3 | **3. 보행자 표지판 정지** | 10 | 정지선 ±5cm 완전 정지, 3초 이상 대기 |
| 4 | **7. 3차선 정적 장애물 회피** | 10 / 6 / 3 | 정차 LIMO 7대 회피, 접촉 시 감점, 체크포인트마다 균등 배점 |
| 5 | **2. 갈림길 A/B** | 10 | 표지판이 가리키는 방향으로 진입 |
| 6 | **8. 라바콘 회피** | 15 / 10 / 5 | 콘 전도·이탈 시 개당 감점, 차선 판정 안 함, 체크포인트마다 균등 배점 |
| 7 | **1. 신호등 정지·발진** | 15 | 정지선 ±5cm, 녹색 후 15초 안에 출발 |
| 8 | **4. T자 주차** | 15 / 7 / 0 | 차체 네 모서리 기준 |

공통 규칙: 미션마다 **15초 안에 진입·출발**해야 하고, 전체 주행 제한은 **10분**입니다.
판정 기준점은 규정집 v3 에서 **뒷바퀴**로 바뀌었지만, **정지 미션(1 신호등·3 보행자)은 앞바퀴 기준**으로 바뀌었고 제동거리까지 넣어 실차에서 통과를 확인했습니다 (11/14~15). 미션 순서표의 거리 s 도 앞바퀴 기준입니다.

---

## 시스템 흐름

평소에는 **차선 추종**이 차를 몰고, 미션 구간에 들어가면 **미션 매니저**가 상태를 바꿔 **스위치**가 그 미션에 맞는 명령 하나를 고릅니다.

```mermaid
flowchart LR
    CAM["카메라"] --> PER["ar_lane_perception<br/>DA·LL 마스크"]
    PER --> LANE["lane_follower<br/>차선 추종"]
    ODOM["/odom"] --> MM["ar_mission_manager<br/>미션 순서 진행"]
    LINE["/ar/perception/start_line<br/>흰 시작선"] -.-> MM
    MM -- "/ar/mission_state" --> SW["ar_cmd_switch<br/>명령 하나 선택"]
    MM -- "/ar/mission_state" --> MN["미션 노드들<br/>주차·3차선·신호등 …"]
    MN -- "/ar/mission/#lt;이름#gt;/done" --> MM
    LANE -- "/ar/cmd/lane" --> SW
    MN -- "/ar/cmd/#lt;이름#gt;<br/>/ar/speed_limit/#lt;이름#gt;" --> SW
    SW -- "/limo/ack_cmd" --> BASE["limo_base<br/>모터"]
```

1. **기본 주행** : 카메라 영상에서 주행 영역(DA)·차선(LL)을 인식하고, 차선 추종 노드가 Pure Pursuit로 조향·속도를 정합니다.
2. **미션 판단** : `ar_mission_manager`가 odom 진행 거리와 흰 시작선으로 지금 어느 미션 구간인지 판단해 20Hz로 방송합니다. (LIMO에는 GPS가 없음)
3. **미션 동작** : 각 미션 노드는 자기 미션일 때만 명령(또는 속도 제한)을 내고, 끝나면 `done`을 보냅니다.
4. **최종 제어** : `ar_cmd_switch`가 미션별 모드에 따라 명령 **하나**만 `/limo/ack_cmd`로 보냅니다. 감속은 즉시, 조향은 부드럽게 바꾸고, 입력이 끊기면 멈춥니다.

설계 문서: [`docs/superpowers/specs/2026-11-09-mission-manager-foundation-design.md`](superpowers/specs/2026-11-09-mission-manager-foundation-design.md)

---

## 패키지 구조

패키지 안의 로직은 자유롭게 구현하되, 패키지끼리 주고받는 **토픽(입출력)은 반드시 협의해서 맞춥니다.**

| 패키지 | 기능 요약 |
|---|---|
| [**`ar_msgs`**](../src/ar_msgs) | 공용 메시지 (`MissionState`, `LanePath`, `BevGrid`, `LaneFollowerStatus`) |
| [**`ar_mission_manager`**](../src/ar_mission_manager) | 미션 순서 진행 (진입·종료·재출발), 상태 방송 |
| [**`ar_cmd_switch`**](../src/ar_cmd_switch) | 미션별 명령 선택, 안전 정지, `/limo/ack_cmd` 단일 발행 (전환 기간, 미션이 다 경로로 옮겨 오면 은퇴) |
| [**`ar_mission_template`**](../src/ar_mission_template) | 새 미션 노드를 만들 때 복사하는 뼈대 |
| [**`ar_motion_calib`**](../src/ar_motion_calib) | 저속 회전반경·정지거리·주차 회전 측정 도구, 구간 odom (`SegmentOdom`) |
| [**`ar_ground_vision`**](../src/ar_ground_vision) | 바닥 영상 공용 로직: 카메라 바닥 투영, 마스크 → 바닥 격자 → 가로 띠, 횡단보도 정지선 추적 (주차·M3·M1) |
| [**`ar_parking`**](../src/ar_parking) | 미션 4 T자 주차: 시작선 초기화 + 칸 흰 선 정합으로 경로 추종, 1행 2열 전면 주차 |
| [**`ar_plan_switch`**](../src/ar_plan_switch) | plan switch: 미션 번호마다 따라갈 경로(차선/미션 경로)를 골라 `/ar/plan/path` → control |
| [**`ar_slow_zone`**](../src/ar_slow_zone) | 미션 5·6 주행 중이면 `/ar/control/slow` |
| [**`ar_start_line`**](../src/ar_start_line) | 흰 시작선 알림: 흰 가로선 마스크 → 앞바퀴가 선에 닿으면 `/ar/perception/start_line` (미션 진입·거리 보정) |
| [**`ar_traffic_light`**](../src/ar_traffic_light) | 미션 1 신호등 판정: 검출(몸체·불빛) → 최근 0.5 s 창으로 GO 확정·해제, 정지선(ar_pedestrian 노드)에 선 뒤 GO 면 출발 |
| [**`ar_pedestrian`**](../src/ar_pedestrian) | 미션 3 보행자 정지: 흰 가로선 마스크로 횡단보도 정지선을 잡아 앞바퀴 ±5 cm 정지, 3.5 s 대기 뒤 출발 → `/ar/speed_limit/pedestrian` |
| [**`ar_bringup`**](../src/ar_bringup) | 전체 실행 launch, 설정 YAML, 가짜 시험 도구 |
| [**`ar_lane_planner`**](../src/ar_lane_planner) | DA 마스크 → BEV → 차로 중심 경로 `/ar/lane/path` |
| [**`ar_lane_follower`**](../src/ar_lane_follower) | **control**: 고른 경로 → 명령 `/ar/cmd/lane`. 차선은 Pure Pursuit + 코너 래치(실차 튜닝), 미션 경로는 미션별 값, `/ar/control/stop·slow`. `RUN_DRIVING` 일 때만 |
| [**`ar_pose`**](../src/ar_pose) | 차선 주행 공용 좌표·포즈 유틸 |
| [**`ar_lidar`**](../src/ar_lidar) | 라이다 `/scan` → base_link 점 `/ar/lidar/points_base` (카메라 BEV 와 같은 좌표), 정합 확인 화면 |
| [**`ar_path_tracker`**](../src/ar_path_tracker) | 미션 공통 조향: 경로(점 목록) → 속도·조향각 (Pure Pursuit, 끝 정지, 후진) |
| [**`ar_cones`**](../src/ar_cones) | 미션 8 라바콘 협로: 라이다 점 → 좌우 콘 줄 사이 중심선 → `ar_path_tracker` → `/ar/cmd/cones` |
| [**`ar_static_obstacle`**](../src/ar_static_obstacle) | 미션 7 정적 장애물 회피 (3차선): 라이다 장애물 → 차선 점유 → 차선 변경 → `/ar/cmd/three_lane` |
| [**`ar_fork_sign`**](../src/ar_fork_sign) | 갈림길 A/B 표지판 확인: M7 동안 표지판류 후보를 원본에서 잘라 분류기(A/B/없음)로 확인 → `/ar/perception/fork_signs` (M7 입력) |
| `autorace_control` | 옛 Python 차선 추종. 오프라인 도구(`tools/bag_viz.py` 등)와 테스트 기준값 생성에만 쓴다 |
| [**`ar_lane_perception`**](../src/ar_lane_perception) | 인지 (C++, TensorRT FP16): 카메라 → DA·LL·흰 가로선 마스크 `/ar/lane/*_mask`, 객체 검출 `/ar/perception/detections` |

---

## 개발 규칙

### 코드 스타일

- 패키지 이름만 봐도 역할이 보이게 합니다. 접두어는 `ar_`, 토픽은 `/ar/...`.
- 메시지는 `ar_msgs` 한 패키지에 모으고, 필드마다 주석과 상수를 답니다.
- **로직과 ROS를 나눕니다.** 판단은 ROS를 모르는 클래스에, 토픽 연결은 `*_node.cpp`에 둡니다. 로직은 테스트부터 씁니다.
- 설정값은 코드에 박지 않고 YAML 파라미터로 뺍니다.
- **토픽 하나에 publisher 하나.** 특히 `/limo/ack_cmd`는 `ar_cmd_switch`만 냅니다.

### 패키지 만들기

```bash
cd src
ros2 pkg create --build-type ament_cmake ar_<이름> --dependencies rclcpp ar_msgs
```

미션 노드는 [`ar_mission_template`](../src/ar_mission_template)을 복사해서 시작합니다.

### 패키지 README에 입출력 적기

다른 팀원이 내부 로직을 몰라도 가져다 쓸 수 있게, 패키지마다 README에 아래 세 가지를 표로 적습니다.

- **Subscribed Topics (입력)** : 받는 토픽과 메시지 타입
- **Published Topics (출력)** : 내보내는 토픽과 메시지 타입
- **Parameters** : 바꿀 수 있는 파라미터와 기본값

---

## 주요 과제

| 영역 | 과제 | 담당 |
|---|---|---|
| 인지 | HybridNets 대회장 조명 대응 (`right`·`left` 구간 차선 인식), 표지판·신호등 객체 인식 | 준수·윤성 |
| 주행 | 차선 추종 실차 튜닝, 3차선·라바콘·주차용 공통 조향 함수 | 허재 |
| 미션 | 미션 매니저 실측(미션별 거리), 흰 시작선 검출, 주차 | 문영 |
| 미션 노드 | 보행자·신호등 정지(±5cm), 3차선 회피, 갈림길, 라바콘 | 배정 예정 |

---

## docs/

| 경로 | 내용 |
|---|---|
| `Autorace2026_규정집_v3.pdf` | 대회 규정집 (11/12 v3, **기준 문서**). 10/8 수정본에서 바뀐 점: 판정 기준점 앞바퀴 → 뒷바퀴(정지 미션은 앞바퀴), 미션 6·7·8 체크포인트 균등 배점, 미션 6 서행 명시, 미션 8 차선 밟음 감점 제외 |
| `Autorace2026_mission_detail_draft.docx.pdf` | 미션 상세 (9/28 초안) |
| `2026Track*` | 트랙 도면 (PDF/DWG/DXF/PNG, 10m × 6m) |
| `LIMO 로봇 기능 현황.pdf` | 차량 기능 점검 (10/26) |
| `meetings/` | 팀 회의 안건·결과 |
| `parking/` | T자 주차 설계 자료, 구간 초기화(기준점 재정렬) 방법론 |
| `superpowers/` | 설계 문서(`specs/`)와 구현 계획(`plans/`) |
| `lane-control.md`, `HANDOFF.md` | 차선 주행(lane-control 브랜치) 진행 기록과 인계 문서 |
| `debate/`, `curve_debate/` | 차선 추종 제어 설계 토론 기록 |
