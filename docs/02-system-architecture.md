# 02 시스템 아키텍처

평소에는 **차선 주행**이 차를 몰고, 미션 구간에 들어가면 **미션 매니저**가 상태를 바꿔 **명령 선택 노드**가 그 미션에 맞는 명령 하나를 고릅니다.

```mermaid
flowchart LR
    CAM["카메라"] --> PER["ar_lane_perception<br/>DA·LL·SL 마스크, 검출"]
    PER --> PLAN["ar_lane_planner<br/>차로 중심 경로"]
    PLAN --> PS["ar_plan_switch<br/>미션별 경로 고르기"]
    PS --> CTRL["ar_lane_follower<br/>control"]
    ODOM["/odom · /imu"] --> MM["ar_mission_manager<br/>미션 순서 진행"]
    LINE["ar_start_line<br/>흰 시작선"] -.-> MM
    MM -- "/ar/mission_state 20Hz" --> PS
    MM -- "/ar/mission_state" --> MN["미션 노드들<br/>3차선·라바콘·주차·신호등 …"]
    MN -- "/ar/mission/&lt;이름&gt;/done" --> MM
    CTRL -- "/ar/cmd/lane" --> SW["ar_cmd_switch"]
    MN -- "/ar/cmd/&lt;이름&gt;<br/>/ar/speed_limit/&lt;이름&gt;" --> SW
    SW -- "/limo/ack_cmd" --> BASE["limo_base"]
```

## 흐름

1. **인지**: `ar_lane_perception` 이 카메라 영상 한 장에서 주행가능영역(DA)·차선(LL)·흰 가로선(SL) 마스크와 표지판·신호등 검출을 한 번에 냅니다 (HybridNets 멀티태스크, TensorRT FP16). → [03](03-perception.md), [07](07-tensorrt.md)
2. **경로**: `ar_lane_planner` 가 DA 마스크를 바닥 좌표로 펴 차로 중심 경로를 만듭니다. → [04](04-lane-driving.md)
3. **미션 판단**: `ar_mission_manager` 가 odom 진행 거리와 흰 시작선 알림으로 지금 어느 미션인지 정해 20Hz로 방송합니다.
4. **미션 동작**: 미션 노드는 자기 미션일 때만 명령이나 속도 상한을 내고, 끝나면 `done` 을 보냅니다.
5. **최종 명령**: `ar_cmd_switch` 가 미션별 모드에 따라 명령 **하나**만 `/limo/ack_cmd` 로 보냅니다. 감속은 즉시, 조향과 가속만 부드럽게 바꾸고, 입력이 끊기면 멈춥니다.

## 미션 매니저: GPS 없이 구간 정하기

- 순서표 `ar_bringup/config/missions.yaml` 에 미션마다 시작 거리 `s_start`, 길이, 끝나는 조건이 있습니다.
- **진입은 구간 밖에서만** 일어납니다(흰 시작선이 거리 창 안에서 보임, 거리 강제 진입, 수동). **종료는 구간 안에서만** 일어납니다(미션의 `done`, 구간 길이, 시간 초과).
- 흰 시작선을 창 안에서 보면 진행 거리를 순서표 값으로 **다시 맞춥니다.** 바퀴 미끄러짐 오차가 미션 하나 구간 안에서만 쌓입니다.
- 구간 안에서는 흰 선과 거리 강제 진입을 무시합니다. 3차선·라바콘에서 좌우로 움직이면 odom 거리가 실제보다 길게 쌓이기 때문입니다.
- `s_start` 는 odom이 세는 거리입니다. 차가 커브를 안쪽으로 돌아 odom 거리는 도면의 약 0.951배였습니다(11-15 실측).

## 명령 선택과 이어받기

- 미션마다 모드가 있습니다: 차선 명령 그대로(`LANE`), 차선 조향 + 미션 속도 상한(`LANE_MISSION_SPEED`, 보행자·신호등), 미션 노드 명령(3차선·라바콘·주차).
- 미션 노드가 직접 운전하던 구간이 끝나는 순간이 위험했습니다. 그동안 차선 노드가 뒤에서 혼자 계산한 값이 그대로 넘어가 조향이 +0.5에서 −0.4로, 속도가 0.3에서 0.81 m/s로 튀었습니다(11-15 22:12 bag).
  그래서 차선 노드가 **실제 속도와 마지막 조향에서 출발**해 속도는 0.4 m/s²로만 올리고 조향은 0.5\~2.0초 동안 섞도록 했습니다(`handoff_*`).
- 미션 매니저가 죽으면 차가 서야 합니다. 차선 노드는 주행 중 미션 상태가 0.3초 넘게 끊기면 매 틱 0을 냅니다.

## 패키지 규칙

팀이 정한 규칙입니다. 노드 20여 개를 넷이 동시에 만들면서도 서로 부딪히지 않은 이유입니다.

- **로직과 ROS를 나눕니다.** 판단은 ROS를 모르는 클래스에 두고 gtest로 시험합니다. 토픽 연결은 `*_node.cpp` 에만 둡니다.
- **토픽 하나에 publisher 하나.** `/limo/ack_cmd` 는 `ar_cmd_switch` 만 냅니다.
- **설정값은 YAML에만.** 코드에 기본값을 두지 않아 YAML에 이름이 빠지면 노드가 바로 멈춥니다.
- **패키지 README에 입출력을 적습니다.** 받는 토픽, 내는 토픽, 파라미터와 기본값.
- 메시지는 `ar_msgs` 한 패키지에 모읍니다 (`MissionState`, `LanePath`, `PlanPath`, `BevGrid`, `DetectionArray`, `LaneFollowerStatus`).

## 패키지 목록

| 패키지 | 하는 일 |
|---|---|
| [`ar_lane_perception`](../src/ar_lane_perception) | 카메라 → DA·LL·SL 마스크, 객체 검출 (C++ TensorRT FP16) |
| [`ar_lane_planner`](../src/ar_lane_planner) | DA 마스크 → BEV → 차로 중심 경로 |
| [`ar_lane_follower`](../src/ar_lane_follower) | control: 경로 → 명령 (Pure Pursuit, 코너 래치·보조, 이어받기) |
| [`ar_path_tracker`](../src/ar_path_tracker) | 미션 공통 조향: 점 목록 경로 → 속도·조향 |
| [`ar_lidar`](../src/ar_lidar) | `/scan` → base_link 점, 카메라 정합 확인 화면 |
| [`ar_static_obstacle`](../src/ar_static_obstacle) | 미션 7 3차선 회피 + 갈림길 방향 |
| [`ar_fork_sign`](../src/ar_fork_sign) | 갈림길 A/B 표지판을 원본 크롭 분류기로 다시 확인 |
| [`ar_cones`](../src/ar_cones) | 미션 8 라바콘 협로 |
| [`ar_traffic_light`](../src/ar_traffic_light) | 미션 1 신호등 판정 |
| [`ar_pedestrian`](../src/ar_pedestrian) | 미션 3 보행자 정지선 정지 (미션 1 정지선에도 같은 노드) |
| [`ar_parking`](../src/ar_parking) | 미션 4 T자 주차 |
| [`ar_slow_zone`](../src/ar_slow_zone) | 미션 5·6 서행 |
| [`ar_start_line`](../src/ar_start_line) | 흰 시작선 알림 (미션 진입·거리 보정) |
| [`ar_mission_manager`](../src/ar_mission_manager) | 미션 순서 진행, 상태 방송 |
| [`ar_plan_switch`](../src/ar_plan_switch) | 미션 번호마다 따라갈 경로 고르기 |
| [`ar_cmd_switch`](../src/ar_cmd_switch) | 명령 하나 선택, 안전 정지 |
| [`ar_ground_vision`](../src/ar_ground_vision) | 바닥 투영·가로 띠·정지선 추적 공용 로직 |
| [`ar_motion_calib`](../src/ar_motion_calib) | 회전반경·정지거리 측정 도구 |
| [`ar_bringup`](../src/ar_bringup) | 전체 launch, 차량 보정값(`vehicle.yaml`), 미션 순서표 |
| [`ar_msgs`](../src/ar_msgs) | 공용 메시지 |
