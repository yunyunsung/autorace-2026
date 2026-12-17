# 설계: plan switch + control (미션 매니저 통합, 2026-11-15)

## 왜
팀 규칙 다섯 개로 주행 구조를 정리한다.

1. 미션은 미션 매니저 혼자 정한다. `/ar/mission_state`(ar_msgs/MissionState) 하나를 20 Hz 로 뿌리고, 미션 번호는 msg 안 상수다.
2. 미션 패키지는 자기 상태(자기 미션 번호 + `RUN_DRIVING`)일 때만 일한다.
3. 미션 결과는 **경로**로 내고, 어느 경로를 따라갈지는 **plan switch** 가 고른다.
4. 경로로 못 하는 동작만 Bool 로 control 에 직접 보낸다: `/ar/control/stop`, `/ar/control/slow`(0.2 m/s 상한).
5. 미션 끝은 `/ar/mission/<이름>/done` (Bool) 로 알린다.

가장 우선하는 것: **실차 튜닝된 차선 주행이 그대로 남는 것.** 다른 경로도 같은 노드로 따라가되, 경로 종류마다 실차에서 맞춘 값을 쓴다.

## 목표 / 하지 않을 것
- 목표: 경로 메시지, plan switch, control(차선 추종 노드 확장), stop·slow Bool 의 골격. 차선 주행은 같은 입력에 같은 출력.
- 하지 않음(이번): 미션 노드 출력 전환, `ar_cmd_switch` 제거. 미션 내부 로직 변경.
- 실패로 보는 것: 차선 주행 동작이 바뀜, 한 토픽에 publisher 둘, 미션 경로에서 차선 전용 동작(코너 래치·끊김 회전)이 돎.

## 접근 (고른 것: A)
| | 방법 | 판단 |
|---|---|---|
| **A** | 차선 추종 노드를 control 로 키움. 경로 종류(차선/미션)마다 추종기·값 선택 | **채택.** 차선 주행 그대로, 검증된 지연 보정·자이로를 같이 씀 |
| B | 공용 경로 추종 라이브러리로 control 새로 만들고 차선 기능 이식 | 차선 주행이 바뀔 위험, 재튜닝 필요 |
| C | control 안에 서로 무관한 두 추종기를 그냥 둠 | "차선 추종을 따른다"는 취지에 안 맞음 |

## 구조
```
lane_planner ─/ar/lane/path(LanePath)─┐
미션 노드    ─/ar/plan/<이름>(PlanPath)─┤→ plan_switch ─/ar/plan/path(PlanPath)→ control(lane_follower) ─/ar/cmd/lane→ cmd_switch ─/limo/ack_cmd
                                        ↑ /ar/mission_state                          ↑ /ar/control/stop, /ar/control/slow
```
- **PlanPath**(ar_msgs): header(base_link + 영상 시각이 기본, odom 도 가능), mission_id, profile(`PROFILE_LANE`/`PROFILE_MISSION`), profile_name, x[], y[], speed(0 = 프로파일 기본), stop_at_end, conf, source, width.
- **plan_switch**: 미션 번호마다 출처(`lane` 또는 미션 이름) 표. 고른 출처만 `/ar/plan/path` 로 넘긴다. 미션 진입 직후 미션 경로가 아직 없으면 0.3 s 동안 차선 경로를 넘기고, 그 뒤 끊기면 아무것도 안 보낸다(control 이 끊김으로 정지).
- **control**(ar_lane_follower): LANE 경로는 기존 `PurePursuit`(코드 그대로), MISSION 경로는 `ar_path_tracker::PathTracker`(cones·static_obstacle 실차 값이 이 방식 기준) + `profiles.<이름>` 값. 매 틱 하나만 돈다. 출처가 바뀌면 직전 출력에서 이어받고(급정지 방지), 차선으로 돌아오면 코너 래치를 지운다.
- **stop / slow**: control 은 미션을 판단하지 않는다. 마지막 값을 쓰되 0.3 s 넘게 안 오면 꺼진 것으로 보고, mission_id 가 바뀌면 지운다. 보내는 노드는 켜는 동안 10 Hz 이상 계속 보낸다.
- **slow_zone**: M5 방지턱·M6 서행 유도선에는 미션 노드가 없어서, mission 5·6 + 주행 중이면 `/ar/control/slow` 를 보내는 작은 노드를 둔다 (M6 노드가 병합되면 M6 는 그 노드가 맡는다).

## 예외 (팀 결정)
- **M4 주차**: 자체 제어기(주차장 도면 좌표, 지연 예측·옆오차 보정·라이다 정지)로 실차에서 통과 → 직접 명령 유지.
- **M3 보행자·M1 신호등**: 정지선 앞 감속을 남은 거리에 맞춘 **속도 제한값(숫자)** 으로 내서 오차 1 cm 안으로 섬 → 숫자 속도 제한 유지 (규칙 4 의 예외).
- **판정 기준점**: 규정집 v3 는 뒷바퀴. 정지 미션은 앞바퀴 기준으로 바뀌었고 제동거리까지 넣어 실차 통과 확인. 순서표 s·흰 시작선 알림은 앞바퀴 기준.

## 전환 순서
1. (이번) 골격: PlanPath, plan_switch(표 전부 lane), control 확장, stop·slow, slow_zone. `cmd_switch` 그대로.
2. M8 라바콘 → PlanPath(profile cones). 같은 커밋에서 `/ar/cmd/cones` 제거 + cmd_switch M8 = LANE + plan_switch M8 = cones + lane_follower `profiles` 에 cones (이미 있음).
3. M7 3차선 → 같은 방식 (속도 조정은 PlanPath.speed, 정지는 빈 경로).
4. M5·M6: 실차에서 slow 확인 뒤 cmd_switch 상한 제거(LANE).
5. 마지막: cmd_switch 은퇴. control 이 `/limo/ack_cmd` 를 내고, 예외(M3·M1 속도 제한, M4 직접 명령)를 control 입력으로 받는다.

전환 기간 규칙: `/ar/cmd/lane` 은 control 만, `/limo/ack_cmd` 는 cmd_switch 만 낸다.

## 리뷰 반영 (11/15)
- stop·slow 상한은 걸려 있을 때만 줄인다 (줄이는 건 d_max 안). 풀리는 틱부터 추종기 출력을 그대로 → 예전 cmd_switch 상한 해제와 같은 차선 출력.
- odom 프레임 PlanPath 는 control 과 같은 IMU 보정 방향으로 만든다 (control 은 x,y=/odom, yaw=IMU 보정). 기본은 base_link + stamp.
- 미션을 옮길 때 할 일에 ④ `ar_lane_follower` `profiles` 에 그 이름과 실차 값 추가. 빠지면 plan_switch 는 차선 경로를 끊고 control 은 미션 경로를 버려 차가 선다.

## 빌더에게 남긴 것
- 메시지·파라미터 이름, 파일 위치, 시험 구성.
- 실차 확인 필요: control 을 plan 입력으로 바꾼 뒤 차선 주행 동일성, M5·M6 slow 를 control 에서 걸 때 조향 감쇠 기준 속도 차이, 흰 시작선 알림.
