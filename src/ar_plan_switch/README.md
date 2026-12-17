# ar_plan_switch

**plan switch**: 미션 번호마다 control 이 따라갈 경로를 고릅니다. 팀 규칙 "미션 결과는 경로로 내고, 고르는 건 plan switch" 의 그 노드입니다.
설계: [`docs/superpowers/specs/2026-11-15-plan-switch-control-design.md`](../../docs/superpowers/specs/2026-11-15-plan-switch-control-design.md)

```mermaid
flowchart LR
    LP["ar_lane_planner<br/>/ar/lane/path (LanePath)"] --> PS["plan_switch<br/>미션 번호 → 출처 표"]
    MN["미션 노드<br/>/ar/plan/&lt;이름&gt; (PlanPath)"] --> PS
    MS["/ar/mission_state"] --> PS
    PS -- "/ar/plan/path (PlanPath)" --> C["control<br/>ar_lane_follower (input_mode plan_path)"]
```

- 출처 표(`config/plan_switch.yaml` `sources`): 미션 번호 0~8 마다 `lane`(차선 경로) 또는 미션 경로 이름.
- 경로가 올 때마다 지금 출처면 넘깁니다. 차선 경로는 `PlanPath(PROFILE_LANE)` 로 바꿔 시각·점·신뢰도·출처·폭을 그대로 옮깁니다.
- 출처 경로가 끊기면 아무것도 넘기지 않아 control 이 경로 끊김으로 정지합니다.
- **진입 유예**: 미션 경로 출처로 들어간 직후 첫 미션 경로가 올 때까지 `grace`(0.3 s) 동안 차선 경로를 계속 넘깁니다.
- 미션은 정하지 않습니다 (미션 번호는 `/ar/mission_state` 에서 받기만).

**지금은 표가 전부 `lane` 입니다.** 미션 노드가 경로로 옮겨 오기 전이라, 미션 명령은 아직 `ar_cmd_switch` 가 고릅니다.
미션 하나를 옮길 때는 같은 커밋에서 ① 그 미션의 `/ar/cmd/<이름>` 발행 제거 ② `cmd_switch.yaml` 모드를 `LANE` ③ 이 표의 출처를 그 이름으로 ④ `ar_lane_follower` 설정 `profiles` 에 그 이름과 실차 값. ④가 빠지면 control 은 미션 경로를 버리고 이 노드는 차선 경로를 끊어 차가 섭니다.

## 입출력

| 구독 | 타입 | 설명 |
|---|---|---|
| `/ar/mission_state` | `ar_msgs/MissionState` | 지금 미션 번호 |
| `/ar/lane/path` (`lane_topic`) | `ar_msgs/LanePath` | 차선 경로 |
| `/ar/plan/<이름>` (`mission_topic_prefix` + 표의 이름) | `ar_msgs/PlanPath` | 미션 경로 |

| 발행 | 타입 | 설명 |
|---|---|---|
| `/ar/plan/path` (`output_topic`) | `ar_msgs/PlanPath` | 고른 경로 → control |
| `~/source` | `std_msgs/String` | 고른 출처 (바뀔 때, transient local) |

## 검증

```bash
colcon test --packages-select ar_plan_switch && colcon test-result --verbose
```
`test_plan_selector`: 표 검증(9개·빈 이름), 출처 선택, 다른 미션 경로 무시, 진입 유예와 그 끝, 같은 미션 번호가 계속 와도 유예 재시작 안 함, 차선 복귀 즉시, 범위 밖 번호 = lane, LanePath→PlanPath 필드 보존.
