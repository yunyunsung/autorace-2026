# ar_slow_zone

서행 구간 노드. 미션 노드가 없는 서행 미션(5 방지턱, 6 서행 유도선)에서 주행 중이면 `/ar/control/slow` (std_msgs/Bool) 를 true 로 계속 보냅니다.
control(`ar_lane_follower`)이 받아 속도를 0.2 m/s 이하로 자릅니다. 팀 규칙 "경로로 못 하는 동작만 Bool 로 control 에 직접" 의 서행입니다.

- `/ar/mission_state` 가 올 때마다(20 Hz) 판단: 서행 미션 + `RUN_DRIVING` 이면 true, 벗어나는 순간 false 한 번.
- 미션을 정하지 않습니다 (미션 번호는 받기만).
- 지금은 `ar_cmd_switch` 의 M5·M6 0.2 상한도 그대로입니다. 실차에서 control 쪽 서행을 확인한 뒤 cmd_switch 를 `LANE` 으로 바꿉니다.
- M6 서행 유도선 노드(`mission6-slow-guide`)가 병합되면 6 은 그 노드가 맡습니다 (`slow_missions` 에서 뺌).

설정: [`config/slow_zone.yaml`](config/slow_zone.yaml) (`slow_missions`, `slow_topic`).
검증: `colcon test --packages-select ar_slow_zone` (`test_slow_zone`: 서행 미션·주행 중만, 벗어날 때 false 한 번, 빈 목록).
