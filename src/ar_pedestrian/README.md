# ar_pedestrian

미션 3 보행자 표지판 정지 노드입니다. 규정: 횡단보도 정지선 기준 **앞바퀴 ±5 cm 완전정지**, 완전정지 뒤 **3초 이상 대기**, **15초 안에 출발**.

모드는 `LANE_MISSION_SPEED`입니다. 조향은 차선 노드가 하고, 이 노드는 속도 상한 `/ar/speed_limit/pedestrian`만 냅니다.

## 1. 동작

```mermaid
flowchart LR
    SL["/ar/lane/sl_mask<br/>흰 가로선 (HybridNets)"] --> BEV["BevMask<br/>바닥 격자 → 가로 띠"]
    BEV --> TR["StopLineTracker<br/>odom 위치로 묶기, 짝 선 확인"]
    ODOM["/odom"] --> TR
    TR --> PM["PedestrianMission<br/>감속 → 정지 → 3.5 s → 출발"]
    MS["/ar/mission_state"] --> PM
    PM -- "/ar/speed_limit/pedestrian" --> SW["ar_cmd_switch"]
    PM -- "/ar/mission/pedestrian/done" --> MM["ar_mission_manager"]
```

1. **미리 추적**: M3가 *다음 미션*일 때부터 흰 가로선을 추적합니다 (명령은 내지 않음).
2. **정지선 확정**: 흰 가로선 마스크는 정지선과 횡단보도 맞은편 선만 칠하고 줄무늬는 칠하지 않습니다. 그래서 **0.45~0.70 m 뒤에 짝 선이 있는 가장 가까운 선**을 정지선으로 봅니다 ([`ar_ground_vision`](../ar_ground_vision) 설명).
   - 맞은편 선은 정지선이 화면 아래로 사라질 즈음(앞바퀴가 정지선 약 0.35 m 앞) 보여서, 그때 확정됩니다.
   - 짝을 못 보면 순서표 사전값(`stop_line_s`, MissionState.s 기준)과 `prior_gate` 안일 때만 인정합니다.
3. **감속**: 상한 = `clamp(√(v_creep² + 2·a_dec·(남은 거리 − stop_lead)), v_creep, v_search)`.
   - 확정 전에는 `v_creep` 아래로 내리지 않습니다. 확정 안 된 홑선(M1 시작선 등)은 기어서 지나갑니다.
   - 카메라는 앞바퀴 약 0.4 m 앞까지만 보므로, 마지막은 odom 으로 남은 거리를 셉니다.
4. **정지**: 남은 거리 ≤ `stop_lead` 이면 상한 0. `|odom 속도| < stop_v_eps` 가 `stop_hold`(0.3 s) 이어지면 완전정지.
5. **대기·출발**: `wait_time`(3.5 s) 뒤 상한을 `v_go`로 풀고 `done`을 한 번 보냅니다.
6. **포기**: 진입 뒤 `give_up_dist`(3 m)를 가도 정지선을 확정 못 하면 `done` (다음 미션을 살림).

정지 위치: 앞바퀴 축(접지점)이 정지선 가까운 가장자리보다 `stop_offset`(0.02 m) 차 쪽. 판정 기준점(바퀴 앞끝/접지점)이 모호해 바퀴 반경 절반쯤으로 두었습니다.

## 2. 입출력

| 구독 | 타입 | 설명 |
|---|---|---|
| `/ar/mission_state` | `ar_msgs/MissionState` | 내 미션 / 다음 미션, 주행 중, `s` (사전값) |
| `/ar/lane/sl_mask` | `sensor_msgs/Image` mono8 | 흰 가로선 마스크 (`ar_lane_perception`, 엔진에 `sl_prob` 출력 필요) |
| `/odom` | `nav_msgs/Odometry` | 위치 변화 누적 = 경로 길이, 속도 (완전정지 판정) |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 내부값 (`camera_intrinsics_source: topic`) |

| 발행 | 타입 | 설명 |
|---|---|---|
| `/ar/speed_limit/pedestrian` | `std_msgs/Float32` | 내 미션이고 주행 중일 때 20 Hz. odom 이 끊기면 0 |
| `/ar/mission/pedestrian/done` | `std_msgs/Bool` | 출발(또는 포기) 때 true 한 번 |
| `~/debug` | `std_msgs/String` | `단계 limit s target conf remain lines` + 선마다 `뒷축→선 거리/본 횟수` |

설정은 [`config/pedestrian.yaml`](config/pedestrian.yaml)에 설명과 함께 있습니다. 카메라 값은 `ar_parking/config/parking.yaml` 과 같게 둡니다.

## 3. 순서표 (`ar_bringup/config/missions.yaml`)

M3 는 정지선(실측 s 10.93, 도면 11.28)의 약 1 m 앞인 **s 9.95 에 거리로 진입**합니다 (순서표 s 는 실차 odom 기준, 2026-11-15).
지그재그 끝에는 흰 선이 없어 예전 설정(s_start 11.18 + force 0.8)으로는 정지선 0.7 m 뒤에 진입했습니다.
M6 는 길이를 1.0 으로 줄이고 바로 진입(force 0)하게 했습니다. 남은 지그재그 0.7 m 는 M3 가 같은 서행(0.2 m/s)으로 이어 갑니다.

## 4. 실차 시험

[`ar_bringup` README 0절(실차 준비)](../ar_bringup/README.md)대로 `ROS_LOCALHOST_ONLY=1`·카메라 노출·카메라·구동부를 켜고,
인지(`ar_lane_perception`, sl 출력 엔진)를 켠 뒤:

```bash
ros2 launch ar_pedestrian lane_ped_test.launch.py ped_dist:=1.0 v_max:=0.4
pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 출발
pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 정지
pkill -HUP  -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 지금 M3 진입
ros2 topic echo /pedestrian/debug
```

- 인지 기본 모델은 `hybridnets_mt_v3real` 입니다. 로봇 엔진이 `sl_prob` 출력을 포함해 export 되어 있어야 합니다
  (`ar_lane_perception` 시작 로그 "흰 가로선 출력 있음"). 없으면 정지선을 확정하지 못하고 `give_up_dist` 뒤 포기합니다.

- 정지선 1 m 이상 앞에서 M3 로 넘어가게 `ped_dist` 를 둡니다 (또는 -HUP 으로 수동 진입).
- 로그 `정지 명령: 남은 …`, `완전정지: …`, `출발: …` 을 확인하고, **줄자로 앞바퀴 ↔ 정지선 거리**를 잽니다.
  - 매번 지나치면 `stop_lead` 를 그만큼 늘리고, 매번 덜 가면 줄입니다.
  - 주최 측 판정 기준점을 알면 `stop_offset` 을 맞춥니다.
- 정지 지연 `tau_v` 0.14 s 는 11/13 `ar_motion_calib` 실측(정지거리÷속도, 0.1 m/s 3번 0.140 s)입니다.
- odom 배율은 바닥마다 다릅니다 (11/13 타일: 실제가 odom 보다 1.5 % 김, 11/10 매트: 약 1 % 짧음). 대회 매트에서
  `ros2 launch ar_motion_calib motion_calib.launch.py test:=straight speed:=0.2 distance:=1.25` + 줄자로 재서 `odom_scale` 에 넣습니다.

## 5. bag 재생

마스크가 녹화된 bag (`/ar/lane/sl_mask`, `/odom`, `/camera/color/camera_info`):

```bash
ros2 run ar_pedestrian replay_stopline_bag.py <bag>                # 사건(E)과 선 묶음(C)
ros2 run ar_pedestrian replay_stopline_bag.py <bag> --frames       # 프레임마다
```

마스크가 없는 bag 은 오프라인 추론 결과를 `--sl-npy` 로 줍니다 (영상 순서와 같은 (N,H,W) uint8).
차가 서지 않은 bag 은 열린 루프라, 어느 선을 언제 정지선으로 확정했는지와 그때 남은 거리를 봅니다.

## 6. 검증

```bash
colcon test --packages-select ar_ground_vision ar_pedestrian && colcon test-result --verbose
```

- `test_pedestrian_mission`: 차 시뮬(속도 1차 지연, 영상 지연·잡음, 맞은편 선은 1.15 m 안에서만 보임)에서 앞바퀴 ±2 cm 정지, 3.5 s 뒤 done 한 번,
  M1 시작선 통과, 짝 없을 때 사전값 정지·포기, 맞은편 선만 보일 때 정지 안 함, 다음 미션일 때 미리 추적.
  실제 지연이 `tau_v`(0.14 s)와 달라도(0.10~0.30 s) ±2 cm 안.
- bag 재생 (11/09 한 바퀴 bag 3개, v3 마스크 오프라인 추론, 1.1 m/s 로 서지 않고 지나감 = 열린 루프):
  M3·M1 6번 모두 정지선을 확정했고 (M1 시작선·맞은편 선은 안 고름), 확정 위치는 가까운 측정 평균과 +0.5~+1.3 cm.
  main 기본 모델 `hybridnets_mt_v3real` 마스크로 같은 bag 을 다시 돌려도 6번 모두 짝 선으로 확정했고,
  확정 위치는 v3 와 1.4 cm 안 (확정 때 남은 거리 0.122~0.152 m).
  실제 정지 정확도와 정지선 절대 위치(pitch 6.5° 의존)는 실차에서 줄자로 확인해야 합니다.
