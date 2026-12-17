# ar_start_line

흰 시작선 알림 노드입니다. 차가 흰 가로선(미션 시작선 등)을 지나는 순간 `/ar/perception/start_line` 을 한 번 냅니다.
미션 매니저는 이 알림이 **다음 미션 `s_start` 의 거리 창 안**이면 그 미션에 들어가고 진행 거리 s 를 도면 값으로 다시 맞춥니다.
창 밖이면(횡단보도 선, 주행 중 다른 흰 선) 무시하므로, 이 노드는 미션을 가리지 않고 흰 가로선이면 모두 알립니다.

## 1. 동작

```mermaid
flowchart LR
    SL["/ar/lane/sl_mask<br/>흰 가로선 (HybridNets)"] --> BEV["BevMask<br/>바닥 격자 → 가로 띠"]
    BEV --> TR["StopLineTracker<br/>odom 위 선 위치로 묶기"]
    ODOM["/odom"] --> TR
    TR --> D["앞바퀴(뒷축 + ref_x)가<br/>선 위치에 닿음"]
    D -- "true 한 번" --> MM["/ar/perception/start_line<br/>→ ar_mission_manager"]
```

1. 흰 가로선 마스크를 바닥 격자로 펴서 차 앞을 가로지르는 띠를 찾습니다 (`ar_ground_vision::BevMask`, M3 정지선과 같은 방식).
2. 띠를 **영상 시각의 odom 경로 길이 + 뒷축→띠 거리**로 선 위치에 묶습니다 (`ar_ground_vision::StopLineTracker`). 3번 이상 본 선만 씁니다.
3. 카메라는 뒷축 앞 약 0.58 m 부터 보므로 선은 앞바퀴에 닿기 전 화면 아래로 사라집니다. 그 뒤는 odom 으로 세어 **앞바퀴가 선 위치에 닿는 순간** 알립니다.
4. 같은 선은 한 번만 알립니다. 주행이 (다시) 시작되면(`RUN_DRIVING` 진입) 모은 선과 알림 기록을 버립니다.

기준점이 앞바퀴(`ref_x` 0.20)인 이유: `missions.yaml` 의 s 가 "앞바퀴를 체커기 선에 놓고 출발" 기준이라, 알림 순간 s 를 `s_start` 로 맞추려면 같은 점이어야 합니다.

## 2. 입출력

| 구독 | 타입 | 설명 |
|---|---|---|
| `/ar/lane/sl_mask` (`sl_mask_topic`) | `sensor_msgs/Image` mono8 | 흰 가로선 마스크 (`ar_lane_perception`, 엔진에 `sl_prob` 출력 필요) |
| `/odom` (`odom_topic`) | `nav_msgs/Odometry` | 위치 변화 누적 = 경로 길이 |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 내부값 (`camera_intrinsics_source: topic`) |
| `/ar/mission_state` | `ar_msgs/MissionState` | `RUN_DRIVING` 일 때만 모으고 알림 |

| 발행 | 타입 | 설명 |
|---|---|---|
| `/ar/perception/start_line` (`output_topic`) | `std_msgs/Bool` | 앞바퀴가 흰 선에 닿을 때 true 한 번 |
| `~/debug` | `std_msgs/String` | 5 Hz. `s=<odom 경로 길이> lines=<선 수>` + 선마다 `뒷축→선 거리/본 횟수` |

알릴 때 로그: `[start_line] 흰 선 통과: pos=… (본 횟수 …, 알림 지연 … m), s_odom=…`

## 3. 파라미터

[`config/start_line.yaml`](config/start_line.yaml). 바닥 격자·띠·카메라 값은 `ar_pedestrian/config/pedestrian.yaml` 과 같게 둡니다.

| 이름 | 값 | 설명 |
|---|---|---|
| `ref_x` | `0.20` | 뒷축 → 알림 기준점 [m] (앞바퀴) |
| `odom_scale` | `1.0` | 실제 거리 / odom 거리 |
| `min_hits` | `3` | 이만큼 본 선만 알림 |
| `assoc_gate` | `0.15` | 같은 선으로 묶는 간격, 다시 알리지 않는 간격 [m] |
| `meas_x_max`, `pos_x_max`, `forget_behind` | `1.10`, `0.85`, `1.0` | 선 묶기 (`ar_ground_vision` 설명) |

## 4. 실행

전체 실행(`ar_bringup autorace.launch.py`)이 띄웁니다. 단독으로:

```bash
ros2 run ar_start_line start_line_node --ros-args \
  --params-file $(ros2 pkg prefix ar_start_line)/share/ar_start_line/config/start_line.yaml
ros2 topic echo /start_line/debug
ros2 topic echo /ar/perception/start_line
```

## 5. 검증

```bash
colcon test --packages-select ar_start_line && colcon test-result --verbose
```

`test_start_line_detector`: 직선 주행 시뮬(odom 50 Hz, 영상 17 Hz·60 ms 지연, 보이는 바닥 0.60~1.10 m, 띠 잡음 ±5 mm)에서
선마다 한 번·앞바퀴가 닿을 때 1 cm 안 알림 (0.3·0.8 m/s), 한 프레임 가짜 띠 무시, 정지 중 무시, 재출발 시 기록 지움.
**실차·bag 확인은 아직 안 함.**
