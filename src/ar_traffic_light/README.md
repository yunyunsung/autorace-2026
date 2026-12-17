# ar_traffic_light

미션 1 신호등 판정 노드입니다. 규정: 3색 신호를 인식해 **정지선 ±5 cm 완전정지**, **녹색 후 15초 안에 출발**. 신호등 옆에는 방해 광고 모니터가 늘 켜져 있습니다.

이 노드는 **판정만** 하고 GO 여부를 `~/go`(`/traffic_light/go`)와 `~/debug`로 냅니다.
정지선 정지와 속도 상한 `/ar/speed_limit/traffic_light`, `done`은 [`ar_pedestrian`](../ar_pedestrian)의 정지선 노드를 M1 설정으로 하나 더 띄워서 맡깁니다.
그 노드는 정지선에 완전히 선 뒤 `~/go`가 true일 때 출발합니다 (주행 시험은 4.1절).

## 1. 동작

```mermaid
flowchart LR
    DET["/ar/perception/detections<br/>몸체·불빛 검출 (HybridNets)"] --> F["한 프레임<br/>몸체 고르기 → 안의 불빛 색"]
    F --> W["최근 0.5 s 창<br/>초록 70 % → GO<br/>빨강+노랑 70 % → 해제"]
    MS["/ar/mission_state"] -- "M1·주행 중일 때만<br/>바뀌면 초기화" --> W
    W --> DBG["~/debug"]
```

1. **한 프레임** (`judge_frame`)
   - 신호등 몸체(점수 0.3 이상)를 고릅니다. 직전에 고른 몸체와 겹치는 것을 먼저 고르고, 없으면 점수가 가장 높은 것을 고릅니다.
   - 그 박스 안에 중심이 있는 불빛(점수 0.3 이상)만 인정합니다. 모니터 화면의 원처럼 몸체 밖에 있는 불빛은 세지 않습니다.
   - 인정한 불빛 중 점수가 가장 높은 것의 색이 그 프레임의 색입니다. 몸체나 불빛이 없으면 모름입니다.
2. **여러 프레임** (`TrafficLightJudge`): 창은 검출 `header.stamp` 기준 최근 0.5 s이고, 분모는 몸체를 못 본 프레임까지 포함한 창 안의 모든 프레임입니다.
   - 초록이 70 % 이상이면 **GO**입니다.
   - 빨강·노랑이 창 안에 3장 이상이고, **색이 보인 프레임 중** 빨강+노랑이 70 % 이상이면 **GO 해제**입니다. 다가가는 중에 초록이 빨강으로 바뀔 때를 위한 것이고, 실물 빨강이 주황빛이라 둘을 합쳐서 셉니다.
     몸체를 못 본 프레임은 빼고 셉니다. 가까이서 신호등이 화면 끝에 반쯤 걸려도 빨강을 놓치지 않게 하려는 것입니다 (해제는 계속 서 있는 쪽이라 확정보다 쉽게).
   - 그 밖에는 직전 상태를 유지합니다. 출발한 뒤 신호등이 화면에서 사라져도 GO는 풀리지 않습니다.
   - 창 안 프레임이 8장보다 적으면(인지가 밀림) GO 확정을 하지 않습니다.
   - 검출이 0.5 s 넘게 오지 않으면 창을 비웁니다. 색은 모름이 되고 GO는 그대로입니다.
3. **초기화**: 판정은 `mission_id == 1`이고 `RUN_DRIVING`일 때만 합니다. 이 조건이 바뀔 때마다(M1 진입, 재출발 대기, M1 이탈) GO, 창, 고른 몸체, 타이머를 모두 처음부터 시작합니다. 재출발 뒤 앞선 시도의 GO가 남지 않게 하려는 것입니다.
4. **비상 출발** (구현만 했고, 기본값은 꺼짐): 0이면 끕니다. 시간은 M1 진입 뒤 첫 검출부터 셉니다.
   - `blind_timeout`: 몸체를 한 번도 못 보고 이 시간이 지나면 GO입니다. 원래 값은 10 s입니다.
   - `cap_timeout`: 몸체는 봤는데 GO가 아닌 채 이 시간이 지나면 GO입니다. 원래 값은 30 s입니다. 빨강이 계속 보여 무한히 기다리는 것을 막으려는 것이므로, 이 GO는 빨강으로 해제하지 않습니다.

**정지선과 붙인 동작** (`lane_tl_test.launch.py`)
- GO여도 정지선에서 완전히 선 뒤에 출발합니다. 정지하지 않으면 실패입니다.
- 출발한 뒤에는 GO 해제를 무시합니다. 횡단보도 위에서 서지 않게 하려는 것입니다.
- 검출이 0.5 s 넘게 끊기면 `~/go`를 false로 냅니다. 그사이 빨강으로 바뀌었을 수 있기 때문입니다. `~/go` 자체가 0.5 s 넘게 끊겨도 정지선 노드는 허가가 없는 것으로 보고 계속 서 있습니다.
- 정지선을 확정하지 못하고 진입 뒤 3 m(`give_up_dist`)를 가면, M3처럼 포기하고 지나가지 않고 **그 자리에 서서** GO를 기다립니다.
- 남은 일: 비상 출발 타이머는 아직 M1 진입 뒤 첫 검출부터 셉니다 (정지 완료 시각부터 세도록 바꿔야 함. 기본값은 꺼짐).

## 2. 입출력

| 구독 | 타입 | 설명 |
|---|---|---|
| `/ar/perception/detections` (`det_topic`) | `ar_msgs/DetectionArray` | 매 프레임 검출. 클래스 `TRAFFIC_LIGHT`(몸체), `LIGHT_RED`·`LIGHT_YELLOW`·`LIGHT_GREEN`(불빛)만 씀 |
| `/ar/mission_state` | `ar_msgs/MissionState` | 내 미션인지, 주행 중인지 |

| 발행 | 타입 | 설명 |
|---|---|---|
| `~/go` (`/traffic_light/go`) | `std_msgs/Bool` | 20 Hz. M1·주행 중이고 GO 일 때 true. 정지선 노드의 출발 허가 |
| `~/debug` (`/traffic_light/debug`) | `std_msgs/String` | 20 Hz. 아래 형식 |

```
active=1 color=GREEN go=1 reason=green n=13 green=0.85 stop=0.00 frame=GREEN body=0.91 lamp=0.68 seen=1 t=3.2 input=ok
```

| 키 | 뜻 |
|---|---|
| `active` | 판정 중 (M1, 주행 중) |
| `color` | 창으로 확정한 색 `RED`·`YELLOW`·`GREEN`·`UNKNOWN` |
| `go`, `reason` | GO 여부와 이유 `green`·`blind`·`cap`·`-` |
| `n`, `green`, `stop` | 창 안 프레임 수, 초록 비율(전체 프레임 중), 빨강+노랑 비율(색이 보인 프레임 중) |
| `frame`, `body`, `lamp` | 마지막 프레임의 색, 고른 몸체 점수, 불빛 점수 |
| `seen`, `t` | 초기화 뒤 몸체를 본 적 있나, 첫 검출부터 지난 시간 [s] |
| `input` | 검출 입력 `ok`·`lost`(끊김)·`none`(받은 적 없음) |

GO가 나거나 풀릴 때 로그를 한 줄씩 남깁니다. 예: `GO (green): 초록 85% / 13장, t=3.2 s`

## 3. 파라미터

모든 값은 [`config/traffic_light.yaml`](config/traffic_light.yaml)에서 읽습니다. 코드에는 기본값이 없어서, 빠지면 노드가 시작하지 않습니다. 값이 틀려도 시작하지 않습니다.

| 이름 | 값 | 설명 |
|---|---|---|
| `mission_id` | `1` | 내 미션 번호 |
| `det_topic` | `/ar/perception/detections` | 검출 입력 |
| `body_score` | `0.3` | 신호등 몸체 점수 하한 (이상이면 인정) |
| `lamp_score` | `0.3` | 불빛 점수 하한 |
| `window` | `0.5` | 확정 창 [s] |
| `go_ratio` | `0.7` | 초록 비율이 이 이상이면 GO |
| `stop_ratio` | `0.7` | 색이 보인 프레임 중 빨강+노랑 비율이 이 이상이면 GO 해제 |
| `release_frames` | `3` | GO 해제에 필요한 창 안 빨강+노랑 최소 장수 |
| `min_frames` | `8` | 창 안 프레임이 이보다 적으면 GO 확정 안 함 |
| `input_timeout` | `0.5` | 검출이 이만큼 안 오면 색 모름 [s] |
| `blind_timeout` | `0.0` | 못 본 채 이만큼 지나면 GO [s]. 0 = 끔 (원래 값 10) |
| `cap_timeout` | `0.0` | 봤는데 GO 아닌 채 이만큼 지나면 GO [s]. 0 = 끔 (원래 값 30) |

문턱 0.3, 창 0.5 s, 비율 70 %, 최소 8장은 정해 둔 시작값입니다. 실물 시험에서 다시 맞춥니다.

## 4. 실물 시험

카메라와 인지(`ar_lane_perception`, 검출 출력이 있는 엔진)를 켠 뒤 실행합니다. 스위치를 띄우지 않으므로 차는 움직이지 않습니다.

```bash
ros2 launch ar_traffic_light traffic_light_test.launch.py    # 노드 + 가짜 미션 상태 '주행 중, 미션 1'
ros2 topic echo /traffic_light/debug
ros2 bag record /ar/perception/detections /traffic_light/debug   # 나중에 문턱·창을 맞출 때 쓴다
```

1. 신호등을 **실제 정지 위치에서 본 거리와 각도**에 둡니다. 11/13 시험은 1.2 m였습니다.
2. 초록 → `go=1`, 빨강 → `go=0`, 다시 초록 → `go=1` 순서로 바뀌는지 봅니다. 노랑도 `go=0`이어야 합니다.
3. 방해 영상(초록 화면, 신호등 영상)을 신호등 **뒤와 옆**에 두고 오발진(`go=1`)이 나지 않는지 봅니다.
4. 초기화를 확인합니다. `go=1`인 상태에서 대기로 바꿨다가 다시 주행으로 돌리면 `go=0`, `n=0`부터 시작해야 합니다.
   ```bash
   pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   # 대기
   pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   # 주행
   ```
5. 비상 출발은 `blind_timeout:=10.0 cap_timeout:=30.0`을 붙여 시험합니다.

미션 매니저와 같이 띄울 때는 `fake_state:=false`를 붙입니다.

### 4.1 주행 시험 (차선 주행 → 정지선 정지 → 초록에 출발)

[`ar_bringup` README 0절(실차 준비)](../ar_bringup/README.md)대로 카메라·구동부를 켜고 인지(sl·검출 출력 엔진)를 켠 뒤:

```bash
ros2 launch ar_traffic_light lane_tl_test.launch.py tl_dist:=1.0 v_max:=0.4
pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 출발
pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 정지
pkill -HUP  -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 지금 M1 진입
ros2 topic echo /traffic_light/debug        # 신호등 판정
ros2 topic echo /traffic_light_stop/debug   # 정지선·속도 상한 (끝에 go=0/1)
```

- 정지선 1 m 이상 앞에서 M1 로 넘어가게 `tl_dist`를 둡니다.
- 빨강에서 정지선에 서 있다가 초록으로 바꾸면 출발하는지, 처음부터 초록이어도 한 번 섰다 가는지 봅니다.
- 정지 위치는 M3 와 같은 값(`ar_pedestrian/config/pedestrian.yaml`)을 씁니다. M1 에서만 바꿀 값은 [`config/traffic_light_stop.yaml`](config/traffic_light_stop.yaml)에 있습니다 (전체 실행·시험 launch 공용).

## 5. 검증

```bash
colcon test --packages-select ar_traffic_light && colcon test-result --verbose
```

`test_traffic_light_judge` (28개)가 확인하는 것:
- **한 프레임**: 몸체 밖 불빛 무시, 문턱 0.3 이상 인정, 점수 높은 불빛, 직전 몸체 우선.
- **여러 프레임**: 초록 확정 → GO, 프레임 부족이면 GO 없음, 못 본 프레임도 분모에 포함, 빨강 → 해제 → 초록 → 다시 GO, 빨강·노랑 합산 해제, 신호등이 사라져도 GO 유지.
- **초기화**: 리셋하면 전부 처음부터.
- **비상 출발**: blind·cap 동작, 0이면 꺼짐, cap GO는 해제 안 됨.
- **입력·파라미터**: 검출 끊김 → 창 비움, 시각 역행 → 창 비움, 잘못된 파라미터 거부.
