# ar_parking

미션 4 **T자 주차** 노드입니다. 주차 구역 시작선에서 위치를 잡고, 칸의 흰 선을 보며 위치를 계속 고치면서, 계획 경로(왼쪽으로 붙기 → 우회전 → 칸 안 직진)를 따라 **1행 2열**에 앞으로 들어갑니다.

- 근거: [`docs/parking/T자주차_설계자료.md`](../../docs/parking/T자주차_설계자료.md), [`docs/parking/구간초기화_방법론.md`](../../docs/parking/구간초기화_방법론.md)
- **칸 선·시작선은 HybridNets 마스크로 봅니다 (`tape_source: "mask"`, 사용자 결정 2026-11-12).** `ar_lane_perception` 이 내는 차선(`/ar/lane/ll_mask`)·흰 가로선(`/ar/lane/sl_mask`) 마스크를 테이프로 씁니다. 대회장 조명이 바뀌어도, 어두운 장애물이 화면을 채워도 매트를 테이프로 잘못 잡지 않습니다(2절).
- 최대 조향으로 정해진 동작만 하지 않습니다. **칸을 보고 조향을 더 주거나 덜 줍니다.** 그래서 회전반경이 몇 cm 틀려도 칸 안에 들어갑니다(아래 5절). 라이다로 앞이 막히면 멈춥니다(3절).
- `ar_mission_template` 규칙을 따릅니다. 미션 4이고 주행 중일 때만 `/ar/cmd/parking`을 내고, 끝나면 `/ar/mission/parking/done`을 한 번 보냅니다.

---

## 1. 동작 순서

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> watch: 다음 미션 = 4
    watch --> approach: 미션 4 주행 시작
    approach --> track: 시작선(0.62~0.95 m) 또는 칸 선으로 위치 확정
    approach --> fail: search_dist(1.2 m) 안에 기준 없음
    track --> stopping: 경로 끝 (차체 중심 = 칸 중심)
    track --> fail: 경로에서 15 cm 넘게 벗어남 / 시간 초과
    track --> fail: 라이다 앞 막힘 (목표에서 15 cm 밖)
    track --> stopping: 라이다 앞 막힘 (목표 15 cm 안 → 그 자리 주차)
    stopping --> done: 0.3초 정지 → done 1회
```

| 단계 | 명령 |
|---|---|
| `approach` | `v_approach` 직진, 진입 순간 방향 유지 (자이로) |
| `track` | 경로 추종. 회랑은 `v_corridor`(0.35)로 빠르게, **회전 시작 전 `v_track`(0.20)까지 미리 감속**, 마지막 12 cm는 `v_final`(0.1) |
| `stopping` / `done` / `fail` | 정지 |

`fail`이면 정지한 채 기다립니다. 미션 매니저 시간 초과 → 재출발 규칙으로 넘어갑니다.

**구간별 속도(시간 단축):** 위치 확정 뒤 회전 전 직진은 `v_corridor`로 올리되, 회전 반경·조향 지연이 `v_track`(0.2 m/s)에서만 실측됐으므로 회전 구간은 `v_track`을 넘기지 않습니다. 경로 진행 거리 `s`에 따라
`v(s) = min(v_corridor, sqrt(v_track² + 2·a_dec·max(0, s_slow − s)))`, `s_slow = s_turn_start − turn_slow_margin`로 미리 감속합니다. `v_corridor = v_track`이면 기존 동작과 같습니다. (시뮬: 활성화~완료 13.8 s → 10.5 s, 회전 시작 속도는 tau_v 0.3 s 지연에도 ≤ 0.212 m/s)

---

## 1-1. 빈 칸 찾기 (`auto_col`, 2026-11-17)

규정 변경으로 빈 칸이 1행 2열로 고정되지 않는다. `auto_col: true` 면 라이다로 1행의 빈 열을 정한 뒤 그 열로 같은 동작(왼쪽 붙기 → 우회전 → 칸 안 직진)을 한다. 설계: [`docs/superpowers/specs/2026-11-17-parking-free-cell-design.md`](../../docs/superpowers/specs/2026-11-17-parking-free-cell-design.md). **문턱값은 모두 초안이고 실차 bag 으로 보정해야 한다. 지금 검증은 시뮬레이션뿐이다.**

1. 켜질 때부터 원본 `/scan` 을 모아 둔다. 시작선으로 위치가 확정되면(다시 확정되면 처음부터 다시) 스캔을 주차 좌표로 옮겨 칸마다 판정한다.
2. 칸 판정 (`CellOccupancy`): 칸 세로선에서 `cell_inset` 줄인 영역에 3점 이상 덩어리가 찍힌 스캔 비율로 **막힘**, 비율이 낮고 빔이 칸을 지나갔으면(뒤에서 돌아왔든 안 돌아왔든) **빔**, 나머지는 **애매**.
3. 열이 정해질 때까지 `v_approach` 로 회랑 중앙선을 따라간다 (`v_corridor` 가속 없음).
4. 결정 (`column_choice.hpp`): 앞 열이 다 막힘이고 그 열이 빔이면 바로 정한다(막힌 칸이 하나는 확인돼야 함). 그 전에 기한(회전 시작 − 조향 지연)이 오면 빔 → 진입, 막힘 → 지나감, 애매 → 다음 열보다 덜 막혀 보일 때만 진입. 3열은 막힘이 아니면 진입, 막힘이면 정지(`fail`).
5. 정한 열로 지도·경로를 다시 만든다. 1열은 회전이 시작선 바로 뒤라 왼쪽 붙기를 시작선 앞에서 시작하고, 붙을 거리가 없으면 붙지 않는다. 옆 칸 LIMO 와의 여유가 `goal_shift_clear_ok` 보다 작으면 칸 안 목표를 반대쪽으로 옮긴다 (`goal_shift.hpp`).
6. 스캔이 한 장도 없거나 끊기면 `default_col` 로 간다.

로그 `[parking] column N chosen (이유) at x=… | hit ratio a/b/c seen a/b/c | lane shift … goal shift …` 가 튜닝 근거다.

| 시험 (`ParkingAutoCol.*`) | 결과 |
|---|---|
| 1·2·3열이 각각 빈 배치 | 그 열에 주차, 모서리 여유 11.7~12.6 cm |
| 2행에 LIMO 없음 | 같은 열 선택 |
| 모델 오차 (축거·odom·자이로·시작 자세) | 세 열 모두 칸 안 |
| 2열 빈 배치 | 열 고정 방식과 같은 자리 (2 cm 안) |
| 스캔 없음 | `default_col` |
| 세 칸 모두 막힘 | 꺾지 않고 정지 |

아직 없는 것: bag 재생 도구(`parking_replay`)가 `/scan` 을 읽지 않는다. bag 으로 문턱을 보정하려면 이 도구부터 넓혀야 한다.

---

## 2. 위치 추정 (어떻게 내 위치를 아나)

좌표계 P: 원점은 **주차 구역 시작선 × 회랑 중심**, x는 동쪽(진행 방향), y는 북쪽(왼쪽)입니다. 칸 중심은 (1.25, −0.575)이고, 차는 뒷축 중앙 기준입니다.

| 층 | 무엇으로 | 무엇을 아나 | 주기 |
|---|---|---|---|
| ① 바탕 | 바퀴 속도 `/odom twist.linear.x` + 자이로 `/imu` z (바이어스 보정) | 직전 위치에서 얼마나 움직였나. `/odom`의 pose·방향은 안 씀(방향 4.5% 과대, vy 문제) | odom 50 Hz |
| ② 초기화 | 카메라 BEV에서 **주차 구역 시작선** (차 앞 0.62~0.95 m) | 앞뒤 위치(선까지 거리), 방향(선 기울기), **옆 위치(양쪽 노란 차선, 최근 0.5초 중앙값)** | 한 번 |
| ③ 계속 보정 | **테이프 점**(HybridNets 마스크, 아래) ↔ 도면 선(시작선, 칸 위쪽 선, 칸 세로선, 1·2행 사이 선, **북쪽 노란 회랑선, 주황 테두리**) 점-선 정합 | **보이는 방향만** 고침. 칸 위쪽 선·노란 회랑선 → 옆 위치·방향, 세로선·시작선 → 앞뒤 위치. 한 번에 최대 3 cm·2°, 50%만 반영 | 영상 15 Hz |

- **"왼쪽에 붙어 있다"는 어떻게 아나:** 경로가 y = +6 cm를 지나고, 제어기는 추정 위치와 경로의 차이를 줄입니다. 옆 위치는 시작선에서 노란 차선으로 한 번 재고, 그 뒤로는 오른쪽 **칸 위쪽 흰 선**(도면상 회랑 중심에서 27 cm 남쪽)까지 거리로 매 프레임 다시 잽니다.
- **영상 시각 보정:** 영상은 찍힌 시각의 자세로 맞춘 뒤 지금 자세로 옮깁니다(odom 기록 3초 보관). 영상 지연이 위치 오차로 바뀌지 않습니다.
- **칸 선·시작선 검출: HybridNets 마스크 (`tape_source: "mask"`, 기본).** BEV 칸을 `ar_lane_perception` 마스크(640x360, 영상과 같은 header 시각)로 옮겨 **차선(`ll_mask`) 또는 흰 가로선(`sl_mask`)이 켜진 칸을 테이프**로 봅니다. 그 뒤(시작선 띠 판정·옆 위치·정합 점)는 아래 밝기 방식과 같습니다 (`GroundVision::process_masks`).
  - **왜:** 밝기 문턱은 행별 바닥밝기(30 분위) 기준이라, 검은 장애물(목업 LIMO·가방)이 화면을 채우면 문턱이 60~75 로 떨어져 회색 매트(밝기 85~110)를 테이프로 잡았습니다. 11/12 장애물 bag 에서 흰 점이 200 → 1000~1800 개로 늘었고, 정합이 끌려가 **실제 8 cm 더 깊이·7° 더 돌아** 주차했습니다(추정기는 정중앙이라 믿음). 같은 bag 을 마스크로 재생하면 사진 실측 대비 **1~2 cm·1°** 이고, 장애물 없는 bag 은 밝기 방식과 같은 정확도입니다(`분석/run_1112_2027/보고서.md` 6절).
  - **시작선은 흰 가로선 채널(sl)이 꼭 필요합니다.** 차선 채널만으로는 시작선을 못 잡아 위치 확정에 실패합니다. 차선 노드 엔진에 `sl_prob` 출력이 있어야 합니다(`hybridnets_mt_v2` 를 `export_trt` 로 다시 만들기, `ar_lane_perception` README). 없으면 노드가 경고하고 ll 만 씁니다.
  - ll·sl 은 header 시각이 같은 둘을 짝지어 한 번 처리합니다(`MaskPairer`). sl 이 `sl_mask_timeout`(1 s) 넘게 안 오면 ll 만으로 넘어가고, 마스크가 `mask_timeout`(1 s) 넘게 아예 안 오면 "ar_lane_perception 이 켜져 있는지" 경고합니다.
- **밝기 방식 (`tape_source: "brightness"`, 옛 방식)은 이 패키지의 고전 CV입니다.** **색이 아니라 밝기로 테이프를 가립니다**: BEV 칸마다 밝기 `L = max(R,G,B)`를 구하고, 행(거리)별 바닥 밝기 `L_floor`(낮은 백분위)의 `tape_ratio`배(또는 `tape_abs_min`) 이상이면 테이프입니다. 대회장 조명이 파랑·노랑·빨강으로 바뀌어도 바닥 대비 밝기비는 유지되므로 RGB 절대값(옛 `white_min`·노란색 식)을 쓰지 않습니다. 어느 선인지는 색이 아니라 **도면 위치**로 구분하므로, 지도에 흰 선뿐 아니라 **북쪽 노란 회랑선·주황 테두리**도 넣습니다(같은 설계자료 2절 좌표, `map_extra_lines` 파라미터). `LimoPro_FOSCAR_Vision` multitask-v2 도 흰 가로선을 박스로 잡지만, 주차에는 cm 단위 거리·기울기가 필요해 아직 쓰지 않습니다.
- **카메라 내부값은 공장값(`camera_intrinsics_source: "topic"`, camera_info)을 씁니다 (사용자 결정 2026-11-12).** 바닥 투영표를 `camera_info` 토픽의 내부값으로 만듭니다. `"yaml"`로 두면 `cam_fx/fy/cx/cy/cam_dist`(체커보드 `tools/camera_calib/result/limo.yaml`)로 만들고 `camera_info`를 무시하며, 영상 크기가 `cam_width/cam_height_px`와 다르면 오류 로그를 내고 `"topic"`으로 물러섭니다.
- **pitch 는 내부값과 한 쌍입니다 (`cam_pitch_deg_topic`/`cam_pitch_deg_yaml`, cy↔pitch 축퇴 12.9 px≈0.8°).** 노드는 source 에 맞는 쪽을 쓰고, 시작 시 '내부값 출처 + pitch' 를 로그 한 줄로 냅니다. 옛 `cam_pitch_deg`(4.4)는 제거했습니다 — **0.75 m 한 거리 바닥 스티커로만 맞춰 pitch·높이가 축퇴돼 과소였습니다**(extrinsic 보정 미실시). 실제 유효 pitch 는 작업 14(타일 격자)·작업 15(bag 시작선 원시거리+odom, 추정기 독립)가 0.5° 안에서 일치해 **공장 ≈ 6.5°, 체커보드 ≈ 5.6°** 입니다(`분석/fix_pitch_1112/보고서.md`).
- **시작선 위치 확정은 가까운 거리에서 다시 합니다 (작업 16).** pitch 오차 영향은 거리에 비례하므로(1°당 0.95 m 에서 9.5 cm, 0.62 m 에서 4.8 cm), 처음 확정 뒤 선이 `anchor_near_max`(0.72 m) 안으로 오면 그 안의 검출로 다시 확정합니다(연속 `anchor_near_consec`·odom 일치 게이트, 낮은 처리율에서도 성립하게 낮춤). 카메라가 보는 가장 가까운 바닥이 약 0.58 m 라 near 창은 ~0.60~0.72 m 입니다. 가까운 창에서 확정을 못 하면 먼 확정을 유지합니다.
- **영상 처리량 계측:** `/parking/debug`에 `vis_proc_ms`(마지막 프레임 처리 시간), `recv_hz`·`proc_hz`(최근 1 s 수신·처리 프레임 수)를 냅니다. 미션 활성 중 처리율이 `vision_min_hz`(기본 5)보다 낮으면 경고를 던집니다(작업 12: 저녁 bag은 차선 모델 부하로 ~2.5 Hz였습니다). 영상 구독 QoS는 **depth 1**(`SensorDataQoS().keep_last(1)`)이라 밀린 프레임을 쌓지 않고 가장 최근 프레임만 처리합니다.
  - **`map_extra_lines` 기본값은 `on`입니다.** 색 무관 검출로 **옆 위치(offset)가 되살아나** 11/11 bag 3개 모두에서 값이 나옵니다(이전엔 644장 모두 0이라 회랑 중앙으로 가정). 다만 bag `165100` 재생에서 옛 추정(x 1.27)과 새 추정(x 1.07)이 약 20 cm 다릅니다. **어느 추정이 맞는지는 작업 7(정지 후 차 카메라로 2행 세로선을 보고 실제 자세 실측)이 판정하며, 그 뒤 `map_extra_lines` 기본값과 `165100` 처리가 바뀔 수 있습니다.**
- **시작선 인정 조건: 앞이 비어 있는 가로선만.** 안쪽 횡단보도 뒷선(시작선 1.87 m 앞)은 바로 앞에 줄무늬가, 횡단보도 앞선은 "천천히" 글자가 있어 거릅니다 (`clear_before_max`). 11/9 bag 을 횡단보도 위에서 활성화해 재생하면 횡단보도 뒷선은 버리고 진짜 시작선에서 잡습니다. 회전 전에 도면과 30 cm 넘게 다른 곳에서 앞이 빈 가로선이 또 보이면 다시 초기화합니다 (`reanchor_tol`).
- **영상 보정 총량 상한:** 초기화 뒤 영상이 고칠 수 있는 양은 합쳐서 x·y 각 10 cm, 방향 0.1 rad (`vision_budget_*`). 도면 선 근처에 가짜 흰 점(반사, 흰 부착물)이 생겨 1·2행 사이 선으로 잘못 맞아도 끌려가는 양을 막습니다 (시뮬레이션: 상한 없으면 24 cm 더 들어가 0점, 있으면 모서리 1곳 걸침).
- **방향별 정보량 게이팅:** 영상 보정 step 을 **그 축의 정보량(MapMatcher `info`)으로 줄입니다**. `info_x ≥ vision_info_full_x`(40)면 x 보정 그대로, `≤ vision_info_zero_x`(15)면 0, 사이는 선형입니다. 회랑 후반에는 보이는 선이 거의 가로선(칸 위선·북 노란선)이라 **x(진행축) 정보량이 바닥**(info_x 5~17)인데, 프레임 가장자리의 몇 점이 x 를 서쪽으로 −10 cm 까지 과보정했습니다(분석 `corridor_x_1112`). 게이팅으로 200413 재생 최종 cx 가 −2.4 → +11.4 로 **정지 자세 직접 맞춤(+11.3)과 일치**하고 오후 bag 은 거의 불변입니다. y·yaw 는 정보량이 대개 충분해 **기본 꺼짐**(`vision_info_*_y/yaw` = 0)이며, 필요하면 문턱을 올려 켤 수 있습니다. `/parking/debug` 끝의 `gate=(x y yaw)`(0~1)로 확인합니다.
- **시작선 판정 (작업 19, 2026-11-12 현수막 트랙 실패 수정):** 가까운 가로 띠가 ① 총 길이 `start_span_min`(0.33 m) 이상, ② 차 중앙 ±`start_center_half`(0.05 m)를 지나고, ③ 중앙 띠 채움률 `start_fill_min`(0.6) 이상이면 시작선입니다. 작업 5 의 '양 끝이 각각 ±0.20 m 를 넘을 것' 조건은 차가 옆으로 4~8 cm 치우치자 띠가 −0.28~+0.20 으로 비대칭이 되어 시작선을 놓쳤고, 칸 선 대체 확정이 한 칸(0.52 m) 어긋나 0.6~0.7 m 일찍 돌았습니다. 칸 세로선·노란 옆선은 ②(중앙 미포함)로 걸러집니다. **출발은 앞범퍼를 시작선 0.8~1.0 m 앞, 회랑 가운데에 두세요** — 시작선을 못 보고 칸 선으로 확정하면 출발 위치 가정(`fallback_x`)이 틀릴 때 한 칸 어긋날 수 있습니다.
- **오검출 방지:** 미션 4가 활성화된 뒤에만 시작선을 받습니다. 실제 bag에서는 활성화 전에 신호등 횡단보도 선이 가로선으로 잡혔습니다. 시작선을 못 봤을 때만 칸 선으로 x를 ±0.25 m 범위에서 찾고, 이때 앞뒤 방향 정보가 충분해야(`x_info_min`) 합니다. **여기에 더해 시작선 재초기화와 같은 수준의 게이트를 겁니다**(작업 13): 연속 `fallback_consec`(3) 프레임의 대체 x가 서로 `fallback_agree`(5 cm) 안에서 일치하고, 프레임 사이 x 변화가 odom 전진량과 `fallback_odom_tol`(5 cm) 안에서 모순이 없어야 확정합니다. 저각·원거리 프레임의 먼 흰 표식(점이 P에 고정이라 odom과 함께 다가오지 않음)을 칸 세로선으로 오정합해 x=−0.05에 잘못 초기화하던 문제(작업 12 bag 200413, 진짜 −0.9)를 막습니다. 시작선을 진짜 놓친 경우는 칸 선이 매 프레임 odom과 같이 다가오므로 그대로 확정됩니다.

---

## 3. 라이다 앞 막힘 (안전 정지)

2행 칸과 양옆 칸에 정차 LIMO Pro가 있습니다(주최 측). 너무 깊이 들어가 부딪히면 시설물 충돌 −1점입니다.

- `/scan` → 뒷축 좌표로 옮김 (장착값은 `yunyunsung_LiDER` 브랜치 `ar_lidar`와 같음: `lidar_x` 0.198, `lidar_yaw_deg` −2.0, 카메라 BEV 정합)
- **앞범퍼 앞 10 cm × (차 폭 + 양옆 3 cm)** 상자 안에 점이 **2개 이상**이면 막힘
- 정상이면 정지했을 때 2행 2열 LIMO(칸 중앙 가정)까지 약 29 cm라 걸리지 않습니다. 걸리면 위치가 틀렸거나 LIMO가 붙어 있다는 뜻입니다
  - 남은 거리 15 cm 안이면 **그 자리에 정지, 주차 완료**(이미 칸 안)
  - 그보다 멀면 **정지, 실패** (예상 밖 물체)
- 라이다 판정이 0.5초 넘게 끊기면 무시하고 계속합니다(영상 + odom만으로 주차)
- 라이다를 깊이 기준으로 쓰지는 않습니다. LIMO가 칸 안 어디에 서 있을지 몰라서 안전장치로만 씁니다

## 4. 경로와 조향

- **경로:** 회랑 중앙 → 시작선 뒤 0.5 m 동안 **왼쪽으로 6 cm 붙기**(코사인 곡선) → 직진 → **반경 0.46 m 우회전** → 칸 안 직진 7.5 cm
  - 왼쪽에 붙으면 같은 칸에 더 큰 반경으로 들어갈 수 있습니다. 기본 조향은 24°, 최대 28.6°라 **더 꺾을 여유가 약 4.5°** 남습니다.
  - 북쪽 차선 여유 6.7 cm, 양옆 칸 선 여유 8.4 cm입니다(`ar_motion_calib` `plan_front_right`).
- **조향:** 곡률 = 경로 곡률 − `k_lat`·옆오차 − `k_head`·방향오차. 칸이 덜 돌아가 보이면 덜 꺾고, 더 돌아가 보이면 더 꺾습니다.
- **조향 지연 보상:** 0.2초 뒤의 자세를 예측해서 계산합니다. bag 측정으로 명령 → 실제 회전이 0.2초 걸립니다.

### 정지 자세 보고 (정중앙 주차 계측)

동작은 바꾸지 않고, 완료 시 칸 중앙 대비 오차를 보고합니다(`done` 이벤트·`/parking/debug`·재생 `#FINAL`). 계산은 `ParkingMap`의 순수 함수 `stop_pose_report`입니다.

| 값 | 뜻 | 부호 |
|---|---|---|
| `cx` [m] | 차체 중심의 칸 중심 대비 옆(동서) 오차 (차체 중심 x − 1.25) | + = 동쪽. 차가 남쪽을 볼 때 차의 왼쪽 |
| `dyaw` [deg] | 방향 오차 (yaw − (−90°)) | + = 반시계 |
| `dy` [m] | 깊이 오차 (뒷축 y − 목표 y) | + = 덜 들어감(북쪽) |

---

## 5. 검증

### 시뮬레이션 (`test_parking_mission`)

실제 차 모델: 조향 0.2초 지연 + 1차 응답, 영상 0.05초 지연, 흰 점 잡음·반사 점 포함.

| 상황 | 차체 모서리 최소 여유 (실제 위치) |
|---|---|
| 계획과 같은 차 | **12.2 cm** (이론 최대 13.5) |
| 실제 회전이 계획보다 큼(축거 0.23) + odom 3% 짧음 + 자이로 0.004 rad/s 틀림 + 시작 위치 3 cm·방향 2° 어긋남 | **11.2 cm** |
| 같은 조건 + odom 5% 짧음: 칸 보며 고침 / odom 만 | **11.2 cm** / 0.2 cm |
| 같은 차에서 **최대 조향으로 그냥 넣기**(칸 안 봄) | 0.7 cm (거의 걸침) |
| 시작선 검출 없이 칸 선만으로 위치 잡기 | 11.3 cm |
| **2행 LIMO Pro가 2행 바닥을 가림 + LIMO 아랫부분이 흰 점 40개로 잘못 잡힘** (+ 위 불일치 조건) | **8.7 cm** (깊이 +4.4 cm: 마지막 0.4 m 는 odom 만 → odom 배율 측정이 중요) |
| 2행 LIMO가 칸 쪽으로 붙어 있음 → 라이다가 목표 4 cm 앞에서 정지 | 9.4 cm, LIMO에 안 닿음 |
| 회랑에 예상 밖 물체 → 라이다가 6 cm 앞에서 정지·실패 | 안 부딪힘 |
| **대회 배치: 1행 1·3열 + 2행 1·2·3열 LIMO 5대가 시선을 가림** (카메라 0.19 m < LIMO 0.25 m), LIMO 차체가 앞면 너머로 흰 점으로 찍힘 (+ 불일치 조건) | **11.5 cm** — 시작선·칸 위쪽 선·목표 칸 오른쪽 세로선은 안 가려짐 |
| 위 + 가짜 흰 점이 1·2행 사이 선 바로 근처에 찍힘 (나쁜 경우) | −0.6 cm (모서리 1곳 걸침, 7점). 보정 총량 상한이 없으면 −10.7 cm (0점) |
| 횡단보도 뒷선이 먼저 보이는 이른 활성화 (시작선 2.2 m 앞) | 10.7 cm, 횡단보도 선을 시작선으로 안 잡음 |

### 실제 bag 재생 (11/9, 3번째 주행, 주차는 안 하고 회랑을 직진)

- 시작선을 0.92 m에서 잡아 초기화했습니다. 방향 −3.3°, 옆 위치 0 cm였고, 1 m 앞에서 잰 노란 차선 −6 cm는 차 방향 때문으로 설명됩니다.
- 시작선이 보이는 동안 정합 보정은 앞뒤 +1~+3 cm였고, 칸 위쪽 선을 지나는 동안 옆 보정은 프레임당 1 cm 미만이었습니다.
- 회랑 끝에서 앞범퍼 추정 위치는 끝선 약 20 cm 앞으로, 영상과 맞습니다.

---

## 6. bag 재생 (실차 시험 뒤 분석)

실차 bag 을 같은 C++ 로직·같은 `parking.yaml`·같은 영상 주기(15 Hz)로 다시 돌려, 칸 선이 언제까지 보였는지, 위치를 얼마나 고쳤는지, 최종 추정 위치를 봅니다.
ROS 를 source 하지 않아도 됩니다 (`pip install rosbags numpy pillow matplotlib`).

```bash
ros2 run ar_parking replay_parking_bag.py <bag 폴더> \
  --params $(ros2 pkg prefix ar_parking)/share/ar_parking/config/parking.yaml \
  --harness $(ros2 pkg prefix ar_parking)/lib/ar_parking/parking_replay
# /ar/cmd/parking 이 없는 bag 은 --activate <bag 시작 뒤 초> 로 활성화 시각을 줌
# 칸 선 검출은 parking.yaml tape_source 를 따름 (mask: bag 의 /ar/lane/ll_mask·sl_mask). --tape-source 로 바꿀 수 있음
# 마스크(sl)가 녹화 안 된 옛 bag: --tape-source brightness, 또는 오프라인 추론 결과를 --mask-npz <stamp·ll·sl npz>
```

결과: `<bag>_replay/summary.txt` (단계 전환, 마지막 정합 성공 시점과 그 뒤 바퀴 거리만 간 거리, 구간별 정합, 정지 자세 cx·dyaw·dy, 실차 debug 마지막 줄), `replay.csv` (영상 프레임마다), `replay.png` (주차 구역 위 추정 경로, 정합 성공 프레임 표시).

**녹화할 토픽** (재생·분석에 필요): `/odom /imu /scan /camera/color/image_raw/compressed /camera/color/camera_info /ar/lane/ll_mask /ar/lane/sl_mask /ar/mission_state /ar/cmd/parking /parking/debug /limo/ack_cmd`. `parking_test.launch.py record:=true`가 이 목록으로 `park_<날짜시각>`에 녹화합니다.

> 11/11 bag 5개는 모두 `/parking/debug`와 `/ar/cmd/parking`이 빠져 있었습니다(수동 `ros2 bag record`). `record:=true`로 띄우면 빠지지 않습니다.

## 7. 실행

```bash
# 시험 (주차만): limo_base·카메라(·라이다)·차선 노드(ar_lane_perception, sl_prob 있는 엔진)를 켠 뒤,
# 앞범퍼가 주차 구역 시작선 0.8~1.0 m 앞, 회랑 중앙에 똑바로 놓고
ros2 launch ar_parking parking_test.launch.py               # 3초 뒤 출발 (start_delay:=…), 압축 영상만 있으면 image_compressed:=true
ros2 launch ar_parking parking_test.launch.py record:=true  # 분석용으로 park_<날짜시각> 에 같이 녹화
ros2 topic echo /parking/debug     # 단계, 위치(x, y, yaw), 진행, 옆오차, 명령 | 영상 정합 | 정지 자세 (아래)

# 차선 주행 → 주차 자동 전환: 미션 매니저(주차 하나만 있는 순서표) + 스위치 + 차선 계획/추종 + 주차 + drive_signals
ros2 launch ar_parking lane_park_test.launch.py [park_dist:=6.2] [v_max:=0.6]   # 정지 상태로 대기
#   출발 뒤 park_dist [m] 를 넘으면 주차로 진입 (비우면 /ar/mission/manual_next 로만). 진입 로그의 s 가 다음 park_dist
#   출발 pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py' · 정지 -USR1 · 지금 주차로 진입 -HUP
```

- lane-control 의 `ar_cmd_switch`·차선 추종이 켜져 있으면 안 됩니다 (`/limo/ack_cmd` 를 두 노드가 냄). 차선 시험 노드를 끈 뒤 구동부·카메라만 켭니다.
- 이 브랜치의 `ar_msgs`·`ar_cmd_switch`·`ar_bringup` 은 lane-control 것과 이름이 같으므로 **별도 작업공간**에서 빌드하고, 시험 터미널에서는 그 작업공간만 source 합니다.
- 비상 정지: Ctrl+C (스위치가 정지 명령을 보내고 끝남) 또는 `ros2 topic pub --once /ar/estop std_msgs/msg/Bool "{data: true}"`

`/parking/debug` 뒤쪽 `|` 다음은 영상 정합입니다: `white` 마지막 영상의 흰 점 수, `match` 정합 성공(1/0), `n` 도면 선에 맞은 점 수,
`d` 보정량 (x, y [m], yaw [deg], 50% 만 반영 전), `info` x·y·yaw 방향 정보량 (클수록 그 방향이 잘 보임), `age` 마지막 정합 성공 뒤 [s].
그 다음 `|` 뒤는 정지 자세 보고입니다: `cx` 차체 중심 옆 오차 [m], `dyaw` 방향 오차 [deg], `dy` 깊이 오차 [m] (4절 표).
그 다음 `|` 뒤는 영상 처리량입니다: `vis_proc_ms` 마지막 프레임 처리 시간 [ms], `recv_hz`·`proc_hz` 최근 1 s 수신·처리 프레임 수. `proc_hz` 가 `vision_min_hz`(5) 보다 낮으면 자원 경합 경고를 던집니다(작업 12 저녁 bag 처럼 차선 모델이 함께 돌면 낮아짐).
그 다음 `|` 뒤 `gate=(x y yaw)` 는 마지막 영상 보정의 축별 정보량 게이트(0~1)입니다. x 가 0 에 가까우면 그 프레임은 x 정보가 약해 x 보정을 줄였다는 뜻입니다(회랑 후반 가로선만 보일 때).
`age` 가 커지면 그때부터 칸 선이 안 보여 바퀴 거리로만 가는 중입니다.

로그에 `anchor start line x=… y=… yaw=…`, 단계 전환, 끝나면 **추정 네 모서리 여유와 정지 자세(cx, dyaw, dy)**가 찍힙니다. 이 값과 줄자로 잰 실제 위치를 비교해 보내 주세요.

### `ar_motion_calib` 측정 뒤 고칠 값 (`config/parking.yaml`)

| 측정 | 고칠 파라미터 |
|---|---|
| 오른쪽 전진 원 주행 `l_eff` | `l_eff` |
| 오른쪽 전진 원 주행 `radius` (최소 반경) | `radius_plan` = 최소 반경 + 5~10 cm (0.475 − `lane_offset` 이하) |
| 정지 0.1~0.2 m/s `stop_distance` | `stop_lead` |
| 주차 회전 줄자 결과 | `latency`, `k_lat`, `k_head` 조정 |

---

## 8. 확인이 필요한 것 (실차 전에)

| 항목 | 이유 |
|---|---|
| **카메라 좌우 틀어짐(yaw)** | 선 기울기·정합 방향이 카메라 장착 각에 그대로 영향. 팀 보정은 높이·피치·전후 위치만 했음 |
| **BEV 옆방향 배율** | bag에서 BEV로 잰 차로 폭이 0.575 m (도면 0.52). 옆 위치가 약 10% 크게 나올 수 있음. 회랑 중앙에 차를 놓고 `/parking/debug`의 y 확인 |
| 대회장 조명에서 흰색 문턱 (`white_min`) | 현수막 반사·조명 차이 |
| 양옆·2행 정차 LIMO Pro | 흰 부분이 있으면 잡음 점. 정합 문턱(8 cm)으로 대부분 걸러질 것으로 봄 (시뮬레이션 40점 OK) |
| 라이다 장착값 | `ar_lidar` 정합값을 그대로 씀. 바뀌면 `lidar_*` 도 같이 고침 |
| 미션 매니저 진입 시점 | 시작선 0.95 m 앞보다 일찍 미션 4가 켜져야 시작선으로 초기화. 늦으면 칸 선으로 (±0.25 m 안) |

---

## 9. 입출력 인터페이스

### Subscribed Topics (입력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/ar/mission_state` | `ar_msgs/msg/MissionState` | 지금·다음 미션, 주행 상태 |
| `/odom` (`odom_topic`) | `nav_msgs/msg/Odometry` | `twist.twist.linear.x`, header.stamp |
| `/imu` (`imu_topic`) | `sensor_msgs/msg/Imu` | `angular_velocity.z` (정지 중 바이어스 추정) |
| `/ar/lane/ll_mask` (`ll_mask_topic`) | `sensor_msgs/msg/Image` (mono8 640x360) | `tape_source: mask`(기본). HybridNets 차선 마스크 (`ar_lane_perception`) |
| `/ar/lane/sl_mask` (`sl_mask_topic`) | `sensor_msgs/msg/Image` (mono8 640x360) | `tape_source: mask`. 흰 가로선 마스크, 시작선에 필요 |
| `/camera/color/image_raw` (`image_topic`) | `sensor_msgs/msg/Image` (rgb8/bgr8) | `tape_source: brightness` 일 때만. `image_compressed: true`면 `<image_topic>/compressed` |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | 내부 파라미터·왜곡 (처음 한 번) |
| `/scan` (`scan_topic`) | `sensor_msgs/msg/LaserScan` | 앞 막힘 판정 |

### Published Topics (출력)

| 토픽명 | 메시지 타입 | 설명 |
|---|---|---|
| `/ar/cmd/parking` | `ackermann_msgs/msg/AckermannDrive` | 미션 4 주행 중에만, 50 Hz |
| `/ar/mission/parking/done` | `std_msgs/msg/Bool` | 주차 완료, true 1회 |
| `~/debug` | `std_msgs/msg/String` | 단계, 위치, 진행, 옆오차, 명령, 영상 정합, 정지 자세(cx·dyaw·dy), **영상 처리량(`vis_proc_ms` 마지막 프레임 처리 시간, `recv_hz`·`proc_hz` 최근 1 s 수신·처리 프레임 수)**, **축별 정보량 게이트 `gate=(x y yaw)`(0~1)** |

### Parameters

전부 [`config/parking.yaml`](config/parking.yaml)에 주석과 함께 있습니다. 주요 값은 다음과 같습니다.

| 이름 | 기본값 | 설명 |
|---|---|---|
| `target_col` | `2` | 1행 몇 열 |
| `l_eff`, `steer_max` | `0.206`, `0.50` | 조향 = atan(l_eff · 곡률) |
| `radius_plan`, `lane_offset`, `shift_len` | `0.46`, `0.06`, `0.50` | 경로 |
| `v_approach`, `v_track`, `v_corridor` | `0.2`, `0.2`, `0.35` | 찾기 중 / 회전·추종 / 회랑 직진 속도 |
| `a_dec`, `turn_slow_margin` | `0.4`, `0.15` | 회전 전 감속도 [m/s²] / 회전 시작 이만큼 앞에서 v_track [m] |
| `v_final`, `final_dist`, `stop_lead` | `0.1`, `0.12`, `0.03` | 끝 속도·구간·일찍 정지 |
| `k_lat`, `k_head`, `latency` | `36`, `12`, `0.2` | 경로 추종 |
| `tape_source` | `"mask"` | 칸 선 검출: `mask` = HybridNets ll·sl 마스크, `brightness` = 영상 밝기 문턱(옛) |
| `ll_mask_topic`, `sl_mask_topic`, `sl_mask_timeout`, `mask_timeout` | `/ar/lane/ll_mask`, `/ar/lane/sl_mask`, `1.0`, `1.0` | 마스크 토픽, sl 이 이만큼 [s] 안 오면 ll 만, 마스크가 이만큼 [s] 아예 안 오면 경고 |
| `use_map_match`, `vision_gain`, `vision_rate_hz` | `true`, `0.5`, `15` | 영상 보정 |
| `vision_info_full_x`, `vision_info_zero_x` | `40`, `15` | x 보정 정보량 게이트 (info_x≥full 그대로, ≤zero 0, 사이 선형, 작업 18) |
| `vision_info_full_y/_yaw`, `vision_info_zero_y/_yaw` | `0`, `0` | y·yaw 게이트 (0=꺼짐, 항상 가중 1). 필요 시 문턱 상향 |
| `vision_min_hz` | `5` | 미션 활성 중 최근 1 s 처리율이 이보다 낮으면 경고 (작업 12: 저녁 bag 은 ~2.5 Hz) |
| `camera_intrinsics_source` | `"topic"` | 카메라 내부값 출처. `"topic"`=camera_info 공장값(사용자 결정 2026-11-12 유지), `"yaml"`=체커보드 교정값. yaml 인데 영상 크기가 다르면 topic 으로 물러섬. pitch 는 `cam_pitch_deg_<source>` 로 짝 |
| `cam_fx`, `cam_fy`, `cam_cx`, `cam_cy` | `915.57`, `915.89`, `640.74`, `304.92` | 체커보드 교정 내부값 (`tools/camera_calib/result/limo.yaml`, 2026-11-05, 재투영 0.38/0.44 px) |
| `cam_width`, `cam_height_px`, `cam_dist` | `1280`, `720`, `[k1 k2 p1 p2 k3]` | 체커보드 영상 크기·왜곡. `cam_height` 는 장착 높이라 영상 세로는 `cam_height_px` |
| `tape_ratio`, `tape_abs_min`, `floor_percentile` | `1.5`, `60`, `30` | (`brightness` 일 때만) 색 무관 테이프 판정 (밝기 L≥max(abs_min, ratio·행바닥밝기)) |
| `consec_window` | `1.5` | 연속 판정(재초기화·near·칸 선 대체) 후보를 모으는 시간 [s]. 처리율이 (consec−1)/창 이상이어야 확정 (consec 3 → 1.33 Hz) |
| `reanchor_tol`, `reanchor_consec`, `reanchor_agree` | `0.30`, `3`, `0.03` | 재초기화: 도면과 이만큼 다른 가로선이 연속 프레임 일치 시 |
| `anchor_near_max`, `anchor_near_min` | `0.72`, `0.55` | 시작선이 이 창 안으로 오면 가까운 거리에서 다시 확정 (pitch 오차 지렛대 축소, 작업 16) |
| `anchor_near_consec`, `anchor_near_agree` | `2`, `0.04` | near 재확정 연속·일치 조건 (낮은 처리율서도 성립). 못 하면 먼 확정 유지 |
| `cam_x`, `cam_height` | `0.255`, `0.19` | ar_parking 전용 장착값 (ar_lane_planner 와 분리, 2026-11-12). `cam_height` 는 렌즈 높이 |
| `cam_pitch_deg_topic`, `cam_pitch_deg_yaml` | `6.5`, `5.6` | 내부값과 한 쌍인 pitch (공장/체커보드). 작업 14·15 유효값, 4.4 는 축퇴로 과소였음 |
| `guard_enabled`, `guard_stop_gap`, `guard_near_goal`, `guard_min_points` | `true`, `0.10`, `0.15`, `2` | 라이다 앞 막힘 |
| `lidar_x`, `lidar_y`, `lidar_yaw_deg` | `0.198`, `0.0`, `-2.0` | 라이다 장착 (`ar_lidar`와 같음) |
| `fallback_x`, `search_dist`, `max_lat_error`, `timeout` | `-0.30`, `1.2`, `0.15`, `40` | 안전 |
| `fallback_consec`, `fallback_agree`, `fallback_odom_tol` | `3`, `0.05`, `0.05` | 칸 선 대체 위치 확정 게이트: 연속 프레임 일치 + odom 진행과 모순 없을 때만 (작업 13 오검출 수정) |
| `fallback_cell_period`, `fallback_ambig_ratio` | `0.52`, `0.8` | 칸 선 대체 확정의 주기 모호성: ±1·2 칸 대안이 inliers ≥ 0.8·최선으로 비슷하면 진입 사전값(`fallback_x`+odom)에 가장 가까운 칸 (작업 19) |
| `start_span_min`, `start_center_half`, `start_fill_min` | `0.33`, `0.05`, `0.6` | 시작선 판정: 띠 총 길이 ≥ 0.33 m, 차 중앙 ±0.05 m 를 지남, 중앙 띠 채움 ≥ 0.6. 차가 옆으로 ±0.15 m 치우쳐도 잡힘 (작업 19) |

---

## 10. 구성 (로직과 ROS 분리)

| 파일 | 내용 |
|---|---|
| `parking_map` | 도면 흰 선·목표 칸 (P 좌표계), 차체 네 모서리 칸 여유, 정지 자세 보고(cx·dyaw·dy) |
| `ground_vision` | 바닥 투영표(카메라 모델·`project_ground` 는 공용 [`ar_ground_vision`](../ar_ground_vision)), **색 무관 테이프 판정**(행별 바닥밝기 대비), 시작선(거리·기울기), 옆 위치, 테이프 점 |
| `map_matcher` | 흰 점 ↔ 도면 흰 선 점-선 ICP (정규화로 안 보이는 방향은 안 고침), x 탐색 |
| `reference_path` | 왼쪽 붙기 → 직진 → 우회전 → 칸 안 직진 경로, 투영, 회전 시작 거리 |
| `speed_profile` | 경로 거리 s 에 따른 목표 속도 (회랑 빠르게 → 회전 전 감속, 헤더 전용 순수 함수) |
| `parking_mission` | 상태 기계, 위치(raw odom + 보정 변환), 경로 추종, 정지·done |
| `gyro_bias` | 정지 중 자이로 바이어스 |
| `ar_ground_vision/mask_pair` | ll·sl 마스크를 header 시각으로 짝짓기, sl 끊기면 ll 만 (헤더 전용, 공용 패키지로 옮김) |
| `front_guard` | LaserScan → 앞범퍼 앞 상자 막힘 판정 |
| `tools/parking_replay.cpp` | bag 재생 실행 파일 (ROS 없음, 같은 로직) |
| `scripts/replay_parking_bag.py` | bag → 재생 입력 추출, 실행, 요약·그림 |
| `parking_node.cpp` | 토픽 연결만 |

구간 odom 적분은 `ar_motion_calib`의 `SegmentOdom`을 씁니다.

## 11. 검증 명령

```bash
colcon build --base-paths src --packages-up-to ar_parking
colcon test --packages-select ar_parking && colcon test-result --verbose
```

| 테스트 | 확인 내용 |
|---|---|
| `test_parking_mission` | 위 5절 시뮬레이션 전부(LIMO 가림, 가짜 흰 점, 횡단보도 선 먼저, 라이다 정지 포함), 활성 전 대기, 재출발 시 위치 버림, 기준 없으면 안전 정지, odom 전 활성화, 오래된 라이다 무시, **구간별 속도(회전 시작 ≤ v_track+0.02, v_corridor=v_track이면 기존과 동일, 시간 단축, 프레임 위상 5개 회귀)**, **칸 선 대체 위치 확정 오검출 회귀(작업 13: 200413 프레임 흰 점 고정 자료로 한 프레임·반복 모두 anchor 안 함, raw 매처는 여전히 x≈−0.05, 시작선 놓친 원래 경우는 계속 동작)**, **가까운 거리 재확정(작업 16: pitch 오차 ±1.5° 모의에서 near 재확정이 추정 x 오차를 줄임, 프레임 드물면 먼 확정 유지)**, **방향별 정보량 게이팅(작업 18: info_gate 수식, x 정보량 강제로 낮추면 x 보정 억제, 기본 설정은 정상 정합 안 깎음)** |
| `test_speed_profile` | 속도 식(v_corridor 상한, 회전 전 비증가, s_slow에서 v_track, final_dist에서 v_final, v_corridor=v_track 등가), 정지 자세 보고 cx·dyaw·dy 계산 |
| `test_ground_vision` (마스크) | sl 시작선·ll 칸 선이 테이프로, 같은 마스크를 흰 영상으로 줘서 `process()` 와 결과 같음(재생 검증 동작), 가로세로비 다른 마스크 거부, sl 없으면 ll 만 |
| `test_mask_pair` | (`ar_ground_vision` 으로 옮김) 같은 시각 짝짓기(순서 무관), 한 번만, 새 ll 우선, sl 안 오면·끊기면 ll 만, 다시 오면 짝짓기 |
| `test_front_guard` | 빈 스캔, 바로 앞 물체 막힘, 먼 물체·옆 칸 LIMO 무시, 점 하나·NaN 무시 |
| `test_map_matcher` | 회전 중 작은 오차 복구, 시작선만 보일 때 y 안 고침, 점 부족, x 탐색 |
| `test_reference_path` | 칸·여유 값(설계 문서와 같음), 경로 끝점·붙기·곡률, 큰 반경 거부, 투영 부호 |
| `test_ground_vision` | 투영, 합성 영상에서 시작선 거리·기울기·옆 위치, **조명 색·밝기 불변(파랑·노랑·빨강·0.5·1.5배)**, 앞에 줄무늬 있는 선 거름, 빈 바닥, 크기 다른 영상, 자이로 바이어스, **바닥 투영이 주어진 내부값을 씀(공장 vs 체커보드 cy 12.9 px 차로 픽셀 v 달라짐), 기본 내부값이 체커보드값(작업 13)** |
