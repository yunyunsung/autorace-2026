# Round 2 계획 (Planner): Autorace 2026 LIMO Pro 제어 로직 — 개정 완결본

근거 자료: 규정집(10-08, 우선), 미션 초안(9-28), `2026Track 도면.pdf`(렌더링해 치수선 판독), DXF ARC 엔티티(비판자 지적 C1-04를 `tools/dxf_arcs.py`로 재확인: 우상단 코너 안쪽 R599와 바깥 R669의 중심이 (499, 499) 단위 어긋남 = 0.706m, 바깥선에 R1397·12.68° 볼록 호 존재), 레포 README·LIMO_DEPLOY_NOTES·몽타주.
이 문서는 라운드 1을 참조하지 않아도 읽히도록 전체를 다시 썼다.

---

## 0. 비판 대응표 (C1-01 ~ C1-20)

| ID | 심각도 | 판정 | 대응 요지 (반영 위치) |
|---|---|---|---|
| C1-01 | 치명 | **수용** | M1 발진 2단계 타임아웃: 신호등 무검출 `T_blind=10s`, 판정 정체 `T_cap=30s`. 램프 판정은 Hue가 아니라 **램프 위치별 밝기**가 1순위라 녹색이 노랗게 번져도 GO로 나온다. 정지 중 ROI 1Hz 저장 (§5.7) |
| C1-02 | 치명 | **부분수용** | 정지 위치가 고정이라는 점을 이용해 연습 때 저장한 신호등 템플릿·램프 ROI 창(±60px) 밖의 검출은 모두 버린다. 단, 규정 III-가 "심사위원은 시설물을 변경할 수 있다"이므로 템플릿 매칭 실패 시 넓은 창 + 깊이 거리 게이트로 넘어가는 2차 경로를 둔다. YOLO는 판정에 쓰지 않는다 (§5.7) |
| C1-03 | 중대 | **수용** | 측정 가중 w∝1/d², d>0.70 폐기, 가감속 중 프레임 폐기, 마지막 0.7m는 0.12m/s 정속. 판정 기준점은 주최 측 질의 1순위이고, 답이 없으면 두 해석의 중간을 목표로 한다. 20회 시험에서 STOP_BIAS 보정, σ≤2cm를 합격 기준으로 (§5.0) |
| C1-04 | 중대 | **수용** | 코너 기하 정정(비동심, 정점 폭 ≈0.756, 중심선 r≈0.60). 코너 창에서 da 폭 상한 0.85, ll 단측 폴백 안쪽 0.26 / 바깥 0.35 비대칭, 안쪽 경계 우선 (§4.2) |
| C1-05 | 중대 | **수용** | M8 시작 직후 0.3m 헤딩 정렬, 종료 = (마지막 콘 통과 AND x≥1.85) OR 흰선(x≥1.7). 종료 0.6m 전부터 seg 블렌딩, 횡오차>0.08이면 0.10m/s (§5.6) |
| C1-06 | 중대 | **수용** | 좌우 분류 삭제. 점유격자 + 거리변환 + 원호 후보 평가(각도별 자유거리)로 교체. 팽창 반경은 콘 **바닥** 반경 실측 기준 (§5.6) |
| C1-07 | 중대 | **수용** | DP 삭제. 규칙 기반 회피 + "목표 헤딩 포화형" 차로변경(45°/60°, R≈0.2m, v=0.15 → ω≈0.75로 한계 안). 여유는 범퍼 실측 + 0.08. 오프라인 시뮬 200배치 성공률을 합격 기준으로 (§5.4) |
| C1-08 | 중대 | **수용** | 결정 전에는 가운데 차로를 목표로 둔다. YOLO는 M3 발진 직후부터 켜고, lock 전까지 계속 투표, 뒤집힘은 1회 변경으로 가능할 때만 따른다. 지평선 위 박스만 인정, 노면 A/B 글자는 negative 샘플 (§5.4, §5.5) |
| C1-09 | 중대 | **수용** | M5 서행 해제 = 피치 이벤트 2회 + 0.4m **또는** 우상단 코너 창 시작. 첫날 `/imu` 피치 유무 확인 (§5.1) |
| C1-10 | 중대 | **수용** | MVP-0/1/2 단계·합격 게이트·삭감 순서 명시. YOLO 클래스를 `fork_a`, `fork_b` 2개로 축소(`traffic_light`는 선택). msg 인터페이스 래퍼 (§7) |
| C1-11 | 중대 | **수용** | 모든 근접 박스를 앞범퍼 기준으로 재정의 + LiDAR 사각 실측 + 단위 시험 절차 (§2.4) |
| C1-12 | 중대 | **수용** | 횡단보도 쌍 패턴 검증, 첫 측정 후 게이트 ±0.15, 지도 예측보다 0.30m 이상 먼 측정 폐기(비대칭 게이트) (§5.0) |
| C1-13 | 중대 | **수용** | 회전 후 카메라로 칸의 흰 세로선 2줄을 잡아 센터링 1순위, LiDAR 면 2순위. 정차 LIMO 단면 폭 실측. 2열 지정 시 진입 거리 파라미터 (§5.8) |
| C1-14 | 경미 | **수용** | ψ_ref = ψ_top−π/2와 M6 진입 0.3m ll 중심선 방향의 가중 평균. 카메라 yaw는 직선에서 heading_error 평균 0으로 보정 (§5.2) |
| C1-15 | 경미 | **수용** | cmd_guard 정상 감속 1.0m/s² 제한, estop·근접 정지만 무제한 (§2.3) |
| C1-16 | 경미 | **수용** | 재획득 5s 이후 지도 피드포워드로 v=0.08 진행 (§4.4) |
| C1-17 | 경미 | **수용** | 완전정지 = cmd=0 후 (|v|<0.01이 0.3s) 또는 0.6s 경과 (§5.0) |
| C1-18 | 경미 | **수용** | 후진 보정 삭제 (§5.0) |
| C1-19 | 경미 | **수용** | M7 진입선 0.5m 전부터 da 끄고 ll 안쪽 경계 추종, 합류 뒤 da 폭 정상 3프레임 확인 후 재사용 (§4.3, §5.4) |
| C1-20 | 경미 | **수용** | 0→0.35 가속 0.58s/0.10m, 코너 r≈0.60, 끝단 곡률 명시, W_HALF 튜닝값으로 변경 (본문 곳곳) |

반박한 항목은 없다. C1-02만 "시설물 변경 가능" 조항 때문에 템플릿 고정 하나에만 의존하지 않도록 보완했다.

---

## 1. 트랙 해석 (설계 전제)

### 1.1 좌표와 사실
- 트랙 좌표 `(X, Y)` mm: 좌상단 원점, X 오른쪽 0~10000, Y 아래 0~6000. 경로 누적거리 `s`(m): 체커기 = 0.
- 코스는 닫힌 루프가 아니라 "6"자다. 상단 바깥 차로(출발)는 왼쪽이 막혀 있고, 좌상단 코너는 안쪽 상단 차로로만 이어지며 그 차로는 X≈8.15m에서 막힌다. → 상태기계는 선형.
- 차로: 차선 안쪽 간격 500 + 선폭 20(도면). 규정 550과 다르므로 **W(차로 중심 간 폭)는 실물 매트를 재기 전까지 튜닝값**(초기 0.52).
- **코너 기하** (C1-04): 안쪽 경계 R≈600, 바깥 경계 R≈670이 **서로 다른 중심**(대각 0.706m 어긋남)을 가진다. 45° 정점 차로 폭 ≈ 0.706 + 0.670 − 0.600 ≈ **0.756m**. 바깥선에는 코너 앞뒤로 R1397·12.68° 볼록 호가 있어 코너 진입·출구에서도 폭이 넓어진다. 차로 중심선을 직선부 중심에 접하고 정점 중간을 지나는 원으로 근사하면 **r≈0.60m**.
- 지그재그(M6): 양쪽 톱니가 **거울 대칭**(폭 450~690 변동, 중심선은 직선), 길이 1677. 끝에서 약 0.20m 뒤 M3 정지선(40mm), 횡단보도 전체 570.
- M7: 진입선(X=8652)은 가운데 차로만 가로지른다. 바깥 두 차로는 45° 사선으로 시작하는 사다리꼴이라 진입선 뒤 약 0.5m부터 폭이 다 나온다. 점선 X≈8360→4300. 육각형 섬 X 4260→2520, 끝은 45° 모따기. 서쪽 진행 기준 **왼쪽(남, 아래) = A, 오른쪽(북, 위) = B**. 노면 A/B 글자가 섬 옆 차로 안(진입선에서 약 4.9m)에 있다. 섬 뒤 45° 사선으로 단일 차로 합류(X≈1960).
- M8: 좌측 세로 차로, 흰 선 두 개 사이 2060(Y≈4140→2080). **시작선은 좌하단 코너 끝 약 0.06m 뒤, 종료선은 좌상단 코너 시작 약 0.07m 앞** (C1-05).
- M1: 안쪽 상단 차로. 시작선(X≈2283) → 880 → 정지선(30) → 횡단보도 510 → 선(30) → 1837 → 흰 선(X≈5650, 주차 구간 시작 추정).
- M4: 안쪽 차로 남쪽(진행 방향 오른쪽)에 500×600 칸 3×2. 1열 칸 중심 X≈6350/6870/7390, Y 1437~2036 → 차로 중심에서 남쪽 약 0.58m.

### 1.2 경로 지도 (초기값, 보정 주행으로 덮어씀)

| id | 이름 | s_nom(m) | 기준 헤딩 | 이벤트 |
|---|---|---:|---|---|
| L0 | 체커기 | 0.0 | ψ_top | 출발 |
| L1 | M5 시작선 | 1.5 | ψ_top | 흰 가로선 |
| C1 | 우상단 코너 창 | 7.5~9.0 | → −90° | 누적 yaw |
| L2 | M6 시작선 | 9.1 | −90° | 흰 가로선 |
| L4 | M3 정지선 | 11.0 | −90° | 흰 가로선 + 횡단보도 쌍 |
| C2 | 우하단 코너 창 | 11.7~13.3 | → −180° | 누적 yaw |
| L5 | M7 진입선 | 13.3 | −180° | 흰 선 |
| L6 | 섬 앞 끝 | 17.7 | −180° | odom(회랑 x) |
| L7 | 합류 | 20.1 | −180° | — |
| C3 | 좌하단 코너 창 | 20.3~22.0 | → −270° | 누적 yaw |
| L8 | M8 시작선 | 22.0 | −270° | 흰 선 |
| L9 | M8 종료선 | 24.1 | −270° | 흰 선 |
| C4 | 좌상단 코너 창 | 24.1~25.6 | → −360° | 누적 yaw |
| L10 | M1 시작선 | 26.5 | −360° | 흰 선 |
| L11 | M1 정지선 | 27.4 | −360° | 흰 선 + 횡단보도 쌍 |
| L12 | 주차 구간선 | 29.8 | −360° | 흰 선 |
| L13 | 1열 칸 중심 | 30.5/31.1/31.6 | −360° | LiDAR |

s_nom은 호 길이 근사라 ±0.3~0.5m 오차. MVP-0 첫 작업이 수동 주행으로 이 표를 실측해 `anchors.yaml`로 만드는 것이다(§7.1). 총 약 32m, 평균 0.25m/s로 약 130s + 대기 → 10분 제한 대비 여유가 커서 **모든 판단은 점수 > 시간**.

---

## 2. ROS 2 아키텍처

### 2.1 노드
```
/camera/color/image_raw ─┬─> seg_node (TRT TwinLiteNet+ L) ─> /perception/seg_mask (mono8 640x360, bit0 da, bit1 ll)
                         ├─> lane_geometry_node (mask + image 동기) ─> /perception/lane (LaneState)
                         ├─> yolo_node (MVP-2, 구간 한정) ─> /perception/detections (vision_msgs/Detection2DArray)
                         └─> race_controller 내부 TL 판정기(M1 정지 중에만 이미지 직접 구독)
/scan, /odom, /imu ──────────> race_controller (상태기계 + 미션 제어기 + LiDAR 유틸)
race_controller ─> /race/cmd_vel_raw (20Hz), /race/safety_ok (Bool, 20Hz), /race/state, /race/debug/*
cmd_guard_node ─> /cmd_vel (20Hz)
/race/start (Empty), /race/estop (Bool)
```
- seg_node: 출력 `header.stamp` = 입력 이미지 stamp. 640×360(패딩 제거) 원 좌표. 추론 ms를 `/perception/seg_meta`로.
- **카메라 비율 선결 문제**: 학습은 1280×720(16:9) → 640×360. 주행 카메라가 640×480이면 화각·비율이 다르다. 1280×720(또는 16:9 모드)으로 띄우는 것이 MVP-0 첫날 1순위, 불가하면 640×480 중앙 640×360 크롭 후 수직 화각 차이를 bag으로 확인.
- lane_geometry_node: BEV, 중심선, 흰선 검출. 출력 LaneState.
- LiDAR 처리는 race_controller 내부 함수(지연 1홉 감소, 미션별 좌표계가 달라 범용 메시지 이득이 작음).

### 2.2 LaneState (`autorace_msgs/LaneState`)
```
std_msgs/Header header         # stamp = 원 이미지 stamp, frame_id = base_link
float32[] path_x, path_y       # 중심선 점 (base_link, m)
float32 heading_error          # 중심선 접선각 (x 0.3~0.6 평균)
float32 curvature
float32 lane_width
float32 confidence
uint8   source                 # 0 NONE 1 DA 2 LL_BOTH 3 LL_INNER 4 LL_OUTER 5 PREDICTED
float32[] hline_x_near         # 흰 가로선 근단 (base_link x, 가까운 순) 최대 3개
float32[] hline_thick          # 두께 (m)
float32[] hline_conf
bool     crosswalk_pair        # 0.50~0.60 간격 두 선 사이에 세로 흰 막대 확인
float32[] wline_x0, wline_y0, wline_theta, wline_len   # 진행 방향 흰/노란 선 세그먼트 (M7 보정, M4 칸선)
```
- 인터페이스 래퍼(C1-10): `lane_io.py`에 `encode_lane()/decode_lane()`을 두어, `autorace_msgs` 빌드가 막히면 `Float32MultiArray` + 인덱스 상수로 바로 바꾼다. 다른 코드는 래퍼만 부른다.
- YOLO(MVP-2): `vision_msgs/Detection2DArray`, class_id ∈ {`fork_a`, `fork_b`} (+선택 `traffic_light`). 그 외 클래스는 만들지 않는다(§7.3).

### 2.3 cmd_guard_node (watchdog)
- 20Hz 고정 주기로 `/cmd_vel` 발행.
1. `/race/cmd_vel_raw` 0.25s 끊김 → 1.0 m/s² 감속으로 0, 이후 0 유지.
2. `/race/estop` True 또는 `/race/safety_ok`가 False/0.3s 끊김 → **즉시 0**(감속 제한 없음).
3. 한계 |v|≤0.40, |ω|≤1.2. `pivot` 모드(상태가 RaceState로 알림)에서 v=0 강제, |ω|≤0.8.
4. 가속 ≤0.6 m/s², 정상 감속 ≤1.0 m/s² (C1-15). 0→0.35 가속은 0.58s·0.10m.

### 2.4 비상정지 기준 (C1-11) — 모든 박스는 **앞범퍼 기준**
- 측정할 값(MVP-0 첫날): `x_bumper`(base_link→앞범퍼, LIMO 길이 322면 약 +0.161), `x_fw`(base_link→앞바퀴 접지점), `r_w`(바퀴 반경), LiDAR 장착 위치·yaw, LiDAR 최소거리 `r_min`이 만드는 범퍼 앞 사각 거리 `d_blind`.
- 박스 정의 (base_link):

| 상황 | x 범위 | |y| | 동작 |
|---|---|---|---|
| 일반 주행 | [x_bumper, x_bumper+0.12] | <0.13 | 즉시 정지 |
| M7 회피 중 | [x_bumper, x_bumper+0.10] | <0.13 | 즉시 정지 → 1.5s 후 재선택 |
| M8 콘 | [x_bumper, x_bumper+0.06] | <0.12 | 즉시 정지 → 원호 재평가, 0.06m/s |
| M4 진입 | [x_bumper, x_bumper+0.08] | <0.12 | 정지 = 진입 종료 |

- 박스 안 LiDAR 점이 2개 이상(노이즈 억제)일 때 발동. `d_blind`가 박스 하한보다 크면 박스를 `d_blind`부터 잡고 그 사각은 문서화된 위험으로 남긴다.
- **15초 규칙 보호**: 근접 정지가 연속 3s를 넘으면 해당 미션 제어기에 "재선택" 이벤트를 보낸다. 정지를 영구 유지하는 상태는 M1 대기(정책상)와 DONE뿐이다.
- 단위 시험: 상자를 범퍼 앞 5/10/15cm, 좌우 ±10cm에 놓고 각 박스 설정에서 정지 여부 기록(10회씩). 합격: 박스 안 100% 정지, 박스 밖 0% 정지.

### 2.5 지연 보상
- odom 1s 링버퍼. LaneState(stamp t_img)의 경로를 `T(t_img→now)`로 현재 base_link로 옮겨 사용. 20Hz 제어 틱마다 마지막 경로를 재변환(최대 0.6s 유효).

---

## 3. 전역 상태기계

### 3.1 위치 추정
- `s`: odom 위치 차분 누적(전진 +). 제자리 회전 중에는 적분 안 함.
- `ψ_cum`: IMU yaw 언랩 누적.
- `ψ_top`: 상단 직선에서 `ψ_imu + heading_error` 평균(conf>0.7, |κ|<0.3, |ω|<0.2 프레임만). 이후 직선 구간마다 같은 측정으로 바이어스를 α=0.05로 갱신. 구간 기준 헤딩 `ψ_seg(k) = ψ_top − k·π/2`.
- 카메라 장착 yaw 보정(C1-14): BEV 캘리브레이션 직후 직선 차로 중앙에 차를 놓고 heading_error 평균이 0이 되도록 `cam_yaw_offset` 저장.
- 코너 카운터 k: `wrap(ψ_cum − ψ_cum0)`이 `−(k+0.5)·π/2`보다 작아지면 k+1. M7/M2/M8 동안은 동결, 종료 시 재동기화.
- 코너 창 `in_corner = (s ∈ 지도 코너 창) OR (|wrap(ψ − ψ_seg(k))| > 15°)`.
- 앵커: 흰 가로선 이벤트를 지도 앵커에 연관(§5.0 게이트 규칙)하면 s를 재정렬.

### 3.2 상태 표

| # | 상태 | 진입 | 동작 | 종료 (이벤트 OR 폴백) | MVP |
|---|---|---|---|---|---|
| 0 | IDLE | 부팅 | 0, health 체크 | /race/start | 0 |
| 1 | START_STRAIGHT | start | 차로추종 0.35, ψ_top 측정 | 흰선 s∈[0.8,2.3] OR s≥2.3 | 0 |
| 2 | M5_SLOW | 1 | 차로추종 0.15 | (피치 2회 + 0.4m) OR in C1 창 | 0 |
| 3 | CRUISE_TO_M6 | 2 | 차로추종(코너 0.25) | k=1 AND (흰선 OR s≥s_L2+0.2) | 0 |
| 4 | M6_ZIGZAG | 3 | 헤딩유지 0.15, 정지선 감시 | M3 정지 제어기가 접근 단계 진입 | 0 |
| 5 | M3_STOP | 4 | 정밀정지 | 완전정지 | 0 |
| 6 | M3_WAIT | 5 | 0 | 3.5s → 발진(헤딩유지 0.4m) | 0 |
| 7 | CRUISE_TO_M7 | 6 | 차로추종, YOLO on(MVP-2) | k=2 AND (흰선 OR s≥s_L5) | 0 |
| 8 | M7_AVOID | 7 | 회랑 + 규칙 회피 + M2 투표 | 회랑 x ≥ x_hex − 0.15 | 1 (MVP-0은 가운데→기본 차로 고정 기동) |
| 9 | M2_BRANCH | 8 | 선택 차로 → 합류 | x ≥ x_merge+0.3 AND da 정상 3프레임 | 0 |
| 10 | CRUISE_TO_M8 | 9 | 차로추종 | k=3 AND (흰선 OR s≥s_L8) | 0 |
| 11 | M8_CONES | 10 | 정렬 0.3m → 원호 평가 | (마지막 콘 통과 AND x≥1.85) OR 흰선(x≥1.7) OR x≥2.10 | 1 (MVP-0은 차로추종 0.12) |
| 12 | CRUISE_TO_M1 | 11 | 차로추종(복귀 우선) | k=4 AND (흰선 OR s≥s_L10) | 0 |
| 13 | M1_STOP | 12 | 0.18 → 정밀정지 | 완전정지 | 0 |
| 14 | M1_WAIT | 13 | TL 판정 | GO / T_blind / T_cap | 1 (MVP-0은 정지 후 T_blind만) |
| 15 | M4_SCAN | 14 | 차로추종 0.15, 칸 점유 | 목표 칸 결정 | 2 (MVP-0/1은 default_cell) |
| 16 | M4_ALIGN | 15 | 목표 x 정밀정지 | |e_x|<0.02 | 0 |
| 17 | M4_ROTATE | 16 | 제자리 −90° | |e_ψ|<2° 0.3s | 0 |
| 18 | M4_ENTER | 17 | 직진 + 칸선 센터링 | 거리 도달 OR 근접 박스 | 0 |
| 19 | DONE | 18 | 0 | — | 0 |

- 모든 상태: `min_s`(지도 − 0.8m) 이전의 이벤트 무시, `max_s`(지도 + 1.0m) 도달 시 강제 전환.
- 재출발 대비: launch 인자 `start_state:=M7_AVOID start_s:=13.3` 등(규정 III-라, III-바).

### 3.3 오검출 방지 원칙
1. 미션 위치는 고정이다. 정지(M3, M1)와 서행(M5)은 지도 + 흰선만으로 반드시 수행한다. 표지판 인식에 의존하지 않는다.
2. 인식이 결정을 바꾸는 곳은 M2 방향(YOLO 투표)과 M1 발진 시점(ROI 램프 판정) 두 곳뿐이다.
3. 흰선 이벤트: s 창, 두께, 연속폭, 각도, 2프레임 조건 + 정지선은 쌍 패턴/비대칭 게이트(§5.0).

### 3.4 메인 루프 의사코드
```python
def tick(self):                                   # 20 Hz
    pose = self.odom_buf.latest()
    self.loc.update(pose, self.imu)               # s, psi_cum, k, in_corner
    lane = self.lane_tracker.current(pose)        # 지연보상, 예측 포함
    scan = self.scan_latest
    st = self.states[self.state]
    cmd = st.step(self.ctx, lane, scan, pose)
    safety_ok = self.safety.check(scan, st.box_profile)    # §2.4
    if not safety_ok: st.on_proximity_stop(self.ctx)
    nxt = st.transition(self.ctx, lane, pose)
    if nxt is None and self.ctx.s > st.max_s: nxt = st.fallback_next
    if nxt: self.switch(nxt, pose)
    cmd.v = min(cmd.v, self.zone_vmax(), self.v_fps_cap())   # v ≤ 0.035·FPS
    self.pub_cmd(cmd); self.pub_safety(safety_ok)
```

---

## 4. 차선 추종

### 4.1 BEV
- 바닥 격자(50mm)로 이미지 점 ≥8개 ↔ base_link 바닥 좌표, `cv2.findHomography(RANSAC)`. 마스크 해상도(640×360) 기준 H, 원본 컬러용 H_full 따로 저장.
- BEV: x∈[0.10,1.30], y∈[−0.60,0.60], 1cm/px(120×120). `warpPerspective(INTER_NEAREST)` 1회로 bit 마스크 변환.
- `x_min_visible`(화면 하단 경계의 지면 x)을 실측해 저장(정지선 제어에 사용).
- 방지턱 통과 중(M5) 피치 흔들림 → 조향 게인 50%, 흰선 이벤트 무시.

### 4.2 중심선 추출 (코너 기하 반영, C1-04)
```python
def extract_centerline(da, ll, pred, in_corner, turn_dir):   # turn_dir: -1 시계(오른쪽이 안쪽)
    w_max = 0.85 if in_corner else 0.68 + 0.12*min(1, abs(pred.kappa)/1.6)
    w_min = 0.38
    off_in, off_out = W/2, (0.35 if in_corner else W/2)      # W 초기 0.52 (튜닝)
    pts = []
    for x in arange(0.25, 1.06, 0.05):
        yp = pred.y(x) if pred else 0.0
        run = da_run_near(da, x, yp)
        if run and w_min <= run.width <= w_max and da_enabled:
            if in_corner and run.width > 0.62:
                # 넓은 코너 정점: 중앙이 아니라 안쪽 경계에서 W/2 (안쪽 바퀴 여유 0.15 확보)
                y_in = run.right if turn_dir < 0 else run.left
                pts.append((x, y_in + turn_dir*(-off_in), 'DA_IN'))
            else:
                pts.append((x, run.mid, 'DA'))
            continue
        y_in, y_out = nearest_ll_inner_outer(ll, x, yp, turn_dir, max_d=0.50)
        if y_in is not None and y_out is not None and w_min <= abs(y_in - y_out) <= w_max:
            y = (y_in + y_out)/2 if not in_corner else y_in - turn_dir*off_in
            pts.append((x, y, 'LLB'))
        elif y_in is not None:  pts.append((x, y_in - turn_dir*off_in, 'LLI'))   # 안쪽 우선
        elif y_out is not None: pts.append((x, y_out + turn_dir*off_out, 'LLO'))
    if len(pts) < 5: return None
    a, b, c, inliers = ransac_poly2(pts, iters=30, tol=0.03, w=src_weight)   # DA 1.0, DA_IN/LLB 0.8, LLI 0.7, LLO 0.5
    conf = len(inliers)/17 * mean_w(inliers)
    if pred and abs(c - pred.c) > 0.12: conf *= 0.3
    return Lane(a, b, c, conf)
```
- 직선부에서 turn_dir은 다음 코너 방향(이 코스는 모든 코너가 시계방향이라 항상 −1, 오른쪽이 안쪽). M2 합류 사선은 예외로 §5.5에서 다룬다.

### 4.3 da 사용 금지 구간 (C1-19)
- `da_enabled = False`: M7 진입선 0.5m 전 ~ 합류 후 da 폭이 [0.38, 0.68]로 3프레임 연속 돌아올 때까지, M8 전 구간. 이 구간은 ll 안쪽 경계 + 회랑/지도 기반.

### 4.4 조향과 폴백
- Pure Pursuit: `L_d = clamp(0.25 + 0.8v, 0.35, 0.65)`, `κ = 2y_L/L_d²`, `ω = vκ`, |ω|≤1.2, dω/dt≤3.0.
- 폴백 계층
  1. conf≥0.5: 현재 경로.
  2. 0.2≤conf<0.5: 현재·예측 conf 가중 평균, v≤0.22.
  3. conf<0.2: 예측 경로 0.6s/0.25m, v≤0.18.
  4. 그 뒤: 지도 피드포워드. 코너 창이면 `ω = −v/0.60`, 직선이면 `ω = 1.5·wrap(ψ_seg − ψ)`, v=0.12.
  5. 1.5s 지속 → 정지, 재획득 대기 최대 5s.
  6. 5s 후(C1-16): 4번 피드포워드로 v=0.08 진행. 재획득(conf≥0.5가 3프레임)되면 1번 복귀. 정지가 15s를 넘는 경우를 구조적으로 없앤다.

### 4.5 속도 프로파일
```
v = 0.35
if in_corner: v = min(v, 0.25)
v = min(v, {≥0.5:0.35, ≥0.2:0.22, else:0.18}[conf])
v = min(v, zone_vmax)   # M5 0.15, M6 0.15, M1 접근 0.18, M7 0.15, M8 0.12, M4 0.15
v = min(v, 0.035*FPS_seg)   # 프레임당 이동 3.5cm 이하
v = min(v, v_stopline)       # §5.0
```
코너 0.25는 라운드 1의 0.28에서 낮췄다(정점 da 품질 저하 + 코너 4개 중 3개가 미션선과 붙어 있음).

---

## 5. 미션별 로직

### 5.0 공통: 흰 가로선 검출과 정밀 정지 (M3·M1 25점, C1-03/12/17/18)

**판정 기준점 정의**
- 규정 III-아: 기준 = 앞바퀴. "앞바퀴의 어느 점을 정지선의 어디와 비교하는가"를 주최 측에 **질의 1순위**로 보낸다.
- 답이 없을 때의 목표: 해석 (a) 접지점 = 선 근단, (b) 타이어 앞끝 = 선 근단. 두 해석의 차이는 r_w. 목표를 **접지점이 선 근단보다 r_w/2 앞(선에 못 미친 쪽)** 에 두면 양쪽 해석 모두에서 오차 r_w/2. r_w가 0.05라면 2.5cm, 나머지 예산 ±2.5cm. → `STOP_BIAS = r_w/2`(튜닝 필요, 질의 답이 오면 덮어씀).

**흰선 검출 (lane_geometry_node)**
```python
def detect_hlines(bgr, H_full, lane):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    v_thr = max(170, np.percentile(hsv[..., 2][road_roi], 92))
    white = (hsv[..., 2] >= v_thr) & (hsv[..., 1] <= 60)
    wb = cv2.warpPerspective(white.astype(np.uint8), H_full, (120, 120), flags=cv2.INTER_NEAREST)
    lines = []
    for i in rows_near_to_far(wb):
        x = row_to_x(i); yc = lane.y(x) if lane else 0.0
        seg = wb[i, col(yc + 0.22):col(yc - 0.22)]
        if longest_run(seg) >= 0.60*len(seg):
            band = grow_band(wb, i, yc)
            if 2 <= band.rows <= 7 and abs(band.theta) < radians(20):
                lines.append(HLine(x_near=band.x_near, thick=band.rows*0.01, theta=band.theta))
                skip_rows(band)
    pair = False
    if len(lines) >= 2 and 0.48 <= lines[1].x_near - lines[0].x_near <= 0.62:
        # 두 선 사이에 진행방향(세로)으로 긴 흰 막대가 ≥2개면 횡단보도
        pair = count_longitudinal_bars(wb, lines[0], lines[1], min_len=0.08) >= 2
    return lines[:3], pair
```

**정지 제어기**
```python
class StopLineController:
    D_MAX_MEAS = 0.70; GATE_FIRST = 0.25; GATE_NEXT = 0.15; FAR_REJECT = 0.30
    V_APPROACH = 0.12; V_CREEP = 0.05; A_BRAKE = 0.25; D_DONE = 0.006

    def enter(self, s_map_line):              # s_map_line: 지도 + 직전 앵커 기반 정지선 위치
        self.s_line = s_map_line; self.w_sum = 0.0; self.locked = False
        self.t_cmd_zero = None
    def on_lines(self, lines, pair, s_now, accel_abs):
        if self.locked or accel_abs > 0.10: return          # 가감속 중 프레임 폐기
        cand = lines[0] if lines else None
        if cand is None: return
        d = cand.x_near - X_FW                              # 앞바퀴 접지점 기준 거리
        if d > self.D_MAX_MEAS or cand.x_near < X_MIN_VISIBLE + 0.03: return
        s_meas = s_now + d
        innov = s_meas - self.s_line
        gate = self.GATE_FIRST if self.w_sum == 0 else self.GATE_NEXT
        if pair: gate = max(gate, 0.25)                     # 쌍 확인되면 근단선 = 정지선 확정
        if innov > self.FAR_REJECT: return                  # 비대칭: 지도보다 많이 먼 선은 반대편 선
        if abs(innov) > gate: return
        w = 1.0 / max(d, 0.2)**2
        self.s_line = (self.s_line*self.w_sum + s_meas*w) / (self.w_sum + w) if self.w_sum else s_meas
        self.w_sum += w
        if d < 0.35 and self.w_sum >= 3*(1/0.35**2)*0.5: self.locked = True   # 가까운 측정 충분
    def step(self, s_now, v_meas, now):
        d = (self.s_line - STOP_BIAS) - s_now
        if d <= self.D_DONE:
            v = 0.0
        elif d > 0.70:
            v = ZONE_V                                      # 0.15~0.18
        else:
            v = min(self.V_APPROACH, sqrt(2*self.A_BRAKE*max(d - 0.02, 0)) + self.V_CREEP)
            if d < 0.04: v = self.V_CREEP
        if v == 0.0 and self.t_cmd_zero is None: self.t_cmd_zero = now
        stopped = self.t_cmd_zero is not None and (
            (abs(v_meas) < 0.01 and self.still_for(0.3)) or now - self.t_cmd_zero > 0.6)
        return v, stopped
```
- d∈[0.70, 0.04]는 0.12m/s 정속에 가깝게 유지돼 피치가 안정된 상태에서 측정한다. 감속(0.25m/s²)은 0.12→0.05에 0.024m만 쓴다. 0.05m/s·지연 0.1s → 오버런 5mm.
- 카메라는 앞바퀴 앞 `X_MIN_VISIBLE − X_FW`까지만 보므로 마지막 그 거리(대략 0.2~0.3m 예상, 실측)는 odom만 쓴다. 저속 odom 오차 1%면 3mm.
- 흰선을 하나도 못 받으면 지도값(직전 앵커: M3는 M6 시작선에서 1.92m, M1은 M1 시작선에서 0.92m)으로 정지.
- **후진 보정 없음**(C1-18). 오버런은 쌍 패턴·비대칭 게이트·정속 접근으로 막는다.
- 합격 기준(MVP-1 게이트): 정지 20회, |평균 − 목표| 보정 후 σ≤2cm, 최대 오차 ≤4cm.

### 5.1 M5 방지턱 서행 (10점, C1-09)
- START_STRAIGHT 0.35m/s(체커기→M5선 1.5m; 가속에 0.10m만 소모하므로 기본 속도를 보여 줄 수 있다).
- M5 시작선(흰선) 또는 s≥2.3 → v=0.15(0.35의 43%, ≤0.2).
- 해제: (IMU 피치 |Δθ|>2° 이벤트 2회(앞·뒤 축) + 0.4m) **또는** C1 코너 창 시작(s≈7.5). 피치 토픽이 없으면 후자만 쓴다(+약 18s, 동점 시에만 손해).
- 방지턱에서 멈춤: v_cmd>0인데 0.5s 동안 odom v<0.02면 v=0.20(≤0.2)으로 1s.

### 5.2 M6 서행 유도선 (15점, 체크포인트 비례, C1-14)
- 진입: k=1 + M6 시작선. v=0.15.
- 기준 헤딩
  - `ψ_A = ψ_top − π/2` (상단 7m 직선 측정).
  - `ψ_B` = 진입 직후 0.3m 동안 ll 양쪽 경계 중심선 방향 평균(거울 대칭이라 중심선이 직선). 양쪽 경계가 모두 잡힌 프레임만.
  - `ψ_ref = (w_A·ψ_A + w_B·ψ_B)/(w_A+w_B)`, w_A=1, w_B = 0(프레임<3) / 1(3~5) / 2(≥6). 두 값 차이가 4°를 넘으면 ψ_A만 쓴다(ψ_B 오염 판단).
- 제어: `ω = 1.5·wrap(ψ_ref − ψ) + 0.8·clamp(LPF(e_y, τ=0.8s), ±0.08)`, |ω|≤0.4. e_y는 da 중앙(x 0.3~0.9 평균).
- 폭 최소 450, 차폭 220 → 양쪽 여유 115mm. 헤딩 1° 오차면 1.7m에서 3cm.
- 인식이 끊겨도 멈추지 않는다(부분점수 보호).

### 5.3 M3 보행자 표지판 정지 (10점)
- M6 시작선 + 1.0m부터 StopLineController 측정 수신, `s_map_line = s(M6선) + 0.04 + 1.677 + 0.20`(현장 확인).
- 완전정지 확인 → 3.5s 대기 → 발진(3초 이상, 15초 이내). 표지판 인식 불필요.
- 발진 후 0.4m 헤딩유지(ψ_A), 횡단보도 흰 막대로 da가 흔들리는 구간을 넘긴 뒤 차로추종.

### 5.4 M7 3차선 회피 (10점, 체크포인트 비례, C1-07/08/19)

**회랑 좌표**
- 원점: M7 진입선(흰선 또는 지도)에서의 가운데 차로 중심. x축 헤딩 = ψ_top − π(서쪽), y 왼쪽(남 = A).
- 차로 중심 `y_j = j·W`, j∈{+1(A), 0, −1(B)}, W 초기 0.52.
- 회랑 위치 필터: odom 상대 변환 + 보정
  - 헤딩: wline(진행 방향 선 세그먼트, len≥0.15) 평균 각도 θ로 `ψ_c += 0.2·θ` (|θ|<15°).
  - 횡위치: 관측 선 y를 예측 선(±W/2 점선, ±1.5W 외곽선)에 게이트 0.10m로 연관, `y_c += 0.3·innovation`.
- da 사용 안 함. 진입선 0.5m 전부터 ll 안쪽 경계 + 지도 헤딩으로 진입.

**장애물 지도 (LiDAR)**
```python
def update_obstacles(scan, pose_c):
    pts = corridor_points(scan, pose_c, x_rng=(-0.3, 3.0), y_rng=(-1.5*W - 0.05, 1.5*W + 0.05))
    for c in euclid_cluster(pts, eps=0.06, min_pts=3):
        j = int(round(c.cy / W))
        o = obs.merge(c, gate=0.15)         # 정적: 관측 평균, 미관측으로 삭제하지 않음
        o.lane = j; o.x_near = c.xmin; o.x_far = max(c.xmax, c.xmin + 0.33)   # LIMO 길이 0.322
```

**차로변경 기동: 목표 헤딩 포화형 컨트롤러**
```python
def lateral_controller(pose_c, y_target, theta_max):
    e = y_target - pose_c.y
    psi_des = clamp(K_LAT * e, -theta_max, theta_max)     # K_LAT = 3.0 rad/m
    omega = K_PSI * wrap(psi_des - pose_c.psi)            # K_PSI = 2.5
    return clamp(omega, -0.9, 0.9)
```
- 결과 궤적은 원호-직선-원호. v=0.15, |ω|≤0.9 → 최소 회전반경 0.17m.
- θ_max=45°: 측면 0.52 이동에 진행 약 0.69m. θ_max=60°(근접 장애물): 약 0.53m.
- 끝단 곡률을 경로가 아니라 ω 포화로 제한하므로 C1-07의 "smoothstep 끝단 곡률 6.4m⁻¹ > ω 한계" 문제가 없다.
- 회피 완료 판정: 장애물과 측면 간격 ≥ 0.11(내 반폭) + 0.11(LIMO 반폭) + 0.04 = 0.26m가 되는 데 필요한 진행거리 ≈ 0.35m(45°) / 0.27m(60°).

**차로 선택 규칙 (DP 대체, C1-07)**
```python
D_TRIG = 0.75      # 앞범퍼 → 내 차로 장애물 근단, 이 안이면 변경 시작
D_TIGHT = 0.50     # 이보다 가까우면 theta_max = 60°
FRONT_M, REAR_M = 0.08, 0.08     # 범퍼 실측 + 여유 (C1-07)
def free_dist(j, x_from):   # 차로 j에서 x_from 이후 첫 장애물까지
    return min((o.x_near - x_from for o in obs if o.lane == j and o.x_far + REAR_M > x_from), default=INF)
def lane_clear_alongside(j, x_bumper, x_rear):   # 내 차체가 지나는 구간에 j 차로 장애물이 없나
    return all(not (o.lane == j and o.x_near - FRONT_M < x_bumper and o.x_far + REAR_M > x_rear) for o in obs)

def choose_target(ctx):
    j = ctx.cur_lane; xb = ctx.x_bumper_c; xr = ctx.x_rear_c
    desired = ctx.fork_lane if ctx.fork_decided else 0           # 결정 전엔 가운데 (C1-08)
    if ctx.x < 0.25: return 0                                    # 사다리꼴: 바깥 차로 미형성
    if ctx.changing: return ctx.target                           # 실행 중 변경은 취소 안 함
    fd_cur = free_dist(j, xb)
    if fd_cur < D_TRIG:                                          # 막힘 → 옆으로
        opts = [n for n in (j-1, j+1) if -1 <= n <= 1 and lane_clear_alongside(n, xb + 0.4, xr)]
        if opts:
            return max(opts, key=lambda n: (free_dist(n, xb) >= 0.9, n == toward(j, desired), free_dist(n, xb)))
        return HOLD                                              # 옆도 막힘: 감속 정지(D_STOP=0.12) 후 1.5s마다 재평가
    if j != desired:
        n = toward(j, desired)
        if lane_clear_alongside(n, xb + 0.4, xr) and free_dist(n, xb) >= 0.9:
            return n                                             # 원하는 쪽으로 복귀/이동
    return j
```
- `cur_lane = round(y_c/W)`. 목표가 바뀌면 `changing=True`, |y_c − y_target| < 0.05면 해제.
- 섬 처리: x ≥ x_hex − 1.2에서 desired가 0이면(결정 실패) default_fork로 강제. x ≥ x_hex − 0.4인데 여전히 가운데면 막히지 않은 아무 바깥 차로로 θ=60° 변경(섬 진입은 차로 이탈 + M2 미진입).
- HOLD가 3s를 넘으면 free_dist가 가장 긴 차로로 60° 변경 시도(15초 규칙 보호).
- 속도: v=0.15, 장애물 근단까지 0.3m 이내 & 변경 미완료면 0.08.
- **오프라인 시뮬레이터**(MVP-1 게이트): 회랑 3차선, 무작위 정차 LIMO 7대(서로 겹치지 않음, 최소 1개 차로 통행 가능한 배치만), 단일 적분 차량 + 위 컨트롤러 + LiDAR 가림(레이캐스트). 200배치에서 접촉 0, 목표 차로 도달 ≥95%를 합격으로 한다. 실패 배치는 로그로 남겨 규칙을 고친다.

### 5.5 M2 갈림길 (10점)

**투표 (MVP-2, YOLO `fork_a`/`fork_b`)**
- YOLO는 M3 발진 직후(우하단 코너)부터 켠다.
- 가시성: 수평 f≈449px(640폭, FOV 71°). 판면 0.10m 가정이면 h_px≈45/d → 2.5m에서 18px, 3.7m에서 12px. 최소 박스 높이 12px, score≥0.5.
- 위치 필터: 박스 하단이 BEV 지평선 행보다 위(지면 글자 배제). 노면 A/B 글자 사진을 negative로 학습.
```python
score = {'A': 0.0, 'B': 0.0}; decided = None
def on_det(d):
    if d.cls in ('fork_a','fork_b') and d.score >= 0.5 and d.h >= 12 and d.bottom < horizon_row:
        score['A' if d.cls == 'fork_a' else 'B'] += d.score * decay_age
def decide(x_c):
    hi, lo = sorted(score.values(), reverse=True)
    lead = 'A' if score['A'] > score['B'] else 'B'
    if hi >= 3.0 and hi >= 3*lo: new = lead
    else: new = decided
    if decided and new != decided:
        # 뒤집힘(교체 가능성): 남은 거리로 1회 변경이 가능한 경우만 수용
        if dist_to_lock(x_c) >= 0.9 and one_change_possible(new): decided = new
    elif new: decided = new
    if x_c >= x_hex - 1.2 and decided is None:
        decided = lead if hi > 0 else DEFAULT_FORK
```
- 투표 점수는 시간 감쇠(반감기 3s)를 둔다. 출발 뒤 표지판 교체(규정 M2-나)가 있어도 최근 관측이 이긴다.
- 표지판 위치·높이·판면 크기는 주최 측 질의 1순위.
- MVP-0/1: `DEFAULT_FORK` 파라미터(대회 당일 결정 금지, 기본 'A').

**합류**
- 선택 차로 중심(y=±W)을 x_hex_end(≈6.13m)까지 lateral_controller(θ_max 45°)로 유지. 그 뒤 합류 사선(45°)은 y_target=0으로 바꿔 lateral_controller가 처리.
- x ≥ x_hex + 0.3부터 ll 안쪽 경계 기반 seg 경로를 β=0.6·conf로 블렌딩해 6m odom 누적 오차를 보정.
- 합류 후 da 폭 [0.38, 0.68] 3프레임 → da 재사용, CRUISE_TO_M8.

### 5.6 M8 라바콘 (15점, 체크포인트 비례, 차선 판정 없음, C1-05/06)

**진입 정렬**: M8 시작선(흰선, 또는 k=3 + 지도) → 첫 0.3m는 `ω = 2.0·wrap(ψ_seg(3) − ψ)`, v=0.10. 좌하단 코너 출구와 바로 붙어 있어 헤딩부터 맞춘다. 회랑 좌표 원점 = 시작선, x 북쪽.

**점유격자 + 원호 평가**
```python
GRID = 0.02; X_RNG = (-0.2, 1.6); Y_RNG = (-0.7, 0.7)          # base_link
R_INFL = R_CONE_BASE + 0.11 + 0.03     # R_CONE_BASE: 콘 바닥 반경 실측 (스캔 단면 아님)
KAPPAS = arange(-3.0, 3.01, 0.15)      # 41개 원호
def plan_cone_arc(cone_map, pose, lane_hint):
    occ = rasterize(cone_map.points_in_base(pose), GRID, X_RNG, Y_RNG)     # 누적 콘 지도(odom 프레임, 병합 0.08)
    dist = cv2.distanceTransform(~occ, cv2.DIST_L2, 5) * GRID                 # 각 셀에서 가장 가까운 콘까지
    best = None
    for k in KAPPAS:
        pts = arc_points(k, length=1.0, step=0.04)
        clear = min(dist_at(dist, p) for p in pts)          # 경로 위 최소 여유 (콘 중심까지)
        L_free = free_length(dist, pts, R_INFL)             # R_INFL 미만이 되는 지점까지 길이
        if L_free < 0.25: continue
        prog = project_to_corridor_x(pts[idx(L_free)]) - pose.x_c          # 북쪽 진행량
        score = 1.0*min(L_free, 1.0) + 0.8*prog + 0.5*min(clear - R_INFL, 0.15) \
                - 0.3*abs(k - prev_k) - W_LANE*abs(end_y_c(pts) - lane_hint)
        if best is None or score > best[0]: best = (score, k, L_free)
    return best
```
- `lane_hint`: 콘 구간 전반은 0(차로 중심), W_LANE=0.05로 약하게. 종료 0.6m 전부터 W_LANE을 0.5까지 올려 차로 중심 복귀를 강제(C1-05).
- 콘 사이 통로가 굽든, 슬라롬이든, 거리변환이 좌우 분류 없이 처리한다(C1-06).
- 출력: `ω = v·k_best`, v = 0.12 (L_free<0.5면 0.06). 후보가 하나도 없으면 정지 → 근접 박스 규칙(§2.4).
- 콘 검출: 회랑 |y|<0.8, 클러스터 크기 0.03~(2·R_CONE_SCAN+0.05), 점≥2. 정적 누적, 병합 게이트 0.08.

**종료 (C1-05)**
- 조건: (마지막 콘의 x + R_CONE_BASE < 앞바퀴 x AND x_c ≥ 1.85) OR (흰선 이벤트 AND x_c ≥ 1.7) OR x_c ≥ 2.10(강제).
- x_c ≥ 1.45부터 lane_hint 가중을 올리고, 동시에 `|y_c − y_lane| > 0.08`이면 v=0.10. 좌상단 코너 진입 시 측면 오차를 줄여 이탈 −1을 막는다.
- MVP-0: 콘 미션 미구현 상태에서는 차로추종 v=0.12 + 근접 박스로 통과 시도(부분 점수 확보용).

### 5.7 M1 신호등 (15점, C1-01/02)

**정지**: k=4 + M1 시작선 → 0.18 → StopLineController(`s_map_line = s(M1 시작선) + 0.04 + 0.88`). **신호 색과 무관하게 항상 정지**("정지 미이행"이 실패 조건).

**신호등 ROI 캘리브레이션 (연습 주행)**
1. 차를 정지선 목표 위치에 세운다.
2. 이미지에서 신호등 하우징 박스와 램프 3칸 ROI(각 램프의 색 = red/yellow/green 라벨)를 마우스로 지정해 `tl_roi.yaml`에 저장. 하우징 그레이스케일 템플릿도 저장.
3. 깊이(DC1)로 하우징 중심 거리 `D_tl`도 저장(선택).
4. 정지 위치 ±5cm, 헤딩 ±3° 변화에 해당하는 픽셀 이동 = 449·0.05/D_tl + 449·tan3° ≈ (D_tl=0.8m 기준) 28 + 24 ≈ 52px → 탐색창 ±60px.
5. 광고 모니터가 탐색창과 겹치는지 현장 확인. 겹치면 창을 좁히거나 깊이 게이트로 구분.

**판정기 (YOLO 불필요)**
```python
class TrafficLightJudge:
    def locate(self, gray):
        win = expand(ROI.housing, 60)
        res = cv2.matchTemplate(gray[win], ROI.template, cv2.TM_CCOEFF_NORMED)
        _, score, _, loc = cv2.minMaxLoc(res)
        if score >= 0.6: return shift(ROI, loc)                           # 1차 경로
        # 2차 경로(시설물 위치 변경 대비, 규정 III-가): 넓은 창(±150px)에서 하우징형 어두운 사각형 + 깊이 D_tl±0.15
        return search_wide(gray, depth, ROI) or None
    def lamp_state(self, hsv, rois):
        b = [lit_score(hsv[r]) for r in rois]           # lit = mean(V) * frac(V>200)
        i = argmax(b); others = sorted(b)[:2]
        if b[i] < LIT_MIN or b[i] < 1.8 * max(others): return 'UNKNOWN'
        state = rois[i].label                            # 1순위: 위치 (Hue 번짐에 강함)
        hue_ok = hue_matches(hsv[rois[i]], rois[i].label)  # 2순위: 확인용
        return state if hue_ok or b[i] >= 2.5*max(others) else 'UNKNOWN'
```
- GO 확정: 최근 6프레임 중 GREEN ≥4.

**발진 정책 (C1-01)**
```python
on enter M1_WAIT: t0 = 완전정지 시각; seen = False
each frame:
    st = judge.state()
    if st != 'NO_LIGHT': seen = True
    if now - t0 >= 1.0 and go_confirmed(): depart()                 # 녹색 인지 후 ≤1s
    elif not seen and now - t0 >= T_BLIND: depart()                 # 10s: 신호등 자체를 못 찾음
    elif seen and now - t0 >= T_CAP: depart()                       # 30s: 판정 정체 → M4 15점 보존
    save_roi_png(1 Hz)                                              # 사후 분석
```
- T_BLIND=10s 근거: 도착 순간 이미 녹색이었어도 15s 안에 출발. T_CAP=30s 근거: 이 시점이면 M1은 이미 실패로 보고 M4를 지킨다.
- 위험: T_BLIND 경로에서 실제로는 RED였다면 신호 위반. 그래서 T_BLIND는 "템플릿·넓은 창 모두 실패"일 때만 동작하며, 연습 때 ROI 캘리브레이션 성공률을 MVP-1 게이트로 둔다.
- `traffic_light` YOLO 클래스(선택, MVP-2)는 2차 경로의 후보 제시에만 쓰고 판정에는 쓰지 않는다.

### 5.8 M4 T자 주차 (15/7/0, C1-13)

**주차 좌표**: M1 정지선에서 앞바퀴 위치의 차로 중심 = 원점, x 동쪽, y 북쪽. 1열 칸 중심 x≈{3.15, 3.67, 4.19}(주차 구간선 검출 시 선 + {0.70, 1.22, 1.74}로 재앵커), y=−0.58. 2열 y=−1.20.

**칸 선택**
- MVP-0/1: `default_cell`(파라미터, 기본 가운데 1열).
- MVP-2: M4_SCAN에서 LiDAR 점유 판정. 셀 내부(0.06 축소) 히트/관측프레임 ≥2 → 점유. 우선순위 (1) 비어 있고 양옆 점유 (2) 비어 있는 칸 중 가운데에 가까운 것 (3) default_cell.
- 2열 지정 가능성: 주최 측 질의. `cell_row` 파라미터로 진입 거리 0.58 + 0.62·(row−1).

**정렬**: 목표 x_c − x_rc(회전 중심 오프셋, 실측). StopLineController와 같은 감속 프로파일, |e_x|<0.02. LiDAR로 양옆 LIMO 마주 보는 면이 보이면 보정(가중 0.5, 단면 폭 실측값으로 보정).

**회전**: ψ_goal = ψ_seg(4) − π/2. `ω = clamp(2.0·e_ψ, ±0.6)`, |e_ψ|<0.05에서 최소 |ω| 0.15. |e_ψ|<2° 0.3s 유지. 회전 중 s 적분 안 함. 회전 반경(반대각) √(0.161²+0.110²)=0.195 < 차로 반폭 0.25.

**진입 센터링 (C1-13)**
1순위: 카메라 BEV에서 칸의 흰 세로선 2줄(wline, 진행 방향, 간격 0.48~0.54) → 중앙 y 오차 e_cam, 각도 θ_cam.
2순위: LiDAR ±90° 부근 양옆 LIMO 거리 차.
3순위: IMU 헤딩 유지.
```python
omega = 2.0*wrap(psi_goal - psi) + (1.5*e_cam + 0.5*theta_cam if cam_ok else 0.8*(dL - dR)/2 if lidar_ok else 0)
v = 0.10 if remaining > 0.05 else 0.05
stop when remaining <= 0.005 or proximity_box(M4)
```
- 여유: 칸 안쪽 480×580 vs 차체 220×322 → 좌우 130, 앞뒤 129mm. 목표 허용 ±50mm.

---

## 6. 임계값 표

| 파라미터 | 초기값 | 근거 | 튜닝 |
|---|---|---|---|
| v_base | 0.35 | 규정 권고 0.3~0.4 | ○ |
| v_corner | 0.25 | 코너 정점 da 저하, 미션선 인접 | ○ |
| v M5/M6 | 0.15 | ≤0.2, base의 43% | — |
| v M1 접근 | 0.18 | "천천히" 구간 ≤0.2 | — |
| v M7 / M8 / M4 | 0.15 / 0.12 / 0.15 | 장애물 근접 | ○ |
| FPS 속도 상한 | 0.035·FPS | 프레임당 3.5cm | ○ |
| W (차로 중심 간격) | 0.52 | 도면 500+20, 규정 550과 불일치 | ○ 실측 |
| 코너 중심선 r | 0.60 | 비동심 호 계산 (C1-04) | ○ |
| da 폭 | [0.38, 0.68+0.12·min(1,|κ|/1.6)], 코너 창 0.85 | 정점 폭 0.756 | ○ |
| ll 단측 오프셋 | 안쪽 W/2, 바깥 0.35(코너) | 안쪽 바퀴 여유 0.15 | ○ |
| L_d | 0.25+0.8v ∈[0.35,0.65] | BEV 1.3m | ○ |
| |ω|max | 1.2 (M7 0.9, 회전 0.6) | 차동 안전 범위 추정 | ○ |
| 예측경로 | 0.6s / 0.25m | 6프레임 | ○ |
| 재획득 | 1.5s 정지 → 5s 대기 → 0.08 진행 | 15초 규칙 | ○ |
| cmd stale | 0.25s | 20Hz 5주기 | — |
| 정상 감속 한계 | 1.0 m/s² | 미끄럼·피치 억제 | ○ |
| 흰선 V/S | V≥max(170,P92), S≤60 | 노란선 배제 | ○ |
| 흰선 연속폭/두께 | ≥60% of 0.44 / 2~7cm | 글자·마름모 배제 | ○ |
| 횡단보도 쌍 간격 | 0.48~0.62 | 도면 0.54~0.57 | ○ |
| 정지 측정 최대거리 | 0.70 | BEV 피치 오차 ∝d² | ○ |
| 게이트 첫/이후/비대칭 | 0.25 / 0.15 / +0.30 | 반대편 선 0.54 뒤 | ○ |
| 측정 가중 | 1/d² | C1-03 | — |
| V_APPROACH / V_CREEP | 0.12 / 0.05 | 정속 측정, 오버런 5mm | ○ |
| STOP_BIAS | r_w/2 | 기준점 해석 중간값 | ○ 질의·20회 시험 |
| 완전정지 | cmd=0 후 (|v|<0.01 0.3s) or 0.6s | C1-17 | ○ |
| M3 대기 | 3.5s | 3초 이상, 15초 이내 | — |
| M1 최소정지 / GO | 1.0s / 6중 4 | 정지 인정, 모니터 억제 | ○ |
| T_BLIND / T_CAP | 10s / 30s | 15초 규칙 / M4 보존 | ○ |
| TL 탐색창 / 템플릿 임계 | ±60px / 0.6 | ±5cm·±3° 이동 52px | ○ |
| 램프 lit 비율 | ≥1.8× (Hue 불일치 시 2.5×) | 위치 우선 판정 | ○ |
| M6 ψ_ref | ψ_A, ψ_B 가중 (차 4° 초과 시 ψ_A) | C1-14 | ○ |
| M6 게인 | K_ψ 1.5, K_y 0.8, |ω|≤0.4 | 반폭 여유 0.115 | ○ |
| M5 해제 | 피치 2회+0.4m or 코너 창 | C1-09 | ○ |
| M7 D_TRIG / D_TIGHT | 0.75 / 0.50 | 45°에서 0.35m 진행 후 측면 0.26 확보 | ○ 시뮬 |
| M7 θ_max | 45° (근접 60°) | ω 0.9, R 0.17 | ○ |
| M7 K_LAT / K_PSI | 3.0 / 2.5 | 포화형 원호-직선-원호 | ○ |
| 범퍼 여유 앞/뒤 | 0.08 / 0.08 | 실측 + 여유 | ○ |
| LIMO 길이 보정 | +0.33 | 0.322 | — |
| M2 투표 | Σ≥3.0, 비 3배, 반감기 3s, 박스 ≥12px | 가시거리 3.7m | ○ |
| M2 lock | x_hex − 1.2 | 변경 1회 + 여유 | ○ |
| M8 R_INFL | R_cone_base + 0.11 + 0.03 | 바닥 반경 기준 | ○ 실측 |
| M8 원호 | κ∈[−3,3] 0.15 간격, 길이 1.0 | | ○ |
| M8 종료 | 마지막 콘 & x≥1.85 / 흰선 x≥1.7 / x≥2.10 | 종료선 0.07 뒤 코너 | ○ |
| M4 회전 종료 | |e_ψ|<2° 0.3s | 0.58m에서 2cm | — |
| 근접 박스 | §2.4 표 | 앞범퍼 기준 | ○ 단위 시험 |

---

## 7. 범위와 MVP 단계 (C1-10)

### 7.1 MVP-0 (YOLO 없음, 1주차 목표)
- 포함: cmd_guard, seg_node, lane_geometry(BEV·중심선·흰선 검출), 상태기계 전체(지도/odom 전환), 차로추종 + 폴백, M5/M6 속도·헤딩, M3/M1 **지도 위치 정지**(흰선 보정은 로그만), M1 = 정지 후 T_BLIND 발진, M7 = 가운데 차로 진입 후 DEFAULT_FORK 쪽으로 x=0.4에서 1회 변경(장애물 없을 때만 의미, 근접 박스로 보호), M8 = 차로추종 0.12, M4 = default_cell open-loop(정렬·회전·직진).
- 첫날 체크리스트: 카메라 해상도·비율, `/imu` 피치·yaw 존재, LiDAR 각도 부호·장착 위치(상자 놓고 확인), base_link 치수(x_bumper, x_fw, r_w), seg FPS(TensorRT), 정지 중 odom 속도 잡음.
- 보정 주행: 수동 조이스틱 1바퀴 × 3회, 흰선 이벤트·s·ψ_cum 로그 → `anchors.yaml` 생성.
- **합격 게이트**: 장애물·콘 없는 트랙에서 3회 연속 완주, 차로 이탈 ≤1, 비상정지 단위 시험 통과, cmd 끊김 시 0.3s 내 정지 확인.

### 7.2 MVP-1
- 흰선 정밀정지(M3/M1), M1 ROI-HSV 판정 + 2단계 타임아웃, M7 규칙 회피 + 회랑 필터, M8 원호 평가, M6 ψ_B 가중.
- **합격 게이트**: 정지 20회 σ≤2cm·최대 ≤4cm, M7 시뮬 200배치 접촉 0 / 목표 차로 ≥95% + 실차 5배치 접촉 0, M8 실차 3배치 전도 0, M1 ROI 판정 정확도(신호 전환 30회) ≥97%·오발진 0.

### 7.3 MVP-2
- YOLO(`fork_a`, `fork_b`, 선택 `traffic_light`), M2 투표, M4 LiDAR 칸 선택, 칸선 센터링.
- **합격 게이트**: 표지판 A/B 각 10회 정답률 ≥95%, M4 15점 10회 중 9회.

### 7.4 삭감 순서 (시간이 부족하면 위에서부터 버림)
1. M4 LiDAR 칸 선택 → default_cell.
2. M2 YOLO → DEFAULT_FORK(기대 5점).
3. M7 회랑 위치 필터의 선 보정 → odom만.
4. M8 원호 평가 → 차로추종 + 근접 박스.
5. M6 ψ_B → ψ_A만.
- 버리지 않는 것: cmd_guard, 근접 박스, 차로추종 폴백, 정밀정지(M3+M1 25점), M1 발진 타임아웃.

### 7.5 YOLO 클래스 축소
- 유지: `fork_a`, `fork_b`. 선택: `traffic_light`(TL 2차 경로 후보용).
- 삭제: `sign_slow`, `sign_pedestrian`, `sign_parking`, `limo`, `cone`, `tl_red/yellow/green`. 결정에 쓰이지 않거나 다른 수단(지도, LiDAR, ROI-HSV)이 있다.
- YOLO는 s ∈ [M3 발진, 섬 앞 끝]에서만 실행(GPU를 seg에 양보).

### 7.6 패키지
```
autorace_msgs/            LaneState.msg, RaceState.msg
autorace_perception/      seg_node.py, yolo_node.py, lane_geometry_node.py, bev.py, hline.py, lane_io.py
autorace_control/         race_controller.py, localization.py, states/*.py, pure_pursuit.py, stopline.py,
                          lateral.py(M7·M2), corridor.py, obstacles.py, cone_arc.py, traffic_light.py,
                          parking.py, safety.py, cmd_guard_node.py
tools/                    calib_bev.py, calib_tl_roi.py, make_anchors.py, sim_m7.py
config/                   bev_H.yaml, anchors.yaml, tl_roi.yaml, params.yaml
launch/                   race.launch.py (start_state, start_s, default_fork, default_cell)
```

---

## 8. 위험 요소와 폴백

| 위험 | 영향 | 대응 |
|---|---|---|
| 카메라 비율·화각 불일치 | 전체 인식 저하 | 1280×720 실행, 불가 시 크롭 + 재검증 |
| seg FPS 부족 | 지연·이탈 | YOLO 구간 한정, 지연 보상, v≤0.035·FPS |
| 코너 정점 da 폭 0.756 | da 폐기 → 이탈 | 코너 창 폭 상한 0.85, 안쪽 경계 기준 W/2, 피드포워드 r=0.60 |
| 미션선-코너 인접(M6·M7·M8) | 상태 전환이 코너 안에서 일어남 | 코너 창 v=0.25, M8 정렬·복귀 블렌딩 |
| 3차선·합류 da 붕괴 | M7·M2 이탈 | da 금지 구간, ll 안쪽 경계 + 회랑 필터 |
| 정차 LIMO 가림 | 막다른 차로 | 정적 누적 지도, HOLD 3s 후 최장 자유 차로 |
| M2 결정 지연·교체 | 반대 진입 | 결정 전 가운데 유지, 감쇠 투표, 1회 변경 가능할 때만 뒤집기 |
| 흰선 오연관(반대편 선) | 정지선 초과 | 쌍 패턴, 비대칭 게이트, 근거리 가중 |
| 판정 기준점 해석 | ±5cm 초과 | 질의, r_w/2 바이어스, 20회 보정 |
| 모니터 녹색 그래픽 | 오발진 | 템플릿 ROI ±60px 밖 폐기, 위치 기반 램프 판정, 깊이 게이트 |
| 녹색 Hue 번짐 | 무한 대기 | 위치 기반 판정 + T_CAP 30s |
| 신호등 위치 변경(III-가) | ROI 실패 | 넓은 창 + 깊이 2차 경로, 실패 시 T_BLIND |
| 콘 바닥 접촉 | 전도 −1 | 바닥 반경 기준 팽창, 원호 여유 항 |
| 근접 박스 사각 | 접촉 | 범퍼 기준 박스, d_blind 실측, 단위 시험 |
| IMU 피치 없음 | M5 조기 해제 | 코너 창까지 서행 유지 |
| odom 미끄럼(회전·방지턱) | s 오차 | 회전 중 미적분, 앵커 재정렬 |
| 정지 판정 지연(odom 잡음) | M3 타이머 지연 | 0.6s 시간 폴백 |
| 프로세스 중단 | 폭주 | cmd_guard stale 정지 + MCU 자체 정지 |

---

## 9. 주최 측 질의 목록 (우선순위)
1. 정지선 판정: 앞바퀴의 어느 점(접지점/타이어 앞끝)과 정지선의 어디(근단/중앙)를 비교하는가.
2. 갈림길 표지판 위치·높이·판면 크기·디자인(문자형인지 화살표형인지).
3. 신호등 위치(정지선 기준), 램프 배열, 광고 모니터 위치. 경기 중 위치 변경 여부.
4. 주차 "지정 구역" 지정 방식(빈칸 = 지정인지, 2열 가능성).
5. 방지턱 위치, 라바콘 규격(바닥 지름)과 배치 형태, 정차 LIMO 7대 배치 규칙.
6. 실물 매트 차로 폭(500/520/550).
