# Round 3 계획 (Planner): Autorace 2026 LIMO Pro 제어 로직 — 개정 완결본

근거 자료: 규정집(10-08, 우선), 미션 초안(9-28), `2026Track 도면.pdf` 치수선, DXF ARC(`tools/dxf_arcs.py`: 코너 안쪽 R≈600·바깥 R≈670 비동심, 중심 0.706m 어긋남, 바깥 R1397 볼록 호), 레포 README·LIMO_DEPLOY_NOTES·몽타주.
이번 라운드 원칙: **범위를 줄인다.** 새로 넣는 것마다 무엇을 빼는지 §0.3에 짝지어 적었다.
공통 기호: f≈449px(640폭, FOV 71°), 차체 322×220(반길이 a=0.161, 반폭 b=0.110), W=차로 중심 간격(초기 0.52, 실측 필요).

---

## 0. 비판 대응

### 0.1 C1 잔여 항목 (라운드 2 검증에서 "부분")

| ID | 판정 | 이번 대응 |
|---|---|---|
| C1-02 | 수용 | 2차 경로(넓은 창 + 깊이)를 **삭제**. 템플릿 실패 = "신호등 불확실" → 시간 발진만 허용 (§5.7) |
| C1-03 | 수용 | 가감속 프레임 판정을 명령 속도 변화로 (C2-09), 게이트 σ_s 연동 (§5.0) |
| C1-04 | 수용 | 고정 상한 0.85와 "넓은 da면 안쪽 + W/2" 규칙 삭제 → ll 안쪽 선 1순위 + 코너 진행각 기반 기대폭 w_exp(φ) (§4.2) |
| C1-05 | 수용 | 진입 정렬 별도 구간 삭제 → 원호 비용항 (§5.6) |
| C1-06 | 수용 | 원호 평가에 콘 사이성 제약 (§5.6) |
| C1-07 | 수용 | 회전 footprint 기반 기동 가능성 검사로 거리 계산 대체, 후진 탈출, 통과 가능성 판정이 있는 시뮬 (§5.4) |
| C1-10 | 수용 | MVP-0a/0b 분할, 공수표, 70% 규칙 (§7) |
| C1-11 | 수용 | M8 박스 하한에 (R_base − R_scan) 반영 (§2.4) |
| C1-12 | 수용 | 쌍 패턴 확인 시 게이트 ±0.8, 단일선은 σ_s 게이트 + 비대칭 (§5.0) |

### 0.2 C2 전 항목

| ID | 심각도 | 판정 | 대응 요지 |
|---|---|---|---|
| C2-01 | 중대 | **수용** | M7/M2 종료 시 `s ← s_L5 + x_c`, M8 종료 시 `s ← s_L8 + x_c`. 코너 판정 = CRUISE 상태 AND s창 AND (헤딩 진행 ≥10° OR ll 곡률 ≥0.8). 피드포워드 우회전은 이 조건일 때만 (§3.1, §4.4) |
| C2-02 | 중대 | **수용** | `σ_s = 0.03 + 0.03·(마지막 앵커 이후 거리)`, 단일선 게이트 `clamp(3σ_s, 0.15, 0.8)` + 비대칭, 쌍 확인 시 ±0.8 확정. 앵커 누락 주입 시험 (§5.0) |
| C2-03 | 중대 | **수용** | 회전 footprint 반폭 0.192 반영, `lane_clear_alongside`를 전방 시뮬 기반 `maneuver_feasible()`로 교체(같은 함수를 시뮬 통과 가능성 판정에 재사용), HOLD 교착 → 0.25m 후진 탈출(최대 2회), 7대 배치 규칙 질의 1순위 (§5.4, §9) |
| C2-04 | 중대 | **수용** | 템플릿 램프 마스킹(TM_CCORR_NORMED + mask), 탐색창 = 20회 정지 실측 최대 이동 + 15px(초기값은 올바른 식으로 재계산), 줄자 측정 기반 ROI 투영 모드 (§5.7) |
| C2-05 | 중대 | **수용** | `v_slow = min(0.15, 0.5·v_base_eff)`, START_STRAIGHT만 FPS 상한 하한 0.30, 첫날 합격선 seg 단독 FPS ≥9 (§4.5, §5.1, §7) |
| C2-06 | 중대 | **수용 (수정)** | w_exp를 s 대신 **코너 진행각 φ**의 함수로 둔다. s는 ±0.3 불확실하지만 IMU 헤딩은 정확하기 때문. ll 안쪽 선 1순위, da 경계는 ll과 ±0.05 일치하거나 |폭−w_exp|<0.10일 때만 (§4.2) |
| C2-07 | 중대 | **수용** | 사이성 제약, 정렬 비용항, 원호 길이 `min(1.0, (π/2)/|κ|)`, 격자 밖 = 여유 0.10, 박스 하한 보정 (§5.6) |
| C2-08 | 중대 | **수용** | MVP-0a(3일)/0b, 공수표, 삭감 1순위에 TL 2차 경로·깊이·레이캐스트·회랑 선 보정 필터. 이번 라운드에 이미 삭제. MVP-0 게이트 문구를 "파이프라인 확인, 점수 아님"으로 (§7) |
| C2-09 | 경미 | **수용** | 측정 폐기 판정 = `|Δv_cmd|/dt > 0.05` 또는 cmd_guard 램프 중 (§5.0) |
| C2-10 | 경미 | **수용** | seen = 1차 매칭 + 램프 1개 점등이 연속 5프레임 (§5.7) |
| C2-11 | 경미 | **수용** | M3 발진 후 헤딩유지를 정지선 + 0.60(횡단보도 끝)까지, 이후 코너 피드포워드와 seg 경로 conf 블렌딩 (§5.3) |
| C2-12 | 경미 | **수용** | M6 e_y = ll 양쪽 경계 중앙(거울 대칭), da는 보조 (§5.2) |
| C2-13 | 경미 | **수용** | 0.34 / 0.44(범퍼 기준) / 정착 0.75 / 창 계산식 정정 반영 |

반박 없음. C2-06만 기대폭의 독립변수를 s에서 φ로 바꿔 받았다(근거: s 불확실도 문제가 C2-01·C2-02에서 이미 지적됨).

### 0.3 이번 라운드 추가·삭제 짝

| 추가 | 대신 삭제 |
|---|---|
| `maneuver_feasible()` 전방 footprint 시뮬 (M7) | `lane_clear_alongside`, D_TIGHT 분기, "HOLD 3s 후 강제 60°", DP 잔재 |
| M7 후진 탈출 | 강제 60° 변경 |
| 시뮬 통과 가능성 판정 (위 함수 재사용) | 시뮬 레이캐스트 가림 모델 |
| σ_s 게이트 | 고정 게이트 3종(0.25/0.15/pair 분기) |
| w_exp(φ) | 코너 da 상한 0.85, DA_IN 규칙, 곡률 연동 상한식 |
| M8 사이성 제약 + 정렬 비용항 | M8 진입 정렬 구간, 콘 지도 odom 누적(→ 최근 3스캔 합집합) |
| TL 램프 마스크, 줄자 ROI 투영 | TL 2차 경로(넓은 창), 깊이 게이트, `traffic_light` YOLO 클래스 |
| — | M7 회랑 선 보정 필터(wline): MVP-2 선택 항목으로 강등 |
| — | `autorace_msgs` 커스텀 패키지 → `Float32MultiArray` + `lane_io.py` 인덱스 상수, RaceState는 `std_msgs/String`(JSON) |

---

## 1. 트랙 해석

### 1.1 사실
- 좌표 `(X,Y)` mm: 좌상단 원점, X 오른쪽, Y 아래. `s`(m): 체커기 = 0.
- 코스는 "6"자 선형: 상단 바깥 차로 출발 → 우측 → 하단(3차선·섬) → 좌측 → 안쪽 상단 차로 → 주차장 앞에서 끝.
- 차로: 선 안쪽 500 + 선폭 20(도면). 규정 550과 불일치 → W 실측 전까지 튜닝값.
- 코너(4곳, 모두 시계방향): 안쪽 R≈600·바깥 R≈670 비동심. 45° 정점 폭 ≈0.756, 진입·출구 ≈0.52 + 바깥 볼록 호. 중심선 근사 r≈0.60.
- M6 지그재그: 거울 대칭(폭 450~690, 중심선 직선), 길이 1677. 끝 0.20m 뒤 M3 정지선(40), 횡단보도 570, 횡단보도 끝에서 우하단 코너 시작까지 약 0.16m.
- M7: 진입선(X=8652)은 가운데 차로만 가로지름. 바깥 차로는 사다리꼴로 진입선 뒤 약 0.5m부터 완전 폭. 섬 X 4260→2520(진입선 기준 x_hex ≈4.39~6.13). 서쪽 진행 기준 왼쪽(남) = A, 오른쪽(북) = B. 합류(45°) X≈1960.
- M8: 좌측 차로 2060, 시작선은 좌하단 코너 끝 약 0.06m 뒤, 종료선은 좌상단 코너 시작 약 0.07m 앞.
- M1: 시작선(X≈2283) → 0.88 → 정지선(30) → 횡단보도 510 → 선 → 1.837 → 흰 선(X≈5650).
- M4: 1열 칸 중심 X≈6350/6870/7390, 차로 중심 남쪽 0.58m, 칸 안쪽 480×580.

### 1.2 경로 지도 (초기값 → MVP-0b 보정 주행으로 `anchors.yaml` 덮어씀)

| id | 이름 | s_nom | 기준 헤딩 | 이벤트 |
|---|---|---:|---|---|
| L0 | 체커기 | 0.0 | ψ_top | 출발 |
| L1 | M5 시작선 | 1.5 | ψ_top | 흰선 |
| C1 | 우상단 코너 | 7.5~9.0 | → −90° | 코너 판정(§3.1) |
| L2 | M6 시작선 | 9.1 | −90° | 흰선 |
| L4 | M3 정지선 | 11.0 | −90° | 흰선 + 쌍 |
| C2 | 우하단 코너 | 11.6~13.3 | → −180° | |
| L5 | M7 진입선 | 13.3 | −180° | 흰선 |
| L7 | 합류 끝 | 20.1 | −180° | 회랑 x |
| C3 | 좌하단 코너 | 20.3~22.0 | → −270° | |
| L8 | M8 시작선 | 22.0 | −270° | 흰선 |
| L9 | M8 종료선 | 24.1 | −270° | 흰선 |
| C4 | 좌상단 코너 | 24.1~25.6 | → −360° | |
| L10 | M1 시작선 | 26.5 | −360° | 흰선 |
| L11 | M1 정지선 | 27.4 | −360° | 흰선 + 쌍 |
| L12 | 주차 구간선 | 29.8 | −360° | 흰선 |

총 약 32m. 평균 0.25m/s로 약 130s + 대기. 10분 제한 여유가 커서 **점수 > 시간**.

---

## 2. 아키텍처

### 2.1 노드 (4개, 커스텀 msg 없음)
```
/camera/color/image_raw ─┬─> seg_node (TRT TwinLiteNet+ L) ─> /perception/seg_mask (mono8 640x360, bit0 da bit1 ll, stamp=원본)
                         ├─> lane_geometry_node ─> /perception/lane (Float32MultiArray, lane_io.py 규격)
                         └─> yolo_node (MVP-2, fork_a/fork_b, s∈[M3 발진, 섬 앞]) ─> /perception/fork (Float32MultiArray: [stamp, cls, score, h_px, bottom_row]*)
/scan,/odom,/imu ─> race_controller (상태기계 + 미션 제어기 + LiDAR 유틸 + TL 판정기[M1 정지 중에만 이미지 구독])
race_controller ─> /race/cmd_vel_raw(20Hz), /race/safety_ok(Bool), /race/state(String JSON)
cmd_guard_node ─> /cmd_vel (20Hz)
```
- 카메라 비율: 학습은 1280×720(16:9) → 640×360. 주행 카메라를 16:9로 띄우는 것이 MVP-0a 첫날 1순위, 불가하면 640×480 중앙 크롭 후 bag으로 검증.

### 2.2 `/perception/lane` 규격 (`lane_io.py`)
MVP-0에서 쓰는 것만 둔다.
```
idx 0  stamp_sec (float64를 두 칸: 0 sec, 1 nanosec)
idx 2  confidence
idx 3  source (0 NONE 1 DA 2 LL_BOTH 3 LL_INNER 4 LL_OUTER)
idx 4  hline_x_near (base_link x, 없으면 -1)
idx 5  hline_conf
idx 6  crosswalk_pair (0/1)
idx 7  ll_curvature
idx 8  n_path
idx 9.. path (x0,y0,x1,y1,...)  base_link, 이미지 시점
(MVP-2 확장: 칸 세로선 e_cam, θ_cam 2칸을 뒤에 추가)
```

### 2.3 cmd_guard_node
1. raw 0.25s 끊김 → 1.0m/s² 감속으로 0.
2. `/race/estop` True 또는 `safety_ok` False/0.3s 끊김 → 즉시 0.
3. |v|≤0.40, |ω|≤1.2. pivot 모드(state JSON 플래그) v=0, |ω|≤0.8. **후진 모드**(M7 탈출) v∈[−0.06, 0].
4. 가속 ≤0.6m/s², 정상 감속 ≤1.0m/s². 램프 중 여부를 `/race/guard_ramping`(Bool)로 알림(정지선 측정 폐기 판정용).

### 2.4 비상정지 (앞범퍼 기준)
- 첫날 실측: `x_bumper`(≈+0.161), `x_fw`, `r_w`, LiDAR 위치·yaw, 범퍼 앞 LiDAR 사각 `d_blind`, 콘 바닥 반경 `R_base`와 스캔 높이 단면 반경 `R_scan`.

| 상황 | x 범위 (base_link) | |y| | 동작 |
|---|---|---|---|
| 일반 | [x_bumper, x_bumper+0.12] | <0.13 | 즉시 정지 |
| M7 | [x_bumper, x_bumper+0.10] | <0.13 | 정지 → 기동 재평가 → 후진 탈출 |
| M8 | [x_bumper, x_bumper+0.06+(R_base−R_scan)] | <0.12+(R_base−R_scan) | 정지 → 원호 재평가 0.06m/s |
| M4 진입 | [x_bumper, x_bumper+0.08] | <0.12 | 정지 = 진입 종료 |

- 점 ≥2개일 때 발동. `d_blind`가 하한보다 크면 하한을 d_blind로 두고 위험으로 기록.
- 근접 정지 연속 3s → 미션 제어기에 재평가 이벤트. 영구 정지는 M1 대기와 DONE뿐.
- 단위 시험: 상자를 범퍼 앞 5/10/15cm, 좌우 ±10cm에 놓고 각 프로필 10회. 박스 안 100% 정지, 밖 0%.

### 2.5 지연 보상
odom 1s 링버퍼로 이미지 시점 경로를 현재 base_link로 변환. 20Hz 틱마다 재변환, 최대 0.6s 유효.

---

## 3. 상태기계

### 3.1 위치 추정과 불확실도
- `s`: odom 경로길이 누적(전진 +, 후진 −). 제자리 회전 중 적분 안 함.
- **σ_s 모델**: `σ_s = 0.03 + 0.03·(s − s_last_anchor)`. 앵커를 놓치면 마지막으로 성공한 앵커부터 계속 커진다.
- **재동기화 (C2-01)**
  - 흰선 앵커: 게이트(§5.0) 통과 시 `s ← s_anchor − d_fw`, `s_last_anchor` 갱신.
  - M7/M2 종료: `s ← s_L5 + x_c` (회랑 진행축 투영. 차로변경·합류 사선의 경로길이 부풀림 0.2~0.9m 제거). σ_s는 `0.03 + 0.01·x_c`로 리셋(회랑 x는 직선 투영이라 누적 오차가 작음).
  - M8 종료: `s ← s_L8 + x_c`.
- `ψ_top`: 상단 직선 `ψ_imu + heading_error` 평균(conf>0.7, |κ|<0.3, |ω|<0.2). 직선 구간마다 α=0.05로 갱신. `ψ_seg(k) = ψ_top − k·π/2`. 카메라 yaw 오프셋은 BEV 캘리브레이션 때 직선에서 heading_error 평균 0으로 보정.
- 코너 진행각 `φ = −wrap(ψ − ψ_seg(k))` (시계방향 회전량, 0→π/2).
- 코너 카운터 k: φ > π/4 이면 k+1(M7/M2/M8 상태에서는 동결, 종료 시 재동기화).
- **코너 판정 (C2-01)**: `in_corner = state ∈ CRUISE_* AND s ∈ [창 시작 − 2σ_s, 창 끝 + 2σ_s] AND (φ ≥ 10° OR ll_curvature ≤ −0.8)` 또는 이미 코너 진입 후 φ<80°. 진입 근거 없이 s만으로는 코너로 보지 않는다. M2_BRANCH의 합류 사선은 회랑 제어기가 처리하므로 코너 판정 대상이 아니다.

### 3.2 상태 표

| # | 상태 | 진입 | 동작 | 종료 | MVP |
|---|---|---|---|---|---|
| 0 | IDLE | 부팅 | 0 | /race/start | 0a |
| 1 | START_STRAIGHT | start | 차로추종 0.30 이상 목표, v_base_eff·ψ_top 측정 | 흰선(s∈[0.8,2.3]) OR s≥2.3 | 0b |
| 2 | M5_SLOW | 1 | v_slow | (피치 2회 + 0.4m) OR in_corner(C1) | 0b |
| 3 | CRUISE_TO_M6 | 2 | 차로추종 | k=1 AND (흰선 OR s ≥ s_L2 + 2σ_s) | 0b |
| 4 | M6_ZIGZAG | 3 | 헤딩유지 v_slow, 정지선 측정 | 정지 제어기 접근 단계 | 0b |
| 5 | M3_STOP | 4 | 정밀정지 | 완전정지 | 0b |
| 6 | M3_WAIT | 5 | 0, 3.5s | 발진 | 0b |
| 7 | M3_EXIT | 6 | 헤딩유지 → 정지선+0.60 이후 블렌딩 | k=2 진행 중 φ>10° | 0b |
| 8 | CRUISE_TO_M7 | 7 | 차로추종(코너) | k=2 AND (흰선 OR s≥s_L5+2σ_s) | 0b |
| 9 | M7_AVOID | 8 | 회랑 + 규칙 회피 + M2 투표 | x_c ≥ x_hex_start − 0.15 | 1 |
| 10 | M2_BRANCH | 9 | 선택 차로 → 합류, s 재동기화 | x_c ≥ x_merge+0.3 AND |ψ−ψ_seg(2)|<10° AND da 정상 3프레임 | 0b |
| 11 | CRUISE_TO_M8 | 10 | 차로추종 | k=3 AND (흰선 OR s≥s_L8+2σ_s) | 0b |
| 12 | M8_CONES | 11 | 원호 평가, s 재동기화 | (마지막 콘 통과 AND x_c≥1.85) OR (흰선 AND x_c≥1.7) OR x_c≥2.10 | 1 |
| 13 | CRUISE_TO_M1 | 12 | 차로추종 | k=4 AND (흰선 OR s≥s_L10+2σ_s) | 0b |
| 14 | M1_STOP | 13 | 0.18 → 정밀정지 | 완전정지 | 0b |
| 15 | M1_WAIT | 14 | TL 판정 | GO / T_BLIND / T_CAP | 0b(타이머만) → 1 |
| 16 | M4_ALIGN | 15 | 차로추종 0.15 → 칸 x 정밀정지 | |e_x|<0.02 | 0b |
| 17 | M4_ROTATE | 16 | 제자리 −90° | |e_ψ|<2° 0.3s | 0b |
| 18 | M4_ENTER | 17 | 직진 + 센터링 | 거리 도달 OR M4 박스 | 0b |
| 19 | DONE | 18 | 0 | — | 0b |

- 모든 상태: 이벤트는 `s ∈ [s_nom − max(0.8, 3σ_s), …]` 이후만 인정, `s > s_nom + max(1.0, 3σ_s)`면 강제 전환.
- 재출발 대비 launch 인자 `start_state`, `start_s`, `default_fork`, `default_cell`.
- M4_SCAN(LiDAR 칸 선택) 상태는 이번 라운드에서 뺐다(§7 삭감 1번이 이미 적용된 상태로 설계). 목표 칸은 `default_cell` 파라미터. 질의 답(§9-4)에 따라 MVP-2에서 되살릴지 정한다.

### 3.3 메인 루프
```python
def tick(self):                                   # 20 Hz
    pose = self.odom_buf.latest()
    self.loc.update(pose, self.imu)               # s, σ_s, φ, k, in_corner
    lane = self.lane_tracker.current(pose)
    st = self.states[self.state]
    cmd = st.step(self.ctx, lane, self.scan, pose)
    ok = self.safety.check(self.scan, st.box_profile)
    if not ok: st.on_proximity_stop(self.ctx)
    nxt = st.transition(self.ctx, lane, pose) or self.loc.force_next(st)
    if nxt: self.switch(nxt, pose)
    cmd.v = min(cmd.v, self.zone_vmax(), self.v_fps_cap(st))
    self.pub(cmd, ok)
```

---

## 4. 차선 추종

### 4.1 BEV
- 바닥 50mm 격자로 이미지 점 ≥8 ↔ 바닥 좌표 → `findHomography(RANSAC)`. 마스크용 H, 원본 컬러용 H_full.
- BEV x∈[0.10,1.30], y∈[−0.60,0.60], 1cm/px. `X_MIN_VISIBLE` 실측.
- 방지턱 통과 중 조향 게인 50%, 흰선 이벤트 무시.

### 4.2 중심선 추출 (C2-06)
```python
def w_exp(phi):                       # 코너 진행각(rad) → 기대 차로 폭(선 안쪽 간격 + 선폭)
    return W + (0.756 - W) * sin(2*clamp(phi, 0, pi/2))      # 0°·90°에서 W, 45°에서 0.756 (bag으로 보정)

def extract_centerline(da, ll, pred, ctx):
    pts = []
    for x in arange(0.25, 1.06, 0.05):
        yp = pred.y(x) if pred else 0.0
        phi_x = ctx.phi + x * abs(pred.kappa) if ctx.in_corner and pred else (ctx.phi if ctx.in_corner else 0.0)
        we = w_exp(phi_x) if ctx.in_corner else W
        y_in, y_out = nearest_ll_inner_outer(ll, x, yp, turn_dir=-1, max_d=0.50)   # 모든 코너 시계방향: 오른쪽이 안쪽
        run = da_run_near(da, x, yp) if ctx.da_enabled else None
        # 1순위: ll 안쪽 선
        if y_in is not None:
            if run and abs(run.right - y_in) <= 0.05 and abs(run.width - we) < 0.10:
                pts.append((x, run.mid, 1.0))                  # da와 ll이 일치
            else:
                pts.append((x, y_in + we/2, 0.8))              # 안쪽 선에서 기대폭의 절반
            continue
        # 2순위: da (폭이 기대폭과 맞을 때만)
        if run and abs(run.width - we) < 0.10:
            pts.append((x, run.mid, 0.7)); continue
        # 3순위: ll 바깥 선
        if y_out is not None:
            pts.append((x, y_out - we/2, 0.5))
    if len(pts) < 5: return None
    a, b, c, inl = ransac_poly2(pts, iters=30, tol=0.03)
    conf = len(inl)/17 * mean_w(inl)
    if pred and abs(c - pred.c) > 0.12: conf *= 0.3
    return Lane(a, b, c, conf)
```
- 좌표: y 왼쪽 +. 안쪽(오른쪽) 선 y_in에서 왼쪽으로 we/2가 중심.
- 직선부는 φ=0 → we=W. 안쪽 바퀴 여유 = we/2 − 0.11 ≥ 0.15.
- 안쪽으로 새는 da는 "ll 안쪽 선과 ±0.05 일치" 조건에서 걸러진다. ll 안쪽 선도 없고 da 폭이 기대폭과 다르면 da를 버리고 바깥 선으로 간다.

### 4.3 da 사용 금지 구간
M7 진입선 0.5m 전 ~ M2_BRANCH 종료(da 정상 3프레임), M8 전 구간.

### 4.4 조향과 폴백
- Pure Pursuit: `L_d = clamp(0.25+0.8v, 0.35, 0.65)`, `ω = 2v·y_L/L_d²`, |ω|≤1.2, dω/dt≤3.0.
- 폴백
  1. conf≥0.5: 현재 경로.
  2. 0.2~0.5: 현재·예측 가중 평균, v≤0.22.
  3. <0.2: 예측 경로 0.6s/0.25m, v≤0.18.
  4. 그 뒤: **in_corner(§3.1 증거 조건 포함)일 때만** `ω = −v/0.60`, 아니면 `ω = 1.5·wrap(ψ_seg − ψ)`. v=0.12.
  5. 1.5s 지속 → 정지, 재획득 대기 5s.
  6. 5s 후 4번으로 v=0.08 진행, 재획득(conf≥0.5 3프레임) 시 복귀.

### 4.5 속도
```
v_base = 0.35
v = v_base
if in_corner: v = min(v, 0.25)
v = min(v, conf_cap(conf))            # 0.35 / 0.22 / 0.18 / 0.12
v = min(v, zone_vmax)                 # M5·M6: v_slow, M1 접근 0.18, M7 0.15, M8 0.12, M4 0.15
v = min(v, max(0.035*FPS_seg, 0.30) if state == START_STRAIGHT else 0.035*FPS_seg)
v = min(v, v_stopline)
v_base_eff = START_STRAIGHT 후반 0.8m의 odom 평균 속도
v_slow = min(0.15, 0.5 * v_base_eff)  # "기본 속도의 1/2 수준" 유지 (C2-05)
```
- seg 단독 FPS ≥9가 MVP-0a 첫날 합격선(0.035·9 = 0.315 → 기본 0.3 이상 확보). 미달이면 인식 레포 담당과 모델·입력 크기 협의가 최우선 과제가 된다.

---

## 5. 미션 로직

### 5.0 흰 가로선과 정밀 정지 (M3·M1, 25점)

**기준점**: 주최 측 질의 1순위(앞바퀴 어느 점 vs 정지선 어디). 답이 없으면 `STOP_BIAS = r_w/2`(접지점이 근단보다 r_w/2 앞). 20회 시험 평균으로 재보정.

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
        seg = wb[i, col(yc+0.22):col(yc-0.22)]
        if longest_run(seg) >= 0.60*len(seg):
            band = grow_band(wb, i, yc)
            if 2 <= band.rows <= 7 and abs(band.theta) < radians(20):
                lines.append(band); skip_rows(band)
    pair = (len(lines) >= 2 and 0.48 <= lines[1].x_near - lines[0].x_near <= 0.62
            and count_longitudinal_bars(wb, lines[0], lines[1], min_len=0.08) >= 2)
    return lines[:3], pair
```

**정지 제어기 (C2-02, C2-09)**
```python
class StopLineController:
    D_MAX_MEAS = 0.70; FAR_REJECT = 0.30
    V_APPROACH = 0.12; V_CREEP = 0.05; A_BRAKE = 0.25; D_DONE = 0.006

    def enter(self, s_map_line):
        self.s_line = s_map_line; self.w_sum = 0.0; self.locked = False
        self.confirmed_by_pair = False; self.t_zero = None

    def gate(self, loc):
        if self.confirmed_by_pair: return 0.15                 # 쌍으로 확정된 뒤 추적 게이트
        g = clamp(3*loc.sigma_s, 0.15, 0.80)
        return g if self.w_sum == 0 else min(g, 0.15)

    def on_lines(self, lines, pair, loc, cmd_changing, guard_ramping):
        if self.locked or cmd_changing or guard_ramping or not lines: return   # 명령 기반 폐기
        ln = lines[0]
        d = ln.x_near - X_FW
        if d > self.D_MAX_MEAS or ln.x_near < X_MIN_VISIBLE + 0.03: return
        s_meas = loc.s + d
        innov = s_meas - self.s_line
        if pair and abs(innov) <= 0.80:
            # 횡단보도 쌍: 근단선이 정지선임이 패턴으로 확정 → 지도 예측을 버리고 재시작
            if not self.confirmed_by_pair:
                self.s_line = s_meas; self.w_sum = 1/max(d, 0.2)**2; self.confirmed_by_pair = True
                return
        else:
            if innov > self.FAR_REJECT and not self.confirmed_by_pair: return   # 단일선: 반대편 선 의심
            if abs(innov) > self.gate(loc): return
        w = 1/max(d, 0.2)**2
        self.s_line = (self.s_line*self.w_sum + s_meas*w)/(self.w_sum + w) if self.w_sum else s_meas
        self.w_sum += w
        if d < 0.35 and self.w_sum >= 12: self.locked = True    # 0.35m 이내 측정 약 1~2개 분량

    def step(self, s_now, v_meas, now):
        d = (self.s_line - STOP_BIAS) - s_now
        if d <= self.D_DONE: v = 0.0
        elif d > 0.70: v = ZONE_V
        else:
            v = min(self.V_APPROACH, sqrt(2*self.A_BRAKE*max(d-0.02, 0)) + self.V_CREEP)
            if d < 0.04: v = self.V_CREEP
        if v == 0.0 and self.t_zero is None: self.t_zero = now
        stopped = self.t_zero is not None and ((abs(v_meas) < 0.01 and still_for(0.3)) or now - self.t_zero > 0.6)
        return v, stopped
```
- `cmd_changing = |Δv_cmd|/dt > 0.05`(race_controller 자신의 명령 기준).
- 쌍 패턴은 정지선이 카메라에 잡히는 거리(d≤0.70)에서 반대편 선(0.54~0.57 뒤)과 함께 보이므로 대부분의 접근에서 한 번은 확인된다. 확인되면 s 오차와 무관하게 확정된다.
- 단일선만 보일 때: 앵커를 놓쳐 σ_s가 커졌으면 게이트도 커진다(최대 0.8). 다만 지도보다 0.30 넘게 먼 단일선은 반대편 선으로 보고 버린다.
- 흰선을 하나도 못 받으면 지도값으로 정지(앵커를 받았다면 ±3cm 수준, 못 받았다면 실패 가능 — 위험 표에 기록).
- 후진 보정 없음.
- 시험(MVP-1 게이트): (a) 정상 20회 σ≤2cm·최대 ≤4cm, (b) s에 +0.4 오프셋 주입 10회(앵커 누락 모사) 모두 ±5cm 이내, (c) 정지선 위 테이프로 가린 채 5회(쌍 미확인 경로).

### 5.1 M5 방지턱 (10점)
- START_STRAIGHT: FPS 상한 하한 0.30으로 기본 속도를 보여 준다(0→0.30 가속 0.5s, 0.08m). 후반 0.8m에서 `v_base_eff` 측정.
- M5 시작선 또는 s≥2.3 → `v_slow = min(0.15, 0.5·v_base_eff)`.
- 해제: (피치 |Δθ|>2° 2회 + 0.4m) OR in_corner(C1). 피치 토픽이 없으면 후자만.
- 멈춤 대응: v_cmd>0인데 0.5s 동안 v<0.02 → 0.20으로 1s.

### 5.2 M6 서행 유도선 (15점)
- 진입: k=1 + M6 시작선. v=v_slow.
- ψ_A = ψ_top − π/2. ψ_B = 진입 후 0.3m 동안 ll 양쪽 경계 중앙선 방향(양쪽 모두 잡힌 프레임만). 가중 w_A=1, w_B=0/1/2(프레임 <3/3~5/≥6). |ψ_A−ψ_B|>4°면 ψ_A만.
- 제어: `ω = 1.5·wrap(ψ_ref − ψ) + 0.8·clamp(LPF(e_y, 0.8s), ±0.08)`, |ω|≤0.4.
- **e_y = ll 양쪽 경계 중앙**(x 0.3~0.9, 거울 대칭이라 중심선이 직선). 양쪽이 안 잡히면 da 중앙(보조), 둘 다 없으면 e_y=0(헤딩만).
- 첫날 bag으로 지그재그에서 ll·da 출력 확인(학습 데이터 포함 여부 미확인).

### 5.3 M3 보행자 표지판 정지 (10점)
- M6 시작선 + 1.0m부터 정지 제어기 측정. `s_map_line = s(M6선) + 0.04 + 1.677 + 0.20`.
- 완전정지 → 3.5s 대기 → 발진. 표지판 인식 안 함.
- M3_EXIT: 정지선 + 0.60(횡단보도 끝)까지 헤딩유지(ψ_A), v=0.15. 이후 곧바로 우하단 코너(약 0.16m 뒤)이므로 `ω = (1−β)·(−v/0.60)·[φ≥10° 또는 seg 곡률 증거] + β·ω_PP`, β = conf(0~1) 블렌딩. conf≥0.5 3프레임이면 CRUISE_TO_M7.

### 5.4 M7 3차선 회피 (10점, 체크포인트 비례)

**회랑 좌표**: 원점 = M7 진입선(흰선 또는 지도)에서 가운데 차로 중심. x 헤딩 = ψ_top − π, y 왼쪽(남, A). 차로 중심 `y_j = j·W`, j∈{+1 A, 0, −1 B}. 위치는 odom 상대 변환 + IMU 헤딩. (선 보정 필터는 MVP-2 선택. 4.4m에서 헤딩 1° 오차면 횡 7.7cm — 실차 시험에서 5cm를 넘으면 그때 넣는다.)

**장애물**: LiDAR 클러스터(eps 0.06, ≥3점)를 회랑 박스로 누적. 박스 = [x_near, max(x_far, x_near+0.33)] × [cy−0.12, cy+0.12](LIMO 반폭 0.11 + 0.01). 정적, 관측 평균, 미관측 시 삭제 안 함.

**차로변경 제어기 (헤딩 포화형)**
```python
def lateral_controller(pose_c, y_target, theta_max):
    psi_des = clamp(3.0*(y_target - pose_c.y), -theta_max, theta_max)
    return clamp(2.5*wrap(psi_des - pose_c.psi), -0.9, 0.9)       # v=0.15 → R_min 0.167
```
- 과감쇠(감쇠비 약 1.18) → 바깥 선 쪽 오버슈트 없음. 45° 기준 0.52 이동 후 5cm 정착까지 진행 약 0.75m.

**기동 가능성 검사 (회전 footprint, C2-03)** — 컨트롤러와 시뮬이 같은 함수를 쓴다.
```python
MARGIN = 0.04
def maneuver_feasible(pose_c, y_target, theta_max, obstacles, x_limit):
    p = pose_c.copy(); v = 0.15; dt = 0.05
    for _ in range(int(1.6/(v*dt))):                       # 최대 1.6m 전방 시뮬
        w = lateral_controller(p, y_target, theta_max)
        p = unicycle_step(p, v, w, dt)
        fp = rect(p.x, p.y, p.psi, a=0.161, b=0.110).inflate(MARGIN)    # 회전된 차체
        if any(fp.intersects(o.box) for o in obstacles): return False
        if fp.max_abs_y() > 1.5*W + 0.25 - 0.02: return False           # 바깥 노란 선
        if p.x > x_limit: return False                                   # 섬 앞
        if abs(p.y - y_target) < 0.05 and abs(p.psi) < radians(5): return True
    return False
```
- 직진 유지도 같은 함수로 검사: `maneuver_feasible(pose, y_cur, ...)`가 거짓이면 현재 차로가 막힌 것.
- 45° 회피 시 필요한 측면 이동은 회전 차체 반폭 0.192 + LIMO 0.11 + 0.04 = 0.34, 범퍼 기준 진행 0.44m(C2-13). 이 수치는 함수가 자동으로 반영하므로 별도 상수 D_TIGHT를 두지 않는다.

**차로 선택 규칙**
```python
D_TRIG = 0.90      # 범퍼→내 차로 장애물 근단. 0.44(45° 회피 필요 진행) + 0.08 + 지연 0.03 = 0.55에 탐색 여유
def m7_step(ctx):
    if ctx.mode == 'REVERSE': return reverse_step(ctx)
    if ctx.changing:
        if settled(ctx): ctx.changing = False
        return lateral_controller(ctx.pose, ctx.y_target, ctx.theta), 0.15
    j = ctx.cur_lane; desired = ctx.fork_lane if ctx.fork_decided else 0
    if ctx.x < 0.25: desired = 0                                  # 사다리꼴 구간
    blocked = front_gap(ctx, j) < D_TRIG
    cands = []
    if blocked or j != desired:
        for n in sorted({j-1, j+1} & {-1, 0, 1}, key=lambda n: (abs(n - desired), -front_gap(ctx, n))):
            for th in (radians(45), radians(60)):
                if maneuver_feasible(ctx.pose, n*W, th, ctx.obs, ctx.x_island_limit(n)):
                    cands.append((n, th)); break
    if cands and (blocked or front_gap(ctx, cands[0][0]) >= 0.9):
        ctx.y_target, ctx.theta = cands[0][0]*W, cands[0][1]; ctx.changing = True
        return lateral_controller(ctx.pose, ctx.y_target, ctx.theta), 0.15
    if blocked:
        if front_gap(ctx, j) > 0.15: return keep_lane(ctx), 0.08        # 접근하며 재평가
        return start_reverse(ctx)                                        # 교착
    return keep_lane(ctx), 0.15
```
- **후진 탈출 (교착)**: v=−0.06으로 0.25m 후진(지나온 경로라 비어 있음. 후방 LiDAR 점이 범퍼 뒤 0.10 안에 있으면 중단), 그 뒤 위 규칙 재평가. 최대 2회. 2회 후에도 가능한 기동이 없으면 "최소 겹침 기동"(겹침 면적 최소 후보, 60°, v=0.08)을 실행한다. 접촉 −1점보다 남은 체크포인트 부분점수(최대 10점 × 비율)가 크다는 판단이며, 이 경로는 로그로 남긴다.
- 섬 처리: `x_island_limit(0) = x_hex_start − 0.20`. x ≥ x_hex_start − 1.2에서 desired가 0이면 default_fork 강제.
- 정지는 근접 박스와 후진 전환뿐이고 3s를 넘지 않는다(15초 규칙).

**시뮬레이터 `tools/sim_m7.py` (레이캐스트 없음)**
- 배치 생성: 3차선 × x∈[0.5, 4.2], LIMO 7대(박스 0.33×0.22, 서로 겹치지 않음).
- **통과 가능성 판정기**: 상태 (x 0.05 격자, 차로, 자세) 위에서 `maneuver_feasible`과 직진 전이만으로 BFS → 섬 앞 x_hex−0.2에서 A 또는 B 차로 도달 가능하면 "통과 가능". 후진 허용 판정도 따로 계산.
- 보고: (1) 통과 불가 배치 비율, (2) 통과 가능 배치에서 컨트롤러 성공률(접촉 0, 목표 차로 도달), (3) 후진 사용 횟수.
- 합격(MVP-1): 통과 가능 배치에서 접촉 0, 목표 차로 ≥95%. 실차 5배치 접촉 0.
- 장애물은 처음부터 모두 보인다고 가정(가림 없음). 가림 영향은 실차 시험으로 본다.

### 5.5 M2 갈림길 (10점)
- **투표 (MVP-2)**: YOLO `fork_a`/`fork_b`, M3 발진 후 ~ 섬 앞. 박스 h≥12px(실측 필요), score≥0.5, 박스 하단이 지평선 행 위. 점수 반감기 3s. 결정 = Σ≥3.0 & 3배. 뒤집힘은 lock 전·1회 변경 가능할 때만. x_c ≥ x_hex_start − 1.2에서 미결정이면 큰 쪽, 0이면 DEFAULT_FORK.
- MVP-0b/1: DEFAULT_FORK 파라미터(기본 'A', 당일 변경 금지).
- **합류**: 선택 차로 y=±W를 x_hex_end(≈6.13)까지 lateral_controller로 유지 → y_target=0(θ_max 45°)로 합류 사선 통과. x ≥ x_hex_start + 0.3부터 ll 안쪽 경계 기반 seg 경로를 β=0.6·conf로 블렌딩. 종료 시 s 재동기화.

### 5.6 M8 라바콘 (15점, 체크포인트 비례, 차선 판정 없음)
- 진입: k=3 + M8 시작선(또는 s≥s_L8+2σ_s). 회랑 원점 = 시작선, x 북쪽.
- 콘 입력: **최근 3스캔 합집합**(누적 지도 없음). 회랑 |y|<0.8, 클러스터 크기 0.03~(2R_scan+0.05), ≥2점.
```python
R_INFL = R_BASE + 0.11 + 0.03
KAPPAS = arange(-2.5, 2.51, 0.125)
def plan_cone_arc(cones, pose, ctx):
    occ = rasterize(cones_in_base(cones, pose), 0.02, X=(-0.2, 1.6), Y=(-0.7, 0.7))
    dist = cv2.distanceTransform(~occ, cv2.DIST_L2, 5) * 0.02
    best = None
    for k in KAPPAS:
        L = min(1.0, (pi/2)/abs(k)) if k != 0 else 1.0
        pts = arc_points(k, L, step=0.04)
        clr = [dist_at(dist, p) if in_grid(p) else 0.10 for p in pts]    # 격자 밖 = 여유 0.10
        n_ok = first_index(lambda c: c < R_INFL, clr, default=len(pts))
        L_free = n_ok * 0.04
        if L_free < 0.25: continue
        if not between_ok(pts[:n_ok], cones, pose): continue            # 사이성 제약
        prog = corridor_x(pts[n_ok-1], pose) - pose.x_c
        psi_end = pose.psi + k*L_free
        score = (1.0*min(L_free, 1.0) + 0.8*prog + 0.5*min(min(clr[:n_ok]) - R_INFL, 0.15)
                 - 0.3*abs(k - ctx.prev_k)
                 - W_PSI(ctx.x_c)*abs(wrap(psi_end - ctx.psi_seg3))          # 정렬 비용 (C2-07)
                 - W_LANE(ctx.x_c)*abs(corridor_y(pts[n_ok-1], pose)))
        if best is None or score > best.score: best = Cand(score, k, L_free)
    return best

def between_ok(pts, cones, pose):
    # 경로점마다, 그 점에서 회랑 x ±0.35 안의 콘 중 왼쪽 0.7m·오른쪽 0.7m 안에 각각 하나 이상 있으면(통로형)
    # 경로점이 가장 가까운 왼쪽 콘과 오른쪽 콘 사이(y)에 있어야 한다. 한쪽만 있으면 제약 없음.
    for p in pts:
        L = [c for c in cones if abs(c.xc - p.xc) < 0.35 and 0 < c.yc - p.yc < 0.7]
        R = [c for c in cones if abs(c.xc - p.xc) < 0.35 and 0 < p.yc - c.yc < 0.7]
        if L and R: continue                          # 이미 사이에 있음
        if any_pair_straddles_other_side(p, cones):   # 통로 쌍이 존재하는데 p가 그 바깥
            return False
    return True
```
- `W_PSI`: x_c<0.3에서 0.6, 이후 0.1(진입 직후 코너 출구 정렬을 콘을 보면서). `W_LANE`: x_c<1.45에서 0.05, 이후 0.5까지 선형 증가(종료 전 차로 중심 복귀).
- 출력 `ω = v·k`, v=0.12(L_free<0.5면 0.06). 후보 없음 → 정지, 근접 박스 규칙.
- 종료: (마지막 콘 x + R_BASE < 앞바퀴 x AND x_c ≥1.85) OR (흰선 AND x_c≥1.7) OR x_c≥2.10. x_c≥1.45에서 |y_c|>0.08이면 v=0.10. 종료 시 s 재동기화.
- MVP-0b: 콘 없는 상태로 차로추종 v=0.12 + 근접 박스.

### 5.7 M1 신호등 (15점)
- 정지: k=4 + M1 시작선 → 0.18 → 정지 제어기(`s_map_line = s(M1 시작선) + 0.04 + 0.88`). 신호 색과 무관하게 항상 정지.

**ROI 캘리브레이션 (`tools/calib_tl_roi.py`)**
- 모드 A(연습 주행): 정지 위치에서 하우징 박스·램프 3칸(라벨 red/yellow/green) 지정, 그레이스케일 템플릿 + **램프 3칸을 0으로 한 마스크** 저장.
- 모드 B(`--from-measure`, 연습 시간이 없을 때): 줄자로 정지선 기준 신호등 하우징 중심 (전방 Z, 횡 Y, 높이 H), 하우징 크기, 램프 배열을 입력 → 카메라 내부 파라미터와 정지 자세로 ROI 투영. 템플릿 없이 램프 ROI만으로 판정(아래 판정기의 매칭 단계 생략, 창 = 모드 B 초기 창).
- 탐색창 초기값(정정 식): `Δu = f·Δy/Z + |u_off|·ΔZ/Z + f·tan(Δψ)`, `Δv = f·tan(Δθ_pitch)`. Δy=0.05, ΔZ=0.05, Δψ=3°, Δθ=1°. Z=0.8, u_off=250 → Δu≈28+16+24=68px, Δv≈8px. 창 = (Δu+15, Δv+15).
- 확정값: MVP-1의 정지 20회에서 템플릿 매칭 위치의 실제 이동 최대값 + 15px로 교체. 광고 모니터가 창과 겹치는지 현장 확인, 겹치면 질의·배치 확인.

**판정기**
```python
class TrafficLightJudge:
    def locate(self, gray):
        if ROI.mode == 'B': return ROI                                      # 투영 ROI 고정
        win = expand(ROI.housing, ROI.win_u, ROI.win_v)
        res = cv2.matchTemplate(gray[win], ROI.template, cv2.TM_CCORR_NORMED, mask=ROI.mask)
        _, score, _, loc = cv2.minMaxLoc(res)
        return shift(ROI, loc) if score >= TM_THR else None                 # TM_THR 0.90 초기 (CCORR은 값이 높게 나옴, 튜닝)
    def lamp_state(self, hsv, rois):
        b = [mean(hsv[r][..., 2]) * frac(hsv[r][..., 2] > 200) for r in rois]
        i = argmax(b); rest = max(b[j] for j in range(3) if j != i)
        if b[i] < LIT_MIN or b[i] < 1.8*rest: return 'UNKNOWN'
        if not hue_matches(hsv[rois[i]], rois[i].label) and b[i] < 2.5*rest: return 'UNKNOWN'
        return rois[i].label                                               # 위치 우선
```

**발진 정책**
```python
on enter M1_WAIT: t0 = 완전정지 시각; seen_run = 0; seen = False
each frame:
    r = judge.locate(gray)
    st = judge.lamp_state(hsv, r.lamps) if r else 'NO_LIGHT'
    seen_run = seen_run + 1 if (r is not None and st in ('RED','YELLOW','GREEN')) else 0
    if seen_run >= 5: seen = True                                          # C2-10
    if r is not None and now - t0 >= 1.0 and green_4_of_6(): depart()     # GO는 1차 경로(템플릿/투표 ROI)에서만
    elif not seen and now - t0 >= T_BLIND: depart()                        # 10s
    elif seen and now - t0 >= T_CAP: depart()                              # 30s
    save_roi_png(1 Hz)
```
- 템플릿을 못 찾는 경우(r=None)는 GO를 절대 내지 않는다. 넓은 창 탐색·깊이 게이트는 삭제했다(모니터 오발진 경로 제거).

### 5.8 M4 T자 주차 (15/7/0)
- 목표 칸: `default_cell`(기본 1열 가운데), `cell_row`(기본 1). 진입 거리 `0.58 + 0.62·(row−1)`.
- 좌표: M1 정지선에서 앞바퀴의 차로 중심 = 원점, x 동쪽. 칸 중심 x = 주차 구간선 검출 시 선 + {0.70, 1.22, 1.74}, 없으면 {3.15, 3.67, 4.19}.
- ALIGN: 목표 x − x_rc(회전 중심 오프셋 실측)까지 정지 제어기와 같은 감속, |e_x|<0.02. LiDAR로 양옆 LIMO 면이 보이면 가중 0.5로 보정(단면 폭 실측 반영).
- ROTATE: ψ_goal = ψ_seg(4) − π/2, `ω = clamp(2.0·e_ψ, ±0.6)`, |e_ψ|<0.05에서 최소 0.15, |e_ψ|<2° 0.3s. 회전 반대각 0.195 < 차로 반폭 0.25.
- ENTER: 헤딩유지 + 센터링. 1순위 칸 흰 세로선 2줄(MVP-2, lane 메시지 확장 2칸), 2순위 LiDAR 양옆 거리 차, 3순위 IMU만. v=0.10, 마지막 0.05는 0.05. M4 박스 → 정지.
- 여유 좌우 130, 앞뒤 129mm, 목표 ±50mm.

---

## 6. 임계값 표

| 파라미터 | 초기값 | 근거 | 튜닝 |
|---|---|---|---|
| v_base | 0.35 | 규정 0.3~0.4 | ○ |
| START_STRAIGHT FPS 하한 | 0.30 | 서행 대비 확보, 직선 1.5m | ○ |
| v_slow | min(0.15, 0.5·v_base_eff) | "1/2 수준", ≤0.2 | — |
| v_corner | 0.25 | 정점 da 저하, 미션선 인접 | ○ |
| FPS 상한 | 0.035·FPS | 프레임당 3.5cm | ○ |
| seg FPS 합격선 | ≥9 | 0.035·9 ≥ 0.30 | — |
| W | 0.52 | 도면 500+20 (규정 550 불일치) | ○ 실측 |
| w_exp(φ) | W + (0.756−W)·sin2φ | 비동심 호 계산 | ○ bag 보정 |
| da 일치 조건 | ll 안쪽 ±0.05, |폭−w_exp|<0.10 | 안쪽 누수 차단 | ○ |
| 코너 판정 증거 | φ≥10° or ll κ≤−0.8 | s 단독 금지 | ○ |
| 코너 피드포워드 r | 0.60 | 도면 계산 | ○ |
| L_d | 0.25+0.8v ∈[0.35,0.65] | | ○ |
| σ_s | 0.03 + 0.03·(앵커 후 거리) | odom 3% 가정 | ○ 보정 주행 |
| 정지선 단일선 게이트 | clamp(3σ_s, 0.15, 0.80), 이후 0.15, 비대칭 +0.30 | 반대편 선 0.54 뒤 | ○ |
| 쌍 패턴 | 간격 0.48~0.62, 막대 ≥2 | 도면 0.54~0.57 | ○ |
| 측정 가중/최대거리 | 1/d², 0.70 | BEV 피치 오차 ∝d² | ○ |
| 측정 폐기 | |Δv_cmd|/dt>0.05 or guard 램프 | C2-09 | — |
| V_APPROACH / V_CREEP | 0.12 / 0.05 | 오버런 5mm | ○ |
| STOP_BIAS | r_w/2 | 기준점 해석 중간 | ○ |
| 완전정지 | (|v|<0.01 0.3s) or 0.6s | | ○ |
| M3 대기 | 3.5s | 3~15s | — |
| M3 출구 헤딩유지 | 정지선 + 0.60 | 횡단보도 끝 | — |
| M6 게인 | 1.5 / 0.8, |ω|≤0.4 | 반폭 여유 0.115 | ○ |
| M7 D_TRIG | 0.90 | 0.44+0.08+0.03=0.55 + 탐색 여유 | ○ 시뮬 |
| M7 θ 후보 | 45°, 60° | footprint 검사로 선택 | — |
| M7 컨트롤러 | K_LAT 3.0, K_PSI 2.5, |ω|≤0.9, v 0.15 | 과감쇠 1.18 | ○ |
| M7 footprint 여유 | 0.04 | | ○ |
| M7 후진 | −0.06, 0.25m, 최대 2회 | 교착 탈출 | ○ |
| M2 투표 | Σ≥3.0, 3배, 반감기 3s, h≥12px | | ○ |
| M2 lock | x_hex_start − 1.2 | | ○ |
| M8 R_INFL | R_BASE + 0.14 | 바닥 반경 기준 | ○ 실측 |
| M8 κ 범위/길이 | ±2.5, min(1.0, π/2/|κ|) | | ○ |
| M8 격자 밖 | 여유 0.10 | | ○ |
| M8 W_PSI / W_LANE | 0.6→0.1 / 0.05→0.5 | 정렬·복귀 | ○ |
| M8 종료 | 마지막 콘&x≥1.85 / 흰선&x≥1.7 / x≥2.10 | 종료선 0.07 뒤 코너 | ○ |
| TL 창 | (Δu+15, Δv+15), 초기 (83, 23)px | 정정 식 | ○ 20회 실측 |
| TL TM_THR | 0.90 (CCORR, 마스크) | | ○ |
| TL 램프 | 1.8× (Hue 불일치 시 2.5×) | 위치 우선 | ○ |
| T_BLIND / T_CAP | 10 / 30s | 15초 규칙 / M4 보존 | ○ |
| seen | 연속 5프레임 | C2-10 | — |
| M4 회전 | |e_ψ|<2° 0.3s | 0.58m에서 2cm | — |
| 근접 박스 | §2.4 | 앞범퍼 기준 | ○ |

---

## 7. 범위·일정 (C2-08)

### 7.1 단계

| 단계 | 내용 | 합격 게이트 |
|---|---|---|
| **MVP-0a** (3일) | seg TRT 변환·FPS 측정, 카메라 16:9 확인, BEV 캘리브레이션, 차로추종(§4) + 폴백, cmd_guard, 근접 박스(일반), 실측 항목(§2.4) | seg 단독 FPS ≥9. 장애물 없는 트랙에서 상태기계 없이 0.25m/s로 3바퀴 주행, **코너별 이탈 횟수 기록**. cmd 끊김 0.3s 내 정지. 근접 박스 단위 시험 |
| **MVP-0b** | 상태기계 전체, 흰선 검출 + 앵커 + σ_s, 정지 제어기, M5/M6, M3/M1(타이머 발진), M7 = 장애물 없이 default_fork 1회 변경, M8 = 차로추종, M4 open-loop, 보정 주행 3회 → anchors.yaml | 장애물·콘 없이 3회 연속 완주, 이탈 ≤1. **이 단계 완주는 "파이프라인이 끝까지 돈다"는 확인이며 점수 기대가 아님** |
| **MVP-1** | 정지 정밀도 시험(§5.0), M7 규칙 회피 + 후진 + 시뮬, M8 원호, M1 ROI 판정(모드 A 또는 B) | §5.0 시험 a/b/c, M7 시뮬·실차, M8 실차 3배치 전도 0, M1 신호 전환 30회 오발진 0·정확 ≥97% |
| **MVP-2** | YOLO fork 2클래스 + 투표, M4 칸 세로선 센터링, (선택) M7 선 보정 필터 | 표지판 A/B 각 10회 ≥95%, M4 10회 중 9회 15점 |

### 7.2 공수표 (사람·일, 내 추정, 실제 진행으로 갱신)

| 모듈 | 공수 | 단계 | 실차 필요 |
|---|---:|---|---|
| seg TRT 변환·FPS·카메라 설정 | 2 | 0a | ○ |
| BEV 캘리브레이션 도구 + 실측 | 1 | 0a | ○ |
| 중심선 추출 + PP + 폴백 + 지연 보상 | 3 | 0a | ○ |
| cmd_guard + safety 박스 + 단위 시험 | 1 | 0a | ○ |
| 상태기계 + 위치 추정(σ_s, 코너 판정, 재동기화) | 3 | 0b | ○ |
| 흰선 검출 + 쌍 패턴 | 2 | 0b | ○ |
| 정지 제어기 + 시험 a/b/c | 2 | 0b/1 | ○ |
| M5/M6/M3 출구 | 1 | 0b | ○ |
| M4 open-loop | 1 | 0b | ○ |
| M7 회랑 + footprint + 규칙 + 후진 | 3 | 1 | ○ |
| sim_m7 + 통과 가능성 판정 | 1.5 | 1 | × |
| M8 원호 + 사이성 | 2 | 1 | ○ |
| TL 캘리브레이션 도구(모드 A/B) + 판정기 | 2 | 1 | ○ |
| YOLO fork 데이터·학습·노드·투표 | 3 | 2 | ○(표지판 실물 필요) |
| M4 칸선 센터링 | 1 | 2 | ○ |
| 통합 완주 시험 (최소 10회) | 3 | 전 단계 | ○ |
| **합계** | **31.5** | | |

- **70% 규칙**: `남은 공수 > 0.7 × (대회일까지 남은 일수 × 실차 투입 인원)`이면 §7.3 삭감 목록을 위에서부터 자동 적용하고 다시 계산한다. 대회일과 주행 코드 투입 인원은 원자료에 없다 → 팀 확인 필요(§9).
- 실차 필요 작업이 대부분이므로 트랙 접근 가능 시간이 실제 병목이다. 오프라인으로 할 수 있는 것(sim_m7, TL 모드 B 투영 코드, lane_io, bag 재생 테스트)은 트랙 없는 날에 한다.

### 7.3 삭감 순서 (위부터)
1. (이미 적용) TL 2차 경로·깊이 게이트, 시뮬 레이캐스트, M7 선 보정 필터(MVP-2 선택으로), M4 LiDAR 칸 선택, 커스텀 msg 패키지.
2. M4 칸선 센터링 → LiDAR 양옆 거리 → IMU만.
3. M2 YOLO → DEFAULT_FORK(기대 5점).
4. M8 원호 평가 → 차로추종 + 근접 박스.
5. M6 ψ_B → ψ_A만.
6. M1 ROI 판정 → 정지 후 T_BLIND 발진(녹색이 10s 안에 켜지면 성공).
- 버리지 않음: cmd_guard, 근접 박스, 차로추종 폴백, 흰선 앵커 + 정지 제어기, M1 타임아웃, s 재동기화.

### 7.4 패키지
```
autorace_perception/   seg_node.py, yolo_node.py(MVP-2), lane_geometry_node.py, bev.py, hline.py, lane_io.py
autorace_control/      race_controller.py, localization.py, states/*.py, pure_pursuit.py, stopline.py,
                       m7_corridor.py(lateral_controller, maneuver_feasible, 규칙), cone_arc.py,
                       traffic_light.py, parking.py, safety.py, cmd_guard_node.py
tools/                 calib_bev.py, calib_tl_roi.py(A/B), make_anchors.py, sim_m7.py
config/                bev_H.yaml, anchors.yaml, tl_roi.yaml, params.yaml
launch/                race.launch.py
```

---

## 8. 위험과 폴백

| 위험 | 영향 | 대응 |
|---|---|---|
| seg FPS < 9 | 기본 속도·서행 대비 저하 | v_slow 연동, START_STRAIGHT 0.30 하한, 모델 협의 최우선 |
| 카메라 비율 불일치 | 인식 저하 | 0a 첫날 해결 |
| 코너 안쪽 da 누수 | 안쪽 이탈 | ll 안쪽 1순위, da는 ll·w_exp 일치 시만 |
| s 부풀림(M7·M8) | 직선에서 코너 동작 | 회랑 x로 재동기화, 코너 판정에 헤딩/곡률 증거 |
| 앵커 누락 | 정지선 게이트 실패 | σ_s 게이트, 쌍 패턴 ±0.8, 주입 시험 |
| 정지선 미검출 | M3/M1 실패 가능 | 지도값 정지(앵커 있으면 ±3cm), 위험 기록 |
| 판정 기준점 해석 | ±5cm 초과 | 질의, r_w/2, 20회 보정 |
| M7 엇갈림 교착 | 부분점수 손실 | footprint 검사, 후진 2회, 최소 겹침 기동, 배치 질의 |
| M7 횡 drift (선 보정 없음) | LIMO 측면 접촉 | footprint 여유 0.04, 실차에서 drift >5cm면 선 보정 필터 복귀 |
| M2 표지판 미검출·교체 | 반대 진입 | 감쇠 투표, lock 규칙, DEFAULT_FORK |
| 모니터 녹색 | 오발진 | 마스크 템플릿 창 밖 무시, 템플릿 실패 시 GO 금지 |
| 녹색 Hue 번짐 | 무한 대기 | 위치 판정 + T_CAP |
| 신호등 위치 변경(III-가) | ROI 실패 | 모드 B 재측정(5분), 실패 시 T_BLIND |
| 콘 통로 바깥 경로 | 체크포인트 미통과 | 사이성 제약 |
| 콘 바닥 접촉 | 전도 −1 | R_BASE 팽창, 박스 하한 보정 |
| 근접 박스 사각 | 접촉 | 범퍼 기준, d_blind 실측, 단위 시험 |
| 일정 부족 | 미완성 | 공수표 + 70% 규칙 + 삭감 순서 |

---

## 9. 주최 측·팀 확인 목록 (우선순위)
1. **정차 LIMO 7대 배치 규칙**(한 번에 한 차로만 막는지, 최소 간격) — M7 구현 범위를 좌우.
2. 정지선 판정 기준점(앞바퀴 어느 점 vs 선의 어디).
3. 갈림길 표지판 위치·높이·크기·디자인.
4. 주차 지정 방식(빈칸 = 지정? 2열 가능?).
5. 신호등 위치·램프 배열·모니터 위치, 경기 중 변경 여부.
6. 방지턱 위치, 라바콘 규격(바닥 지름)·배치 형태.
7. 실물 매트 차로 폭.
8. (팀) 대회일, 주행 코드 투입 인원, 트랙 사용 가능 일정 → 70% 규칙 계산.
