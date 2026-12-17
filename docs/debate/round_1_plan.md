# Round 1 계획 (Planner): Autorace 2026 LIMO Pro 제어 로직

작성 기준: 규정집(10-08) > 미션 초안(9-28). 도면은 `2026Track 도면.pdf`를 렌더링해 치수선을 직접 읽었다(DXF는 치수 텍스트만 파싱, 좌표 매핑은 PDF 치수선 기준). 도면에서 읽은 값은 오차 ±3cm 수준, 경로 누적거리(s)는 내가 호 길이를 근사한 값이라 ±0.3~0.5m 오차가 있다. 현장 보정 주행(§7.1)으로 덮어쓴다.

---

## 0. 트랙 해석 결과 (설계의 전제)

### 0.1 좌표계
- 트랙 좌표 `(X, Y)` mm: 좌상단 모서리 원점, X 오른쪽(0~10000), Y 아래쪽(0~6000).
- 진행 경로 누적거리 `s`(m): 체커기 라인 = 0.

### 0.2 도면에서 확인한 핵심 사실
1. **코스는 닫힌 루프가 아니다.** 상단 바깥 차로(체커기)는 왼쪽 끝이 막혀 있고, 좌상단 코너는 상단 **안쪽** 차로로만 이어지며, 안쪽 차로는 주차장 오른쪽(X≈8135)에서 막힌다. 즉 "6"자 형태로 한 번 지나가고 주차로 끝난다. → 상태기계는 순환이 아니라 **선형 시퀀스**.
2. 차로 폭: 차선 안쪽 간격 500mm + 선폭 20mm(도면). 규정의 550은 차선 중심 간격 근사로 본다. 좌측 세로 구간은 530.
3. **M6 직후 바로 M3**: 지그재그(길이 1677, 폭 450~690) 끝에서 약 200mm 뒤가 횡단보도 정지선(40mm), 횡단보도 전체 570mm.
4. **M7 진입선(X=8652, 우하단 코너 끝)으로 들어오는 차로 = 3차선 중 가운데 차로**. 3차선: 각 500 + 점선 20, 전체 1540. 점선은 X≈8360→4300.
5. **가운데 차로는 육각형 섬(X 4260~2520)에 막힌다.** 서쪽 진행 기준 왼쪽(아래, Y 큼) = A, 오른쪽(위) = B. 즉 M7 회피의 **최종 차로가 곧 M2 선택**이다. 섬 끝(X≈2500~1960)에서 45° 사선으로 단일 차로로 합류.
6. M8 라바콘: 좌측 세로 차로(폭 530), 흰 선 두 개 사이 2060mm(Y≈4140→2080, 북쪽 진행).
7. M1: 안쪽 상단 차로. 시작선(X≈2283) → 마름모/천천히 → 880mm 뒤 정지선(30mm) → 횡단보도 510 → 30 → 1837mm 뒤 흰 선(X≈5650, 주차 구간 시작으로 추정).
8. M4: 안쪽 차로 남쪽(진행 방향 오른쪽)에 500(X)×600(Y) 칸 3×2. 1열(차로에 붙은 열) 칸 중심 X≈6350/6870/7390, 차로 중심선에서 남쪽으로 약 0.58m. 차로 끝 X≈8135.

### 0.3 경로 지도 (초기값, 보정 주행으로 갱신)

| id | 이름 | s_nom(m) | 구간 헤딩(ψ_top 기준) | 이벤트 |
|---|---|---:|---|---|
| L0 | 체커기 | 0.0 | 0 | 출발 |
| L1 | M5 시작선 | 1.5 | 0 | 흰 가로선 |
| — | 우상단 코너 | 7.7~8.9 | 0 → −90° | 누적 yaw |
| L2 | M6 시작선 | 9.1 | −90° | 흰 가로선 |
| L3 | 지그재그 끝 | 10.8 | −90° | — |
| L4 | M3 정지선 | 11.0 | −90° | 흰 가로선 + 횡단보도 |
| — | 우하단 코너 | 11.8~13.2 | −90 → −180° | 누적 yaw |
| L5 | M7 진입선 | 13.3 | −180° | 흰 세로선(진행방향 기준 가로) |
| L6 | 육각형 앞 끝 | 17.7 | −180° | LiDAR(섬은 평면, 감지 불가) → odom |
| L7 | 합류 | 20.1 | −180° | — |
| — | 좌하단 코너 | 20.5~21.8 | −180 → −270° | 누적 yaw |
| L8 | M8 시작선 | 22.0 | −270° | 흰 가로선 |
| L9 | M8 종료선 | 24.1 | −270° | 흰 가로선 |
| — | 좌상단 코너 | 24.4~25.5 | −270 → −360° | 누적 yaw |
| L10 | M1 시작선 | 26.5 | −360° | 흰 가로선 |
| L11 | M1 정지선 | 27.4 | −360° | 흰 가로선 + 횡단보도 |
| L12 | 주차 구간선 | 29.8 | −360° | 흰 가로선 |
| L13 | 주차칸 1열 중심 | 30.5/31.1/31.6 | −360° | LiDAR(정차 LIMO) |
| L14 | 차로 끝 | 32.3 | | |

총 주행 약 32m. 평균 0.25m/s로도 130초 + 대기 20초 내외 → 10분 제한에 여유가 매우 크다. **LapTime은 동점 시에만 의미가 있으므로 모든 결정은 "점수 확보 > 속도"**.

---

## 1. ROS 2 아키텍처

### 1.1 노드 구성

```
[orbbec camera] --/camera/color/image_raw (10~15Hz)-->+--> seg_node (TRT, TwinLiteNet+ L)
                                                      |        └─ /perception/seg_mask (mono8, bit0=da bit1=ll)
                                                      +--> yolo_node (TRT)
                                                      |        └─ /perception/detections (vision_msgs/Detection2DArray)
                                                      +--> lane_geometry_node (mask+image 동기)
                                                               └─ /perception/lane (autorace_msgs/LaneState)
[ydlidar] --/scan (10Hz)--------------------------------> race_controller (상태기계+모든 미션 제어기)
[limo base] --/odom, /imu ------------------------------> race_controller, lane_geometry_node(지연보상)
race_controller --/race/cmd_vel_raw (20Hz)--> cmd_guard_node --/cmd_vel--> limo_base
race_controller --/race/state (autorace_msgs/RaceState), /race/debug_*(Image, MarkerArray)
/race/start (std_msgs/Empty), /race/estop (std_msgs/Bool), /race/override (std_msgs/String) --> race_controller/cmd_guard
```

- LiDAR 처리(클러스터링)는 별도 노드로 빼지 않고 race_controller 내부 라이브러리 함수로 호출한다. 미션마다 관심 영역·좌표계가 달라 범용 메시지로 빼는 이득이 작고, 지연이 1홉 줄어든다.
- 모든 노드 Python(rclpy). 무거운 연산은 seg/yolo의 TRT 추론과 cv2.warpPerspective뿐이다.
- `autorace_msgs`(ament_cmake, msg 전용) 패키지 1개를 만든다.

### 1.2 seg_node 출력 형식 제안
- 토픽 `/perception/seg_mask`, `sensor_msgs/Image`, `encoding=mono8`, **640×360**(패딩 제거한 원 좌표), 픽셀값 bit0=da, bit1=ll.
- `header.stamp` = **입력 이미지의 stamp 그대로** (지연 보상과 동기화의 기준).
- 이유: 두 마스크를 한 메시지에 넣어 동기화 문제 제거, 230KB×10Hz는 로컬 DDS에서 문제 없음.
- 추가로 `/perception/seg_meta`(std_msgs/Float32MultiArray: 추론 ms, da 픽셀수, ll 픽셀수)를 내보내 health 판단에 쓴다.
- **선결 조건(위험)**: 학습 입력은 1280×720(16:9)을 640×360으로 줄인 것이다. 주행 카메라가 640×480(4:3)이면 화각·비율이 다르다. 카메라를 1280×720(또는 16:9 해상도)으로 띄우는 것을 1순위로 하고, 불가하면 640×480에서 위아래를 잘라 640×360로 만든 뒤 수직 화각 차이를 실측으로 확인한다.

### 1.3 YOLO 클래스 정의 (우리가 정함)

| id | name | 용도 |
|---|---|---|
| 0 | `traffic_light` | 신호등 하우징 전체 박스(점등 색은 HSV로 따로 판정) |
| 1 | `tl_red` / 2 `tl_yellow` / 3 `tl_green` | 점등된 램프 박스(보조 투표) |
| 4 | `sign_pedestrian` | M3 |
| 5 | `sign_slow` | M5 (노면 마름모/문구 또는 측면 표지) |
| 6 | `sign_fork_a` (좌) / 7 `sign_fork_b` (우) | M2 |
| 8 | `sign_parking` | M4 |
| 9 | `limo` / 10 `cone` | 디버그·보조(제어는 LiDAR가 주) |

- 메시지 `vision_msgs/Detection2DArray`(`ros-humble-vision-msgs`). `header.stamp`=원 이미지 stamp. 각 detection의 `results[0].hypothesis.class_id`=name 문자열, `score`.
- YOLO는 seg와 GPU를 나눈다. **YOLO는 상태기계가 필요할 때만 켠다**(`/perception/yolo_enable` Bool). 필요 구간: M5(s 0~3), M3(s 9~11.5), M7~M2(s 13~18), M1(s 26~28.5), M4(옵션). 그 밖 구간은 seg만 돌려 FPS 확보.

### 1.4 LaneState 메시지 (`autorace_msgs/LaneState`)
```
std_msgs/Header header        # stamp = 원 이미지 stamp, frame_id = base_link
float32[] path_x              # base_link 기준 중심선 점 (m), x 앞, y 왼쪽
float32[] path_y
float32 lateral_offset        # x=0.4m에서 중심선 y (양수: 중심이 왼쪽)
float32 heading_error         # 중심선 접선각 (rad), x=0.3~0.6 구간 평균
float32 curvature             # 2차 다항식 계수에서 계산
float32 lane_width            # 측정 폭 (m)
float32 confidence            # 0~1
uint8   source                # 0=NONE 1=DA 2=LL_BOTH 3=LL_LEFT 4=LL_RIGHT 5=PREDICTED
float32 stopline_dist         # 앞바퀴 기준 흰 가로선 근단 거리 (m), 없으면 -1
float32 stopline_conf
float32[] wline_x, wline_y, wline_theta   # BEV 흰 선(점선 포함) 세그먼트 (M7 위치보정용)
```

### 1.5 cmd_guard_node (watchdog)
- 입력 `/race/cmd_vel_raw`, 출력 `/cmd_vel` 20Hz 고정 주기.
- 규칙
  1. raw 명령이 0.25s 이상 끊기면 v, ω를 0으로 감속(0.2s 램프) 후 0 유지. MCU 자체 정지에만 의존하지 않는다.
  2. `/race/estop` True면 즉시 0.
  3. 한계: |v| ≤ 0.40, |ω| ≤ 1.2 (제자리 회전 모드 플래그 시 |ω| ≤ 0.8, v=0 강제).
  4. 가속 제한: dv/dt ≤ 0.6 m/s², 감속은 제한 없음(정지선 정밀도를 위해).
  5. LiDAR 근접 정지: race_controller가 `/race/safety_ok`를 보내지 않으면(0.3s) 정지. (판정은 controller가 미션별 마스크로 한다. §6)
- race_controller 내부에도 `seg_stale`(마스크 0.3s 이상 없음) 처리: 차로추종 상태면 0.3s 동안 마지막 ω 유지·감속 → 정지. 15초 규칙 때문에 정지 후에도 재개 조건이 오면 즉시 출발.

### 1.6 시간 동기·지연 보상
- race_controller는 odom을 1초 링버퍼에 저장. LaneState(stamp=t_img)가 오면 `T(t_img→now)`(odom 상대변환)로 path 점을 현재 base_link로 옮긴 뒤 사용. 10Hz·추론 100ms면 0.35m/s에서 3.5~7cm 지연을 제거한다.
- 제어 루프는 20Hz 타이머. 새 LaneState가 없으면 마지막 path를 odom으로 계속 재변환(최대 0.5s까지 유효).

---

## 2. 전역 상태기계

### 2.1 위치 추정 = "구간 인덱스 + 구간 내 거리 + 이벤트 보정"
- `s`: odom 위치 차분 누적(전진만 +, 후진은 −). 제자리 회전은 0.
- `ψ_cum`: IMU yaw 언랩 누적, 출발 시 0. 시계방향이므로 코너마다 −π/2.
- `ψ_top`: 출발 직후 상단 직선에서 측정한 **차로 방향의 절대 yaw**. `ψ_lane = ψ_imu + heading_error`를 confidence>0.7, |κ|<0.3, |ω|<0.2인 프레임만 평균. 이후 구간 기준 헤딩 `ψ_seg(k) = ψ_top − k·π/2`.
  - 직선 구간에서 같은 측정을 다시 해 `ψ_top` 바이어스를 느리게 갱신(α=0.05). 자이로 드리프트 보정.
- 코너 카운터 `k`: `ψ_cum − (ψ_top_rel)`이 `−k·π/2 − π/4`를 넘으면 k+1. 단 M7/M2/M8 상태에서는 회피 기동 때문에 코너 카운트를 **동결**하고 상태가 끝날 때 재동기화.
- 앵커: 흰 가로선을 검출하면 지도상 가장 가까운(±0.8m 윈도) 앵커로 `s`를 덮어씀(`s ← s_anchor + 거리 보정`). 코너 종료(k 증가 순간)도 약한 앵커(가중 0.5).

### 2.2 상태 목록 (선형)

| # | 상태 | 진입 조건 | 동작 | 종료 조건 (이벤트 OR 폴백) |
|---|---|---|---|---|
| 0 | `IDLE` | 부팅 | v=0, 센서 health 확인 | `/race/start` 수신 & seg health OK |
| 1 | `START_STRAIGHT` | start | 차로추종 v=0.35, ψ_top 측정 | 흰선 검출(d<0.25, s∈[0.8,2.3]) OR s≥2.3 |
| 2 | `M5_SLOW` | 1 종료 | 차로추종 v=0.15 | (방지턱 통과 감지 후 0.4m) OR s≥ s_L1+2.5 |
| 3 | `CRUISE_TO_M6` | 2 종료 | 차로추종 v=0.35(코너 0.28) | k=1 AND (흰선 d<0.15 OR s≥s_L2+0.2) |
| 4 | `M6_ZIGZAG` | 3 종료 | 헤딩유지+약한 중심 보정, v=0.15 | s−s_M6start ≥ 1.70 (지그재그 1.677 + 앞바퀴→기준점) |
| 5 | `M3_APPROACH` | 4 종료 (실제로 4 중간부터 정지선 감시) | 정지선 정밀정지 제어기 | 완전정지 확인 |
| 6 | `M3_WAIT` | 정지 | v=0, 타이머 | t ≥ 3.5s → 발진 |
| 7 | `CRUISE_TO_M7` | 6 종료 | 차로추종 | k=2 AND (흰선 OR s≥s_L5) |
| 8 | `M7_AVOID` | 7 종료 | 회랑 좌표 + LiDAR 차로 DP, M2 투표 | 회랑 x ≥ x_hex_tip − 0.2 |
| 9 | `M2_BRANCH` | 8 종료 | 선택 차로 유지 → 합류 | 회랑 x ≥ x_merge + 0.3 AND seg conf>0.6 |
| 10 | `CRUISE_TO_M8` | 9 종료 | 차로추종 | k=3 AND (흰선 OR s≥s_L8) |
| 11 | `M8_CONES` | 10 종료 | LiDAR 콘 사이 경로 | 흰선(종료선) OR 회랑 x ≥ 2.06+0.15 |
| 12 | `CRUISE_TO_M1` | 11 종료 | 차로추종(복귀 우선) | k=4 AND (흰선 OR s≥s_L10) |
| 13 | `M1_APPROACH` | 12 종료 | v≤0.18, 정지선 정밀정지 | 완전정지 |
| 14 | `M1_WAIT` | 정지 | 신호 판정 | GO 판정 |
| 15 | `M4_SCAN` | 14 종료 | 차로추종 v=0.15, 칸 점유 매핑 | 목표 칸 결정 AND 칸 정렬 위치 −0.3m |
| 16 | `M4_ALIGN` | 15 | 목표 x까지 정밀 이동·정지 | |e_x|<0.02 |
| 17 | `M4_ROTATE` | 16 | 제자리 −90° | |ψ_err|<2° 0.3s 유지 |
| 18 | `M4_ENTER` | 17 | 직진 진입 + 측면 센터링 | 진입거리 도달 |
| 19 | `DONE` | 18 | v=0 영구 | — |

- 모든 상태에 `max_s`(지도 위치 + 1.0m) 폴백을 둔다. 이벤트를 못 봐도 다음 상태로 넘어간다. 반대로 `min_s`(지도 위치 − 0.8m) 이전 이벤트는 무시(오검출 방지).
- 수동 개입: `/race/override`로 상태 강제 전환(테스트·재출발 용). 재출발 시 `start_state:=M7_AVOID` 등 launch 인자로 해당 미션부터 시작 가능하게 한다(규정 III-라 재출발 대비).

### 2.3 오검출 방지 원칙
1. **미션 존재는 고정**이다. 정지(M3, M1), 서행(M5)은 YOLO가 없어도 지도+흰선으로 반드시 수행한다. YOLO는 "추가 확인"이지 트리거가 아니다. (표지판 미검출 = 0점보다 무조건 수행이 기대값이 높다.)
2. YOLO가 결정을 바꾸는 미션은 M2(방향)와 M1(발진 시점)뿐이다. 둘 다 시간창 내 다수 프레임 투표.
3. 흰선 이벤트는 (a) s 윈도 내, (b) 선 두께 2~7cm, (c) 차로 폭의 60% 이상 연속, (d) 연속 2프레임 이상, (e) 각도 |θ|<20°를 모두 만족해야 인정.

### 2.4 상태기계 의사코드

```python
class RaceController(Node):
    def tick(self):                      # 20 Hz
        now = self.get_clock().now()
        pose = self.odom_buf.latest()    # x, y, yaw(imu), v
        self.update_progress(pose)       # s, psi_cum, corner k
        lane = self.lane_tracker.get(now, self.odom_buf)   # 지연보상된 path, None 가능
        scan = self.scan_latest
        cmd, safety_ok = self.states[self.state].step(self.ctx, lane, scan, pose, now)
        nxt = self.states[self.state].transition(self.ctx, lane, pose, now)
        if nxt is not None:
            self.log_transition(self.state, nxt)
            self.states[nxt].enter(self.ctx, pose, now)
            self.state = nxt
        cmd = self.speed_limiter.apply(cmd, self.zone_vmax(self.ctx.s))
        self.pub_cmd.publish(cmd); self.pub_safety.publish(Bool(data=safety_ok))

    def update_progress(self, pose):
        ds = hypot(pose.x - self.prev.x, pose.y - self.prev.y)
        sign = 1.0 if pose.v >= 0 else -1.0
        self.ctx.s += sign * ds
        self.ctx.psi_cum += wrap(pose.yaw - self.prev.yaw)
        if not self.ctx.corner_frozen:
            target = -(self.ctx.k + 1) * pi/2
            if self.ctx.psi_cum - self.ctx.psi0 < target + pi/4:   # 다음 코너 절반 넘김
                self.ctx.k += 1; self.on_corner_done()
        self.prev = pose

    def on_white_line(self, d_fw):       # lane_geometry 이벤트
        cand = [a for a in ANCHORS if a.kind == 'wline' and abs(a.s - (self.ctx.s + d_fw)) < 0.8]
        if cand:
            a = min(cand, key=lambda a: abs(a.s - (self.ctx.s + d_fw)))
            self.ctx.s = a.s - d_fw      # 앵커 정렬
```

---

## 3. 차선 추종

### 3.1 BEV (호모그래피)
- 캘리브레이션: 바닥에 50mm 격자(또는 A3 체커보드)를 놓고 마스크 해상도(640×360) 기준 이미지 점 ≥8개와 base_link 바닥 좌표를 대응 → `cv2.findHomography(RANSAC)`. 결과 H를 yaml 저장.
- BEV 격자: x ∈ [0.10, 1.30] m(앞), y ∈ [−0.60, 0.60] m, 해상도 1cm/px → 120×120. 행 i ↔ x = 1.30 − 0.01·i, 열 j ↔ y = 0.60 − 0.01·j.
- `cv2.warpPerspective(mask, H_img2bev, (120,120), flags=INTER_NEAREST)` 1회로 da/ll 동시 변환(bit 마스크 그대로).
- 카메라가 앞바퀴 앞 몇 cm부터 보이는지(맹구간) 측정해 `x_min_visible` 파라미터로 저장(정지선 제어에 필수).
- 피치 변화(방지턱)에서 BEV가 흔들린다 → M5 구간에서는 조향 게인 50% 감소, 흰선 이벤트 무시.

### 3.2 중심선 추출

```python
def extract_centerline(da_bev, ll_bev, prev_center_fn):
    rows = range(x=0.25 .. 1.05 step 0.05)   # 17행
    pts, srcs = [], []
    for x in rows:
        y_pred = prev_center_fn(x) if prev_center_fn else 0.0
        # 1) da run: y_pred를 포함하거나 가장 가까운 연속 구간
        run = da_run_near(da_bev, x, y_pred)           # (y_left, y_right)
        if run and 0.38 <= run.width <= 0.68:
            pts.append((x, run.mid)); srcs.append('DA'); continue
        # 2) ll: y_pred 기준 좌/우 가장 가까운 ll 픽셀 (최대 0.45m 탐색)
        yl = nearest_ll(ll_bev, x, y_pred, side='left',  max_d=0.45)
        yr = nearest_ll(ll_bev, x, y_pred, side='right', max_d=0.45)
        if yl and yr and 0.40 <= yl - yr <= 0.66: pts.append((x, (yl+yr)/2)); srcs.append('LLB')
        elif yl: pts.append((x, yl - W_HALF)); srcs.append('LLL')     # W_HALF = 0.26
        elif yr: pts.append((x, yr + W_HALF)); srcs.append('LLR')
    if len(pts) < 5: return None
    # 가중 2차 다항식 y = a x^2 + b x + c, RANSAC 30회(잔차 0.03m)
    a, b, c, inl = ransac_poly2(pts, w=[1.0 if s=='DA' else 0.7 for s in srcs])
    conf = inl / len(rows) * mean_weight
    return Lane(a, b, c, conf, majority(srcs))
```
- 폭 범위가 바깥이면 da가 샌 것(옆 차로/매트 전체)으로 보고 ll로 넘어간다.
- 연속성: 새 c가 직전(odom 보정 후)과 0.12m 이상 차이 나면 해당 프레임 conf×0.3.

### 3.3 조향: Pure Pursuit (차동구동)
- 목표점: 중심선 위 거리 `L_d` 점 `(x_L, y_L)` (base_link).
- `L_d = clamp(0.25 + 0.8·v, 0.35, 0.65)` m.
- 곡률 `κ = 2·y_L / L_d²`, 각속도 `ω = v·κ + k_d·(dψ_lane/dt)` (k_d=0, 필요 시 튜닝).
- 출력 제한 |ω| ≤ 1.2, dω/dt ≤ 3.0 rad/s².
- 기준점: base_link는 후륜축이 아니라 차체 중앙(LIMO 차동, 제자리 회전 중심)이므로 PP 수식을 그대로 쓴다.
- R=0.625m 코너에서 필요 ω = v/R = 0.45(v=0.28). 여유 충분.

### 3.4 폴백 계층 (매 틱)
1. `conf ≥ 0.5`: 현재 프레임 경로.
2. `0.2 ≤ conf < 0.5`: 현재와 예측 경로를 conf 가중 평균, v ≤ 0.22.
3. `conf < 0.2` 또는 마스크 없음: **예측 경로**(마지막 좋은 경로를 odom으로 재변환) 0.6s/0.25m까지 사용, v ≤ 0.18.
4. 그 이후에도 없음: 구간 지식 피드포워드. 코너 구간(지도상 코너 s 윈도, 아직 k 미증가)이면 `ω = −v/0.625`(시계방향), 직선이면 `ω = k_ψ(ψ_seg − ψ)`. v = 0.12. 1.5s 넘으면 정지 후 재획득 대기(최대 5s, 그동안 0.05m/s로 크리프 금지 — 차로 이탈 위험).

### 3.5 속도 프로파일
```
v_base = 0.35
v = v_base
v = min(v, sqrt(a_lat_max / max(|κ_path|, 1e-3)))   # a_lat_max = 0.25 m/s² → R0.625에서 0.40 → 실질 제약 X
v = min(v, 0.28 if in_corner_window else v)          # 커브에서 da 끊김 대비
v = min(v, v_conf(conf))                             # 0.35 / 0.22 / 0.18 / 0.12
v = min(v, zone_vmax(s))                             # M5·M6·M1: 0.18, M7: 0.20, M8: 0.15, M4: 0.15
v = min(v, v_stop_profile)                           # 정지선 접근 시 §4.0
```
- 가속은 cmd_guard(0.6m/s²), 감속 즉시.

---

## 4. 미션별 세부 로직

### 4.0 공통: 흰 가로선 검출과 정밀 정지 (M3, M1, 앵커)

**흰선 검출 (lane_geometry_node, 원본 컬러 사용)**
```python
def detect_white_hline(bgr, H, lane):           # lane: 현재 중심선
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    v_thr = max(170, np.percentile(hsv[...,2][road_roi], 92))   # 조명 적응
    white = (hsv[...,2] >= v_thr) & (hsv[...,1] <= 60)          # 노란 차선(S 높음) 배제
    wb = cv2.warpPerspective(white.astype(np.uint8), H_full2bev, (120,120), flags=INTER_NEAREST)
    best = None
    for i in rows_bottom_to_top(wb):             # 가까운 행부터
        x = row_to_x(i); yc = lane.center(x) if lane else 0.0
        seg = wb[i, col(yc+0.22):col(yc-0.22)]   # 차로 폭 내부 0.44m
        if longest_run(seg) >= 0.60 * len(seg):
            band = grow_band(wb, i, yc)           # 연속 행 수 = 두께
            if 2 <= band.rows <= 7:               # 20~70mm (선폭 30/40mm + 블러)
                theta = fit_line_angle(band)      # BEV 내 각도
                if abs(theta) < radians(20):
                    best = (band.x_near, theta); break
    return best   # x_near: base_link 기준 근단 x
```
- 출력 `stopline_dist = x_near − x_fw` (x_fw = base_link→앞바퀴 접지점 x, 휠베이스 200mm면 +0.10, 실측).
- 체커기(흑백 격자)는 longest_run 조건에서 걸러진다. "천천히" 글자·마름모는 run 끊김으로 걸러진다. 횡단보도 블록은 정지선보다 멀리 있어 가까운 것부터 찾으면 정지선이 먼저 잡힌다.

**정밀 정지 제어기**
```python
class StopLineController:
    # 목표: 앞바퀴 접지점이 정지선 근단에 오도록 (오차 0 기준, 허용 ±5cm)
    def enter(self, ctx, s_map_stop):
        self.s_target = s_map_stop - STOP_BIAS      # 지도 기반 초기 목표 (STOP_BIAS 0.0, 튜닝)
        self.n_meas = 0; self.locked = False; self.stopped_since = None
    def on_line(self, d_fw, conf, s_now):
        if d_fw < X_VIS_MIN - x_fw + 0.03: return  # 화면 하단 가장자리 측정은 버림
        s_meas = s_now + d_fw - STOP_BIAS
        if not self.locked and abs(s_meas - self.s_target) < 0.8:
            w = 0.5 if self.n_meas == 0 else 0.3
            if self.n_meas == 0: self.s_target = s_meas
            else: self.s_target = (1-w)*self.s_target + w*s_meas
            self.n_meas += 1
            if d_fw < 0.30 and self.n_meas >= 3: self.locked = True   # 이후는 odom만
    def step(self, s_now, v_meas):
        d = self.s_target - s_now
        if d <= D_DONE:                          # D_DONE = 0.008
            v_cmd = 0.0
        else:
            v_cmd = min(V_APPROACH, sqrt(2*A_BRAKE*max(d - 0.01, 0)), max(V_CREEP, 1.2*d))
        # V_APPROACH=0.18, A_BRAKE=0.25, V_CREEP=0.06 : 마지막 5cm는 0.06 m/s
        stopped = abs(v_meas) < 0.005
        self.stopped_since = (self.stopped_since or now) if (v_cmd == 0 and stopped) else None
        return v_cmd, (self.stopped_since and now - self.stopped_since > 0.3)   # 완전정지 확인
```
- 오버런 대비: 0.06m/s에서 지연 0.1s → 0.6cm. 정지 후 d < −0.03이면 0.04m/s 후진으로 보정(규정상 후진 금지 조항 없음, 단 판정 "정지선 오차 ±5cm"만 만족하면 됨 — 후진은 1회만 허용).
- 정지 중 조향은 0(차로 중앙 근처에서 들어오므로).
- 흰선을 한 번도 못 보면 지도 s(앵커 보정된 값)로 정지. 직전 앵커(M3는 M6 시작선, M1은 M1 시작선)에서 1.9m/0.9m만 odom 적분이므로 오차 ±2~4cm 예상(바퀴 미끄럼 적은 저속).

### 4.1 M5 방지턱 서행 (10점)
- `START_STRAIGHT`에서 0.35m/s로 달려 "기본 속도"를 심사위원에게 보여 준다(체커기→M5선 1.5m: 가속 0.6m/s²면 0.3s 만에 도달하므로 충분).
- M5 시작선 검출(또는 s≥2.3 폴백, 또는 `sign_slow` 3프레임 + s∈[0.8,2.3]) → v=0.15 (권장 0.35의 43%, 규정 "1/2 수준, 최대 0.2" 충족, 육안 차이 명확).
- 종료: IMU 피치(또는 가속도 z) 이벤트로 방지턱 앞·뒷바퀴 통과를 감지(피치 |Δ| > 2°가 두 번)한 뒤 0.4m 더 서행. 감지 실패 폴백: M5선 + 2.5m(마름모·글자 영역 1.0m + 여유). 방지턱 위치가 도면에 없으므로 폴백 거리는 현장 확인 후 확정.
- 방지턱 통과 불능 대비: v_cmd>0인데 0.5s 동안 odom v<0.02면 v=0.22로 1초간 증속(≤0.2 위반 감수하지 않음 → 0.20으로 제한). 지상고 24mm 미만이라 규정상 걸리지 않는다고 명시돼 있다.

### 4.2 M6 서행 유도선 (15점, 체크포인트 비례)
- 진입: k=1(우상단 코너 완료) 후 흰선(M6 시작선, Y≈1507) 검출.
- 문제: 코너 끝(Y≈1220)과 시작선 사이 직선이 약 0.29m뿐이라 "직전 헤딩"을 그 자리에서 재면 코너 잔여 회전이 섞인다.
- **결정: ψ_ref = ψ_top − π/2** (상단 7m 직선에서 잰 차로 방향을 90° 돌린 값). 우측 세로 구간이 상단 구간과 직각인 것은 도면상 사실.
- 제어:
```python
def zigzag_step(lane, pose):
    e_psi = wrap(PSI_REF - pose.yaw)
    # 지그재그 양쪽 경계는 같은 위상으로 꺾이므로(도면) da 중앙은 대체로 차로 중심. 장거리 평균만 사용.
    e_y = lowpass(lane.mean_center(x=0.3..0.9) if lane and lane.conf>0.4 else 0.0, tau=0.8s)
    e_y = clamp(e_y, -0.08, 0.08)
    w = K_PSI*e_psi + K_Y*e_y           # K_PSI=1.5, K_Y=0.8
    return v=0.15, w=clamp(w, -0.4, 0.4)
```
- 폭 최소 450mm, 차폭 220mm → 양쪽 여유 115mm. 헤딩 오차 1°면 1.7m에서 3cm 편차라 순수 헤딩유지로도 들어간다. e_y는 진입 시 측면 오프셋만 천천히 보정.
- 체크포인트 부분점수이므로 멈추지 말 것: 인식 실패여도 헤딩 유지로 끝까지 간다.
- M6 동안 M3 정지선 감시를 함께 켠다(정지선이 지그재그 끝 0.2m 뒤).

### 4.3 M3 보행자 표지판 정지 (10점)
- `M3_APPROACH`는 M6 시작선 + 1.0m부터 StopLineController를 병행 가동(지그재그 속도 0.15에서 감속 거리 충분).
- s_map_stop = s(M6 시작선) + 0.04 + 1.677 + 0.20(도면 추정, 현장 확인).
- YOLO `sign_pedestrian`: 정보성 로그만. 미검출이어도 정지한다(§2.3-1).
- 완전정지 확인(odom |v|<0.005가 0.3s) 시각 t0. **t0+3.5s에 발진** (3초 이상, 15초 이내; 0.5s 여유는 심사 스톱워치 오차 대비).
- 발진: v 0.20으로 0.5m, 횡단보도 위에서는 흰 블록 때문에 da 흔들림 → 헤딩유지(ψ_top−π/2) 우선, 이후 차로추종.

### 4.4 M7 3차선 정적 장애물 회피 (10점, 체크포인트 비례) + M2 투표

**회랑 좌표계** (진입선에서 생성)
- 원점: M7 진입선 통과 시 앞바퀴 위치의 가운데 차로 중심. x축 방향 = ψ_top − π (서쪽), y 왼쪽(남쪽 = A쪽).
- 차로 중심: `y_lane[j] = j·0.52`, j ∈ {+1(A, 왼쪽), 0(가운데), −1(B, 오른쪽)}.
- 육각형 앞 끝 x_hex ≈ 8652 − 4260 = 4.39m, 점선 시작 x≈0.29m.
- 위치 추정: odom 상대 변환 + 보정
  - 헤딩: 흰 점선/노란 외곽선 BEV 세그먼트(wline_theta)는 회랑과 평행 → `ψ_c ← ψ_c + 0.2·(θ_obs_mean)` (|θ|<15°일 때만).
  - 횡위치: 관측 선의 y를 예측 선(±0.26 점선, ±0.78 외곽선)과 최근접 연관(게이트 0.10m), `y_c ← y_c + 0.3·innovation`.
  - da는 이 구간에서 신뢰하지 않는다(라벨 기준 흔들림).

**LiDAR 장애물 지도**
```python
def update_obstacle_map(scan, pose_c):
    pts = scan_to_xy(scan, r_min=0.12, r_max=3.0)          # laser → base_link (TF 또는 파라미터)
    pts = [to_corridor(p, pose_c) for p in pts]
    pts = [p for p in pts if -0.05 < p.y_abs < 0.80*... and -0.80 < p.y < 0.80]  # 회랑 폭 1.54
    for c in euclid_cluster(pts, eps=0.06, min_pts=3):
        j = round(c.cy / 0.52)                             # 소속 차로
        obs_map.merge(Obs(x_min=c.xmin, x_max=max(c.xmax, c.xmin+0.30), lane=j), gate=0.15)
    # 정차 LIMO 길이 0.322: LiDAR는 앞면만 보므로 x_max = x_min + 0.33로 보정
```
- 장애물은 정적이므로 지도에 누적, 관측될 때마다 위치 평균. 사라진 관측은 지우지 않음(가림 때문).

**차로 DP 플래너** (매 스캔 10Hz 재계획)
```python
DX = 0.05; L_LC = 0.70; C_CHANGE = 1.0; C_NEAR = 0.5
def plan_lanes(x0, j0, obs_map, x_end, j_end_allowed):
    N = int((x_end - x0)/DX)
    blocked[k][j] = any(o.lane==j and o.x_min - 0.30 <= x0+k*DX <= o.x_max + 0.20 for o in obs_map)
    # 앞 여유 0.30(내 차 앞바퀴→앞범퍼 + 여유), 뒤 여유 0.20(차선 복귀 시 꼬리)
    cost = inf[N+1][3]; cost[0][j0] = 0
    for k in range(N):
        for j in lanes:
            if cost[k][j] == inf: continue
            if not blocked[k+1][j]: relax(k+1, j, cost[k][j] + C_NEAR*near(k+1,j))
            for jn in (j-1, j+1):
                n = int(L_LC/DX)
                if valid(jn) and k+n <= N and all(not blocked[k+i][j] and not blocked[k+i][jn] for i in range(n+1)):
                    relax(k+n, jn, cost[k][j] + C_CHANGE)
    j_best = argmin(cost[N][j] for j in j_end_allowed)     # M2 결정: A면 {+1}, B면 {-1}, 미정이면 {+1,-1}
    return backtrack(j_best)       # [(x_start_change, j_from, j_to), ...]
```
- 차로 변경 구간 경로: `y(x) = y_from + (y_to − y_from)·(3u² − 2u³)`, u = (x − x_s)/L_LC. 최대 기울기 1.5·0.52/0.70 = 1.11 → 약 48°. 차동구동이라 가능, v=0.20.
- 추종: 회랑 좌표 경로를 base_link로 변환해 Pure Pursuit(L_d=0.35).
- 히스테리시스: 이미 실행 중인 변경(u>0)은 취소하지 않는다. 새 계획 비용이 현재 계획보다 0.5 이상 작을 때만 교체.
- 경로 불가(모든 차로 막힘, 주로 가림으로 정보 부족): v=0.08로 서행하며 재계획, 3초 이상 정지 금지(15초 규칙 + 체크포인트).
- 전방 근접 안전: 내 차 앞 0.15m·폭 ±0.13m 박스 내 LiDAR 점 → 즉시 정지, 정지 1.5s 후 반대쪽으로 재계획.
- 종료: x ≥ x_hex − 0.20 시점에 차로가 ±1이어야 한다(DP 종단 조건으로 보장).

**M2 투표 (M7 상태 동안 YOLO on)**
```python
score = {'A':0.0, 'B':0.0}
for det in detections:
    if det.cls in ('sign_fork_a','sign_fork_b') and det.score >= 0.5 and det.bbox_h >= 18px:
        score['A' if det.cls=='sign_fork_a' else 'B'] += det.score
decide when max(score) >= 3.0 and max/(min+1e-3) >= 3   # 최소 약 4~6 프레임
lock at x_c >= x_hex - 1.6 (차로변경 L_LC 2회분 여유): 미결정이면 큰 쪽, 동점/0이면 param default_fork
```
- 결정 즉시 DP의 j_end_allowed를 갱신. 결정 전에는 A/B 어느 쪽이든 허용 → 결정 후 반대편이면 남은 거리 안에서 2회 변경(1.4m)이 필요하므로 lock 위치를 x_hex − 1.6으로 둔다.
- 표지판 위치를 모르므로(도면 미표기) "B/A 노면 글자"는 무시.

### 4.5 M2 갈림길 (10점)
- `M2_BRANCH`: 회랑 경로를 선택 차로 중심 y=±0.52로 x_hex_end(=8652−2520=6.13m)까지 연장한 뒤, 합류 사선(45°, x 6.13→6.69에서 y → 0)을 smoothstep으로 연결.
- 회랑 경로만 쓰면 6m odom 누적 오차가 있으므로, x ≥ x_hex + 0.3부터 seg 경로(conf>0.6, 폭 0.40~0.66)와 블렌딩 `y = (1−β)y_corr + β y_seg`, β = conf·0.7. 섬 옆 차로는 양쪽이 노란 선이라 da/ll이 일반 차로와 같다.
- 실패 조건(반대 경로 진입)을 피하는 것이 최우선이므로, M7에서 이미 해당 차로에 있어야 한다. 합류 이후 `CRUISE_TO_M8`.

### 4.6 M8 라바콘 (15점, 체크포인트 비례, 차선 판정 없음)
- 진입: k=3 + M8 시작선(흰선). 회랑 좌표 생성(x 북쪽, 원점 시작선, 차로 중심 y=0).
- 콘 검출: 회랑 내 LiDAR 클러스터, 크기 0.03~0.20m(콘 바닥 지름은 미정 → 튜닝), 점 ≥2. 콘 지도 누적(병합 게이트 0.08m).
- 경로 생성(통로 중앙선):
```python
def cone_path(cones, pose_c):
    # 진행 방향 앞 1.5m 이내 콘만
    ahead = [c for c in cones if pose_c.x - 0.2 < c.x < pose_c.x + 1.5]
    path = []
    y_prev = pose_c.y
    for x in arange(pose_c.x + 0.1, pose_c.x + 1.5, 0.1):
        L = [c for c in ahead if abs(c.x - x) < 0.35 and c.y > y_prev]    # 왼쪽 콘
        R = [c for c in ahead if abs(c.x - x) < 0.35 and c.y <= y_prev]   # 오른쪽 콘
        yl = min((c.y for c in L), default=None); yr = max((c.y for c in R), default=None)
        if yl is not None and yr is not None: y = (yl + yr)/2
        elif yl is not None: y = yl - HALF_GAP      # HALF_GAP = 0.25
        elif yr is not None: y = yr + HALF_GAP
        else: y = y_prev * 0.8                      # 콘 없으면 차로 중심 쪽으로 복귀
        y = clamp(y, y_prev - 0.08, y_prev + 0.08)  # 10cm 진행당 최대 8cm 횡이동
        path.append((x, y)); y_prev = y
    return smooth(path)
```
- 좌/우 분류 기준이 y_prev(경로 진행)라 콘이 엇갈린 슬라롬형이든 2열 통로형이든 처리한다. 콘 배치 형태는 미정이므로 현장에서 확인 후 HALF_GAP·윈도 튜닝.
- 충돌 검사: 생성 경로를 따라 차체(0.33×0.23, 여유 0.04)를 sweep, 콘과 겹치면 v=0.06 + 겹치는 쪽 반대로 y 0.05 이동 반복(최대 3회).
- v = 0.15, L_d = 0.30.
- 종료 조건: M8 종료선(흰선) 또는 x ≥ 2.06 + 0.15. 종료 0.4m 전부터 경로 목표 y를 seg 차로 중심 쪽으로 블렌딩(β 0→1)해 종료선 이후 차로 이탈 감점을 피한다.
- 흰선은 콘 바닥 마스킹 테이프와 헷갈릴 수 있으므로 M8 종료선 이벤트는 x ≥ 1.7 이후에만 인정.

### 4.7 M1 신호등 (15점)
- 진입: k=4(좌상단 코너 완료) + M1 시작선. 이후 zone v≤0.18(마름모 "천천히" 구간).
- 정지: StopLineController, s_map_stop = s(M1 시작선) + 0.04 + 0.88. 신호 색과 무관하게 **항상 정지**("정지 미이행"이 실패 조건이고, 녹색에 도착해도 정지 후 출발하면 손해가 없다).
- 신호 판정 (YOLO on, 정지 접근 중부터):
```python
class TrafficLightJudge:
    def update(self, dets, img):
        cands = [d for d in dets if d.cls == 'traffic_light' and d.score >= 0.4]
        # 방해 모니터 대응 1: 차가 정지한 뒤에는 박스 위치가 고정되어야 한다 → 트랙 ID 유지, IoU>0.5 연속 5프레임인 박스만 채택
        # 방해 모니터 대응 2: 하우징 박스 종횡비(세로형 h/w 1.8~4 또는 가로형) 파라미터, 화면 상단 60% 이내
        tl = self.tracker.best_stable(cands)
        if tl is None: return 'UNKNOWN'
        roi = img[tl.box]; thirds = split_along_long_axis(roi, 3)   # 위=red, 중=yellow, 아래=green (실물 확인 필요)
        lit = [mean_V(t) * frac_saturated(t, S>=100) for t in thirds]
        hue = dominant_hue(thirds[argmax(lit)])
        state = classify(argmax(lit), hue)          # 위치와 색상이 일치할 때만 확정
        # 보조: tl_red/tl_yellow/tl_green 박스가 tl 박스 안에 있으면 1표 추가
        return state
    # 확정 규칙: 최근 6프레임 중 GREEN ≥ 4 → GO
```
- 발진 규칙
  1. 완전정지 확인 후 최소 1.0s 정지 유지.
  2. GO가 나오면 즉시 발진(녹색 후 15초 이내 → 실제 지연 1s 미만 목표).
  3. 정지 후 20s 동안 `traffic_light`가 단 한 번도 안정적으로 잡히지 않으면(인식 완전 실패) 발진. 신호등이 보이고 RED/YELLOW면 무한 대기(녹색 전 발진은 실패 원인이 아니라고 규정에 적혀 있지는 않지만 상식적 위반으로 판정될 수 있음).
  4. `/race/override GO` 수동 개입은 대회 중 사용 금지(규정 위반 소지) — 디버그 전용.
- 발진 후 횡단보도 위는 헤딩유지 0.5m, 이후 `M4_SCAN`.

### 4.8 M4 T자 주차 (15/7/0)

**칸 좌표** (M1 정지선 앵커 기준 "주차 회랑": x 동쪽, y 북쪽(왼쪽), 원점 = 정지 시 앞바퀴 위치의 차로 중심)
- 1열 칸 중심 x_c ≈ {6350, 6870, 7390} − 3200 − (선두께 보정) ≈ {3.15, 3.67, 4.19}m, y_c = −0.58m. (도면 근사, 주차 구간선 X≈5650 검출 시 재앵커: 칸 중심 = 선 + {0.70, 1.22, 1.74}m)
- 2열 y = −1.20m.

**점유 판정** (`M4_SCAN`, v=0.15 차로추종)
```python
for each scan:
    pts = to_parking_frame(scan)
    for cell in row1:
        inner = cell.rect.shrink(0.06)
        cell.hits += count(pts in inner); cell.obs_frames += visible(cell)   # 시야각·거리 2.5m 내
occupied = cell.hits / max(cell.obs_frames,1) >= 2.0
```
- 목표 칸 선택: (1) 비어 있고 양옆(같은 열)이 점유된 칸, (2) 비어 있는 칸 중 가운데에 가까운 것, (3) 판단 불가면 param `default_cell=1`(가운데).
- 칸을 모두 관측하기 전에 정렬 위치에 도달하면 v=0.05로 서행하며 판정 완료 대기.

**정렬·회전·진입**
1. `M4_ALIGN`: 목표 x = x_c(target) − x_rc (x_rc: base_link 기준 제자리 회전 중심 오프셋, 이론상 0, 실측). LiDAR로 양옆 정차 LIMO의 서로 마주 보는 면 x_L, x_R이 보이면 x_c ← (x_L + x_R)/2 (가중 0.7). StopLine과 같은 감속 프로파일로 정지, |e_x| < 0.02.
2. `M4_ROTATE`: ψ_goal = ψ_top − 2π − π/2(남쪽). ω = clamp(2.0·e_ψ, ±0.6), |e_ψ| < 0.05에서 ω 최소 0.15(정지마찰 극복), |e_ψ| < 2°가 0.3s 유지되면 종료. 회전 반경(반대각) √(0.161²+0.110²)=0.195m < 차로 반폭 0.25m → 차로 안에서 회전 가능(중앙 정렬 전제).
3. `M4_ENTER`: 직진 거리 d = 0.58 (+ 칸 중심과 차 중심 일치). 헤딩 유지 + 측면 센터링: LiDAR ±90° 부근에서 양옆 LIMO까지 거리 dL, dR → ω = K_ψ e_ψ + 0.8·(dL − dR)/2 (양쪽 다 보일 때만). v = 0.10, 남은 거리 0.05부터 0.05m/s. 전방 0.10m 내 점(2열 LIMO) → 즉시 정지.
4. `DONE`: v=0 유지, 로그 저장.
- 여유: 칸 안쪽 480×580 vs 차체 220×322 → 좌우 각 130mm, 앞뒤 각 129mm. 목표 허용오차 ±50mm로 설계.

---

## 5. 임계값 표 (전부 튜닝 필요 표시가 없는 것은 규정·도면 값)

| 파라미터 | 초기값 | 근거 | 튜닝 |
|---|---|---|---|
| v_base | 0.35 m/s | 규정 권고 0.3~0.4 중앙 | ○ |
| v_corner | 0.28 | 커브 da IoU 0.84~0.97, 지연 감소 | ○ |
| v_slow (M5/M6) | 0.15 | 규정 ≤0.2, base의 1/2 이하 | — |
| v_zone M1 접근 | 0.18 | "천천히" 노면표시, ≤0.2 | — |
| v_M7 / v_M8 / v_M4 | 0.20 / 0.15 / 0.15 | 장애물 근접, LiDAR 10Hz에서 2cm/스캔 | ○ |
| L_d | 0.25+0.8v, [0.35,0.65] | BEV 가시 1.3m, R0.625 커브 | ○ |
| |ω|max | 1.2 rad/s (회전 0.6~0.8) | LIMO 차동 안전 범위 추정 | ○ |
| BEV 영역 | x 0.10~1.30, y ±0.60, 1cm | 차로 폭 0.5, 3차선 1.54는 부분 | ○ |
| da 폭 허용 | 0.38~0.68 m | 차로 0.50~0.53, 지그재그 0.45~0.69 | ○ |
| W_HALF | 0.26 m | 차로 0.50 + 선폭 0.02 의 절반 | — |
| 예측 경로 유효 | 0.6 s / 0.25 m | 10Hz 6프레임 | ○ |
| seg stale | 0.3 s | 3프레임 누락 | ○ |
| cmd stale (guard) | 0.25 s | 20Hz 5주기 | — |
| 흰선 V 임계 | max(170, P92) | 조명 적응 | ○ |
| 흰선 S 임계 | ≤60 | 노란 선 배제 | ○ |
| 흰선 run | ≥60% of 0.44m | 글자/마름모 배제 | ○ |
| 흰선 두께 | 2~7 px(cm) | 선폭 30/40mm | ○ |
| 앵커 윈도 | ±0.8 m | s 오차 추정 | ○ |
| STOP_BIAS | 0.00 m | 판정 해석: 앞바퀴=정지선 | ○(현장 심사 확인) |
| V_CREEP / D_DONE | 0.06 / 0.008 m | 정지 정확도 ±5cm 대비 1cm 미만 오버런 | ○ |
| A_BRAKE | 0.25 m/s² | 미끄럼 방지 | ○ |
| 완전정지 판정 | |v|<0.005 for 0.3s | 규정 "속도 0" | — |
| M3 대기 | 3.5 s | 3초 이상 + 0.5 여유, 15초 이내 | — |
| M1 최소 정지 | 1.0 s | 정지 인정 | ○ |
| M1 GREEN 확정 | 6중 4 | 모니터 오검출 억제 | ○ |
| M1 무검출 발진 | 20 s | 인식 완전 실패 시 | ○(논의 필요) |
| ψ_ref (M6) | ψ_top − π/2 | 도면 직각 | — |
| K_PSI / K_Y (M6) | 1.5 / 0.8, |ω|≤0.4 | 지그재그 반폭 여유 0.115 | ○ |
| 3차선 차로 간격 | 0.52 m | 500+20 | — |
| L_LC | 0.70 m | 횡 0.52, 최대 기울기 48° | ○ |
| 장애물 여유 앞/뒤 | 0.30 / 0.20 m | 앞바퀴→범퍼 0.06+여유 | ○ |
| LIMO 길이 보정 | +0.33 m | 정차 LIMO 길이 0.322 | — |
| M2 투표 결정 | Σscore≥3.0, 비 ≥3 | 4~6프레임 | ○ |
| M2 lock 위치 | x_hex − 1.6 m | 차로변경 2회 | ○ |
| default_fork | 'A' | 근거 없음(50%) | 경기 당일 결정 금지 |
| 콘 클러스터 | eps 0.06, 크기 0.03~0.20 | 콘 규격 미정 | ○ |
| HALF_GAP | 0.25 m | 차로 반폭 | ○ |
| 주차칸 shrink | 0.06 m | 선폭 + LiDAR 노이즈 | ○ |
| 점유 판정 | hits/frame ≥ 2 | | ○ |
| 회전 종료 | |e_ψ|<2° 0.3s | 2°면 0.58m 진입 시 2cm | — |
| 전방 비상정지 박스 | x<0.15, |y|<0.13 (주차 진입 0.10) | 차폭 0.22 | ○ |

---

## 6. 위험 요소와 폴백

| 위험 | 영향 | 대응 |
|---|---|---|
| 카메라 해상도·화각이 학습과 다름 | 전체 인식 저하 | 1280×720 실행 확인, 안 되면 크롭 + 재검증. 첫 실차 작업 |
| seg FPS < 8 (YOLO 동시) | 지연 증가, 커브 이탈 | YOLO 구간 한정 실행, 지연 보상, v 상한을 FPS에 연동 `v ≤ 0.035·FPS` |
| 커브 da 끊김 | 차로 이탈 −1 | ll 폴백 → 예측경로 → 코너 피드포워드 ω=−v/0.625 |
| 3차선 da 붕괴 | M7 이탈·접촉 | M7은 da 미사용, 회랑 좌표 + 점선 보정 + LiDAR |
| 정차 LIMO가 가려 다음 장애물 미관측 | 막다른 차로 | 지도 누적 + 10Hz 재계획 + 서행(0.08)·3s 내 재발진 |
| 갈림길 표지판 미검출 | M2 0점(50%) | 투표 lock 지연, default_fork, 로그로 사후 원인 확인 |
| 흰선 미검출 | 정지 오차 증가 | 직전 앵커 + odom(1~2m 적분, 예상 ±3cm) |
| 흰선 오검출(글자·마스킹 테이프) | 조기 정지/상태 점프 | s 윈도, 두께·연속성·각도·2프레임 조건 |
| odom 미끄럼(방지턱·제자리회전) | s 오차 | IMU yaw 사용, 앵커 재정렬, 회전 중 s 미적분 |
| IMU 드리프트 | ψ_top 기반 헤딩 오차 | 직선 구간마다 ψ_top 갱신(α=0.05) |
| 신호등 옆 모니터 | 오발진(실패) | 하우징 박스 안정성 + 위치-색 일치 + 6중4 |
| 라바콘 배치 미정(슬라롬/통로) | 전도 −1/개 | y_prev 기준 좌우 분류로 두 형태 공통 처리, 현장 튜닝 |
| 주차 칸 지정 방식 미정 | 0점 | 점유 기반 선택 + default_cell, 대회 전 질의 |
| LiDAR 장착 방향·각도 부호 | 전 미션 좌우 반전 | 첫날 손으로 물체 놓고 TF 검증, `laser_yaw_offset`/`flip` 파라미터 |
| 프로세스 중단 | 폭주 | cmd_guard 0.25s stale 정지 + MCU 자체 정지 |
| 15초 규칙 | 미션 0점 | 정상 흐름에서 정지 상태는 M3(3.5s)/M1(녹색 대기)뿐, 그 외 정지 3s 이상 금지 로직 |

---

## 7. 구현·검증 순서

### 7.1 보정 주행 (지도 확정)
1. 수동(조이스틱)으로 1바퀴, 흰선 이벤트·s·ψ_cum을 로그 → `ANCHORS` yaml 자동 생성.
2. 같은 bag으로 lane_geometry 오프라인 재생해 conf<0.5 구간 목록화.

### 7.2 단계별 목표
1. cmd_guard + 차로추종(상단 직선·코너) → 이탈 0회.
2. 흰선 검출 + StopLineController 단독 반복 20회, 앞바퀴-선 오차 분포 측정.
3. 상태기계 전체를 YOLO 없이(M2=param, M1=타이머 대체) 완주.
4. LiDAR 미션(M7/M8/M4) 단독 반복.
5. YOLO 통합, FPS 측정 후 속도 상한 결정.

### 7.3 패키지 구조 (구현 예정)
```
autorace_msgs/            LaneState.msg, RaceState.msg
autorace_perception/      seg_node.py, yolo_node.py, lane_geometry_node.py, bev.py, whiteline.py
autorace_control/         race_controller.py, states/*.py, pure_pursuit.py, stopline.py,
                          lidar_utils.py, lane_dp.py, cone_path.py, parking.py, cmd_guard_node.py
config/                   bev_H.yaml, anchors.yaml, params.yaml
launch/                   race.launch.py (start_state 인자)
```

---

## 8. 원자료에 없어 확인이 필요한 항목
- 방지턱 실제 위치(도면에 없음), 서행 표지판 위치.
- 보행자/갈림길/신호등/주차 표지판의 설치 위치·높이·실물 디자인(10-31 기준 제작 전).
- 신호등 램프 배열(세로/가로) 및 신호 전환 방식(심사위원 수동?).
- 라바콘 크기·배치 형태, 정차 LIMO 7대 배치.
- 주차 "지정 구역"이 어떻게 지정되는지(빈칸 = 지정인지).
- 정지선 판정 기준: 앞바퀴가 선의 근단/중앙/원단 중 어디에 있어야 ±5cm인지.
- LIMO Pro 실측 치수, 카메라·LiDAR 장착 위치(base_link 오프셋).
