<div align="center">

<img src="media/contest_poster.jpg" width="340" alt="2026 AUTO RACE 스케일카 자율주행 경진대회 포스터">

# AutoRace 2026 · LIMO 스케일카 자율주행

**1/10 스케일카가 방지턱 · 보행자 · 3차선 장애물 · 갈림길 · 라바콘 · 신호등 · 주차 8개 미션을 한 바퀴에 통과하기까지**

<br>

🏆 <b>최우수상 (한국연구재단 이사장상)</b>

<sub>2026 AUTO RACE 스케일카 자율주행 경진대회 (CO-SHOW) · 2026.11.19 – 20 광주 김대중컨벤션센터 · 팀 FOSCAR</sub>

<br>

<img src="https://img.shields.io/badge/ROS2-Humble-5B4BDB?style=for-the-badge&logo=ros&logoColor=white&labelColor=1F1A3A" height="22" alt="ROS2">
<img src="https://img.shields.io/badge/LIMO_Pro-Jetson_Orin_Nano-7E52D6?style=for-the-badge&logo=nvidia&logoColor=white&labelColor=1F1A3A" height="22" alt="Jetson">
<img src="https://img.shields.io/badge/TensorRT-FP16_C++-A855C7?style=for-the-badge&logo=nvidia&logoColor=white&labelColor=1F1A3A" height="22" alt="TensorRT">
<img src="https://img.shields.io/badge/HybridNets-multitask-D2589B?style=for-the-badge&labelColor=1F1A3A" height="22" alt="HybridNets">
<img src="https://img.shields.io/badge/C++17-ament__cmake-EE7A5A?style=for-the-badge&logo=cplusplus&logoColor=white&labelColor=1F1A3A" height="22" alt="C++17">

</div>

## 차량이 본 한 바퀴

<div align="center">

<img src="media/bag_lap.gif" width="900" alt="rosbag 으로 재구성한 한 바퀴: 카메라 인지와 주행 궤적">

<sub>11-18 연습 주행 rosbag(<code>arall_1118_135742</code>)을 다시 그린 화면, 3배속. 왼쪽은 카메라 영상 위 HybridNets 주행가능영역(초록)·차선(빨강)·흰 가로선(주황)과 표지판 검출,
오른쪽은 odom 거리와 IMU 요로 적분한 궤적입니다. 지나간 구간이 미션 색으로 채워집니다.</sub>

</div>

### 실제 주행 (2026-11-19, 대회장 현장 촬영)

<div align="center">
<table>
  <tr>
    <td align="center"><img src="media/run_three_lane_fork.gif" height="360" alt="현장 촬영: 3차선 정차 LIMO 회피 후 갈림길 A 진입"></td>
    <td align="center"><img src="media/run_cones.gif" height="360" alt="현장 촬영: 라바콘 협로 통과"></td>
  </tr>
  <tr>
    <td align="center"><sub><b>3차선 정차 LIMO 회피 → 갈림길 A(위쪽 길) 진입</b></sub></td>
    <td align="center"><sub><b>라바콘 협로</b></sub></td>
  </tr>
</table>
</div>

### 본선 주행 (2026-11-20, 중계 화면)

<div align="center">
<table>
  <tr>
    <td align="center"><img src="media/race_three_lane_fork.gif" height="200" alt="본선 3차선 장애물 회피와 갈림길 진입"></td>
    <td align="center"><img src="media/race_cones.gif" height="200" alt="본선 라바콘 구간"></td>
  </tr>
  <tr>
    <td align="center"><sub><b>3차선 정차 LIMO 회피 → 갈림길 A(위쪽 길) 진입</b></sub></td>
    <td align="center"><sub><b>라바콘 협로</b></sub></td>
  </tr>
</table>
</div>

## 개요

<table>
  <tr><td width="90"><b>과제</b></td><td>10m × 6m 트랙을 시계방향으로 한 바퀴 돌며 미션 8개를 순서대로 수행 (제한 10분, 미션마다 15초 안에 진입·출발)</td></tr>
  <tr><td><b>차량</b></td><td>WeGo LIMO Pro (Jetson Orin Nano, Dabai DC1 카메라 1280×720, YDLidar 2D 라이다, IMU, Ackermann 조향)</td></tr>
  <tr><td><b>스택</b></td><td>ROS 2 Humble · C++17 패키지 20여 개 · HybridNets 멀티태스크(차선·주행가능영역·흰 가로선·표지판/신호등 검출) · TensorRT FP16 · Pure Pursuit</td></tr>
  <tr><td><b>결과</b></td><td>🏆 <b>최우수상 (한국연구재단 이사장상)</b></td></tr>
  <tr><td><b>내 역할</b></td><td><b>3차선 장애물 회피</b> · <b>차선 주행 조향</b> · <b>카메라·라이다 캘리브레이션</b> · <b>TensorRT FP16 배포·모델 선정</b> · <b>조명에 강건한 인지 데이터</b><br>갈림길 A/B 판정 뒤 진입 경로</td></tr>
</table>

팀원 넷이 차 한 대를 나눠 쓰며 거의 모든 기능을 같이 만들었습니다. 아래 "내 파트"는 제가 중심에 있던 일이고, 대부분 팀원과 함께 실차에서 맞췄습니다.

## 내 파트

### 핵심 1. 3차선 정적 장애물 회피 → [docs/05](docs/05-three-lane.md)

<div align="center">
<img src="media/bag_three_lane.gif" width="900" alt="3차선 장애물 회피: 고정 지도 위 통과점과 5차 곡선 경로">
</div>

정차한 LIMO 7대가 놓인 3차선 직선 구간을 닿지 않고 지나 갈림길 표지판이 가리키는 쪽으로 빠져나가는 미션입니다.

- **차선 바꾸기 FSM에서 경로 계획으로 바꿨습니다.** 처음(11-10)에는 차선 중심 3개 중 하나로 옮겨 가는 KEEP/CHANGE/STOP FSM이었습니다.
  시뮬레이션에서 차선 변경 한 번에 약 2m를 쓰고, 변경 중 목표 차선이 막히면 속도 0으로 잠겨 15초 규정에 걸렸습니다.
  11-13부터는 라이다 장애물을 고정 지도의 상자로 기억하고, 장애물 줄마다 **옆 통과점**을 잡아 5차 다항식으로 잇습니다.
  닿는 길이, 곡률 초과, 여유 부족을 비용으로 매겨 가장 싼 경로를 고릅니다.
- **차선 위치는 칼만 필터로 추적합니다.** 카메라 BEV는 3차선을 한 번에 다 못 봅니다(0.6m 앞에서 폭 ±0.15m).
  그래서 DA·차선 마스크 점을 "0.52m 간격 평행선 묶음"에 한 번에 맞추고, 그 결과를 불확실도에 맞춰 반영합니다.
  고정 비율 보정은 첫 장이 25\~30° 틀리자 4초 넘게 못 고쳐 차가 차선 밖으로 나갔고(so_1113_230258), 칼만 필터는 0.3\~0.5초 안에 고칩니다.
- **갈림길 판정 결과로 경로를 다시 짭니다.** 표지판 분류기(팀원 작업)의 A/B 결과를 프레임 수로 세어 먼저 6표가 된 쪽으로 확정합니다.
  확정되면 섬(가상 장애물)을 반대쪽 차로까지 넓혀 앞의 LIMO 회피도 그 차로로 끝나게 합니다.
- 폐루프 시뮬레이션(무작위 배치 40개 × 시작 자세 9가지)에서 통과 93%, 정지 0, 도로 이탈 0이었습니다(`test_pass_planner` 기록, 실차 검증과는 별개).

### 핵심 2. 차선 주행 조향 → [docs/04](docs/04-lane-driving.md)

<div align="center">
<img src="media/bag_lane.gif" width="820" alt="차선 주행: DA 마스크에서 BEV 경로, Pure Pursuit 목표점과 곡률">
</div>

미션 구간이 아닐 때와 방지턱·서행·보행자·신호등 미션에서는 차선 주행 노드가 차를 몹니다. 최고 속도는 1.1 m/s입니다.

- **경로**: 주행가능영역(DA) 마스크를 바닥 좌표로 펴고, 전방 띠마다 무게중심을 찍어 2차식으로 맞춥니다. 띠가 모자라면 차 앞 고리 안 무게중심으로 갑니다.
- **조향**: Pure Pursuit(Ld 1.25m, 곡률 = 2.75·2y/Ld²)에 IMU 요레이트 감쇠를 더했습니다. 영상 지연은 odom으로 보상합니다.
- **카메라가 못 보는 코너**: 카메라가 낮아 반경 0.5\~0.6m 코너에서는 차선이 화면 밖으로 빠져 경로가 실제보다 완만하게 나옵니다.
  그래서 코너 래치(우회전이 이어지면 최소 반경 유지), 코너 보조("어디서부터"는 거리, "언제 시작"은 경로, "언제 끝"은 IMU 방향),
  보행자 정지선 → 3차선 진입 코너의 odom·IMU 회전을 붙였습니다.
- **곡선별 값**: 곡선 구간을 출발선부터의 거리로 정하고 구간마다 속도·조향 배율을 따로 둡니다. 첫 곡선은 조향 배율 1.4에서 바깥 노란 선을 밟고(차선 중심에서 +0.26m),
  1.7에서 안쪽으로 붙어 그 사이 1.55로 정했습니다.

### 핵심 3. 카메라·라이다 캘리브레이션 → [docs/06](docs/06-calibration.md)

<div align="center">
<img src="media/bag_calib.gif" width="820" alt="카메라 영상과 BEV 위에 투영한 라이다 점">
</div>

모든 노드가 같은 바닥 좌표(뒷바퀴 축 중앙, x 전방, y 왼쪽)를 쓰도록 카메라와 라이다를 처음부터 끝까지 맞췄습니다.

- 체커보드 내부 보정 도구를 만들어 30장으로 재투영 오차 0.38px(검증 0.44px)를 얻었습니다.
- 카메라 높이·위치는 줄자로, pitch는 바닥 스티커·타일 격자·bag 속 시작선으로 맞췄습니다. 처음 정한 4.4°는 한 거리 스티커로만 맞춰
  pitch와 높이가 서로 구분되지 않은 값이었고, 여러 근거가 0.5° 안에서 맞는 6.5°로 바꿨습니다.
- 라이다는 상자를 여러 자리에 세워 BEV 바닥선과 비교해 맞췄습니다(상자 4곳 RMS 1.05cm, 최대 1.9cm).
- 보정값은 `ar_bringup/config/vehicle.yaml` 한 곳에 모아 차선·주차·정지선·시작선 노드가 같은 값을 쓰게 했습니다.

### 핵심 4. TensorRT FP16 최적화와 모델 선정 → [docs/07](docs/07-tensorrt.md)

<div align="center">
<img src="media/model_compare_fp16.jpg" width="820" alt="차선 인지 모델 4종을 TensorRT FP16 으로 바꿔 Jetson 에서 잰 정확도와 속도">
<br><sub>차선 인지 후보 4종을 TensorRT FP16으로 바꿔 Jetson Orin Nano(15W, 실시간 카메라)에서 잰 결과. 정확도는 test 542장의 DA / 차선 IoU입니다.</sub>
</div>

- **모델 선정**: 후보 4종(YOLOPv2, HybridNets, TwinLiteNet+, YOLOP)을 모두 FP16 엔진으로 바꿔 같은 test 542장과 같은 차에서 비교했습니다.
  YOLOPv2가 DA IoU 0.9481, 20.3 fps로 가장 높았지만 HybridNets와 차이는 DA 0.0005, 차선 0.004에 불과했습니다.
  HybridNets는 같은 네트워크에 **검출 머리(바운딩박스)** 가 있어 표지판·신호등까지 한 번에 볼 수 있어 최종 채택했고, 멀티태스크 모델(차선·주행가능영역·흰 가로선·검출 12종)로 키웠습니다.
- **FP16 변환 검증**: 네 모델 모두 PyTorch 대비 전체 IoU 차이가 최대 0.0001이었습니다. 최종 모델 v6는 `.pt` 대비 마스크 1−IoU 최대 0.0044(기준 0.005), 표지판 분류기 엔진은 ONNX 대비 확률 차 최대 0.0006입니다.
- **C++ 노드**: 인지 노드를 Python에서 C++ TensorRT + CUDA 전처리·후처리로 옮겨 27.0 fps에서 29.1 fps(카메라 29.9 fps)가 됐습니다. 추론 외 단계는 합쳐 1.6ms입니다.
- `.pt → ONNX → FP16 엔진` 도구와 엔진 입출력 형식을 맞춰, 모델을 설정 한 줄로 바꿔 끼울 수 있게 했습니다. 시험주행 날(11-18) 하루에 v4 → v5 → v6로 바꿀 수 있었던 이유입니다.

### 핵심 5. 조명에 강건한 인지 데이터 → [docs/03](docs/03-perception.md#조명에-강건한-인지)

<div align="center">
<table>
  <tr>
    <td align="center"><img src="media/light_test.gif" height="260" alt="LED 조명을 비추며 차량 카메라 데이터를 모으는 장면"></td>
    <td align="center"><img src="media/lighting_failure_grid.jpg" height="260" alt="빨간 조명과 어두운 조명에서 주행가능영역이 사라지는 프레임"></td>
  </tr>
  <tr>
    <td align="center"><sub><b>조명 데이터 수집</b>: 빨강·파랑 LED를 직접 비추며 주행</sub></td>
    <td align="center"><sub><b>조명 시험에서 본 실패</b>: 빨간 조명(redout)·어두운 조명(darkout)에서 DA(초록)가 사라지는 프레임</sub></td>
  </tr>
</table>
</div>

대회장은 보라·파랑 LED 벽, 광고 모니터, 바닥 반사 때문에 연습장과 색이 전혀 달랐습니다. 조명이 바뀌면 모델이 주행가능영역을 통째로 놓치는 프레임이 생겼고(오른쪽 그림), 차선 주행은 경로를 잃으면 멈춥니다.

- **수집**: LED 조명을 차에 직접 비추며 빨간 조명·어두운 조명·색이 섞인 조명에서 주행 데이터를 모았고, 시험주행 날에는 대회장 bag을 녹화했습니다.
- **증강**: 색상·채도·밝기(HSV) 흔들기, 과노출, 조명 번짐, 바닥 반사 띠, 모션 블러에 더해, 대회장 사진을 색 견본으로 바닥과 배경의 색 분포를 따로 옮기는 **대회장 조명 증강**을 썼습니다.
  증강 시안 v3에서 대회장 사진과의 거리(특징 공간 FD)가 원본 224에서 86으로 줄었습니다(대회장 사진끼리 37).
- **검증**: 시험셋 점수만 보지 않고 대회장 bag 전체 프레임에 돌려 DA가 한 프레임이라도 통째로 꺼지면 탈락시켰습니다. 최종 v6는 11-18 대회장 bag 11개를 모두 통과했습니다.

### 그 외

- **갈림길 진입**: 3차선 구간에서 확정한 방향으로 섬을 지난 뒤, 합류 코너를 코너 보조로 돌아 라바콘 입구 가운데로 넣었습니다. → [docs/05](docs/05-three-lane.md#갈림길)

## 시스템 한눈에

```mermaid
flowchart LR
    CAM[카메라 1280×720] --> PER[ar_lane_perception<br/>HybridNets · TensorRT FP16<br/>DA · 차선 · 흰 가로선 · 검출]
    PER --> PLAN[ar_lane_planner<br/>BEV 차로 중심 경로]
    LIDAR[라이다] --> LP[ar_lidar<br/>base_link 점]
    ODOM[odom · IMU] --> MM[ar_mission_manager<br/>출발선부터 거리 + 흰 시작선]
    MM -- 미션 번호 --> SW[ar_plan_switch]
    PLAN --> SW
    LP --> M7[ar_static_obstacle<br/>3차선 · 갈림길]
    PER --> M7
    LP --> MN[다른 미션 노드<br/>라바콘 · 주차 · 신호등 …]
    SW --> CTRL[ar_lane_follower<br/>Pure Pursuit · 코너 보조]
    CTRL --> CS[ar_cmd_switch<br/>명령 하나만]
    M7 --> CS
    MN --> CS
    CS --> BASE[limo_base · 20Hz]
```

미션 매니저가 지금 어느 미션 구간인지 정하고, 명령 선택 노드가 그 미션의 명령 하나만 차에 보냅니다. → [docs/02](docs/02-system-architecture.md)

## 시행착오 하이라이트

실차 bag 기록과 커밋 메시지에서 다시 정리했습니다. → **[docs/10-lessons-learned.md](docs/10-lessons-learned.md)**

| | 무슨 일이 있었나 |
|---|---|
| 잠기는 FSM | 차선 변경 중 목표 차선이 막히면 속도 0으로 멈춰 15초 규정에 걸림 → 경로 계획으로 교체 |
| 첫 장을 믿은 추적 | 첫 프레임이 25\~30° 틀리자 고정 비율 보정이 4초 넘게 못 고침 → 칼만 필터 |
| 가까운 굵은 선 | 3차선 입구의 굵은 노란 선이 픽셀 수로 진짜 점선을 이겨 축이 18\~40° 틀어짐 → 바닥 길이로 세기 |
| 한 거리로 맞춘 pitch | 스티커 한 거리로 정한 4.4°는 pitch·높이가 구분 안 된 값 → 여러 근거가 맞는 6.5° |
| 카메라가 못 보는 코너 | 코너 안에서 차선이 화면 밖으로 빠져 경로가 직진으로 나옴 → 거리·경로·IMU로 나눈 코너 보조 |
| 넘겨받는 순간 | 미션 노드가 끝나는 순간 뒤에서 계산하던 차선 명령이 넘어가 조향 +0.5 → −0.4 → 이어받기 규칙 |

## 문서

| 문서 | 내용 |
|---|---|
| [01 대회 개요](docs/01-competition.md) | 미션 8개, 배점, 규칙, 트랙 |
| [02 아키텍처](docs/02-system-architecture.md) | 노드 구성, 미션 매니저, 명령 선택, 패키지 규칙 |
| [03 인지](docs/03-perception.md) | HybridNets 멀티태스크, 조명에 강건한 인지(수집·증강·검증), 모델 버전, 표지판 분류기 |
| [04 차선 주행](docs/04-lane-driving.md) | BEV 경로, Pure Pursuit, 코너 래치·보조, 곡선별 튜닝 |
| [05 3차선 장애물 회피](docs/05-three-lane.md) | 차선 추적, 통과점 경로, 잠금, 갈림길 |
| [06 캘리브레이션](docs/06-calibration.md) | 카메라 내부·외부, 라이다 정합, 재측정 방법 |
| [07 TensorRT](docs/07-tensorrt.md) | 후보 4종 FP16 비교와 모델 선정, 엔진 만들기, C++ 추론, 검증 |
| [08 다른 미션](docs/08-other-missions.md) | 방지턱, 서행, 보행자, 라바콘, 신호등, 주차 |
| [09 하드웨어·환경](docs/09-hardware-and-dev-env.md) | 차량, 실행 명령, 녹화, bag 시각화 |
| [10 시행착오](docs/10-lessons-learned.md) | 실차 기록으로 다시 본 실패와 수정 |
| [11 타임라인](docs/11-timeline.md) | 11-04 \~ 11-20 날짜별 진행 |

## 저장소 구성

```
├── src/              대회 코드 (ROS 2 패키지 20여 개, 수정 없음)
├── tools/            보정·분석 도구 (camera_calib, lane_model, bag 분석)
│   └── portfolio_viz/  이 README 의 bag 재구성 GIF 를 만드는 스크립트 (새로 추가)
├── tests/            저장소 수준 시험
├── docs/             01~11 새로 쓴 문서 + 팀 원자료 (규정집, 도면, 설계 문서, 토론 기록)
│   └── team-readme.md  팀 저장소의 원래 README
├── media/            GIF, 포스터
└── CREDITS.md        원본 저장소와 팀
```

## 크레딧

팀 FOSCAR가 함께 만든 코드입니다. 원본은 팀 저장소 [smoony0226/autorace2026](https://github.com/smoony0226/autorace2026)이고,
이 저장소는 본선 코드를 스냅샷으로 담고 문서를 새로 정리한 개인 기록입니다. 자세한 출처는 [CREDITS.md](CREDITS.md)에 있습니다.
