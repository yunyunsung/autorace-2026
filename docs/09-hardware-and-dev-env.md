# 09 하드웨어와 개발 환경

## 차량

| | |
|---|---|
| 차체 | WeGo LIMO Pro, Ackermann 모드. 축거 200, 윤거 175, 전장 322, 전폭 220 mm |
| 컴퓨터 | Jetson Orin Nano |
| 카메라 | Dabai DC1, 1280×720 약 30 fps. 바닥에서 0.19m, 뒷바퀴 축에서 앞으로 0.255m, 아래로 6.5° |
| 라이다 | YDLidar 2D (`/scan`, 10Hz). 뒷바퀴 축에서 앞으로 0.198m |
| IMU·odom | `limo_base` 드라이버. 요는 IMU 자이로 적분을 씀 (odom 요는 ±16% 틀림) |
| 구동 명령 | `/limo/ack_cmd` (AckermannDrive) 하나 |

## 소프트웨어

- Ubuntu 22.04, ROS 2 Humble, C++17 (`ament_cmake`), colcon
- 인지 엔진: TensorRT FP16 (로봇의 TensorRT 10.3), CUDA
- 모델 도구·분석 도구: Python (`tools/`)
- 개발 PC에도 같은 ROS 2 Humble을 설치해 빌드, gtest, 가짜 입력 시험을 하고, 카메라·라이다·모터가 필요한 시험만 로봇에서 했습니다.

## 실차 명령: `tools/ar.bash`

`source ~/autorace2026/tools/ar.bash` 한 줄로 명령이 생깁니다. 대회장에서 실수를 줄이려고 명령을 몇 개로 줄였습니다.

| 명령 | 하는 일 |
|---|---|
| `up` | 센서·구동부 확인(없으면 켬) → 휠·odom 초기화 → 주행 노드 새로 띄움. 정지 상태로 대기. 새 노드가 센서와 연결 안 됐으면 한 번 다시 띄움 |
| `up1` \~ `up8` | 미션 하나만. `go` 하면 그 미션 시작점에서 출발하고 끝나면 섬 |
| `up9` | 미션 없이 차선 주행만 |
| `go` / `gorec` | 출발 / bag 녹화 시작 뒤 6초 뒤 출발 |
| `stop` | 정지. 다시 `go` 하면 지금 미션 시작점부터 (규정 재출발과 같음) |
| `end` / `off` | 주행 로직만 끔 / 전부 끔 |

노드는 백그라운드로 돌고 로그는 `~/ar_logs/<이름>.log` 에 남습니다.

## 녹화와 분석

- 녹화(`gorec`)는 로컬 `~/bags` 에 1GB 단위로 나눠 저장하고, 끝날 때 그 주행의 `race.log` 를 bag 폴더에 복사합니다.
  미션 노드가 판단할 때마다 로그 한 줄(예: 3차선 `[PATH] rows 3, seg 33/114 clean, cost 1.571 | pass ...`)을 남겨서 bag과 로그만으로 그 순간의 판단을 다시 그릴 수 있습니다.
- 카메라 원본도 기록합니다(표지판 학습용, `AR_REC_RAW=0` 이면 뺌).
- 대회 기간 동안 bag 수십 개를 거의 매 주행마다 분석해 값을 고쳤습니다. 설정 파일 주석에 근거 bag 이름이 남아 있습니다(예: `arall_1118_130652`).

분석 도구:

| 도구 | 하는 일 |
|---|---|
| `tools/bag_viz.py`, `tools/live_bev.py` | bag·실시간 BEV 확인 |
| `tools/three_lane_viz.py`, `tools/three_lane_map_viz.py` | 3차선 bag 재생 분석 영상 |
| `tools/bag_eval/` | bag에서 영상 추출, 오프라인 분할, 차선 평가 |
| `src/ar_cones/tools`, `src/ar_parking/scripts` | 미션별 bag 재생 |
| [`tools/portfolio_viz`](../tools/portfolio_viz) | 이 문서들의 bag 재구성 GIF (대회 뒤 정리용) |
