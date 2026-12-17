# 문서 안내

## 새로 쓴 문서

다음 대회를 준비하는 팀이라면 이 순서로 읽으면 됩니다.

| 순서 | 문서 | 이런 걸 알 수 있음 |
|---|---|---|
| 1 | [01-competition.md](01-competition.md) | 대회 규정, 미션 8개, 트랙, 어려웠던 점 |
| 2 | [02-system-architecture.md](02-system-architecture.md) | 노드 구성, GPS 없이 미션 구간 정하기, 명령 선택과 이어받기, 패키지 규칙 |
| 3 | [03-perception.md](03-perception.md) | HybridNets 멀티태스크, 모델 버전, **조명에 강건한 인지(수집·증강·검증)**, 표지판 분류기 |
| 4 | [04-lane-driving.md](04-lane-driving.md) | BEV 경로, Pure Pursuit, 카메라가 못 보는 코너, 곡선별 튜닝 |
| 5 | [05-three-lane.md](05-three-lane.md) | 3차선 차선 추적, 통과점 경로, 잠금, 갈림길 |
| 6 | [06-calibration.md](06-calibration.md) | 카메라 내부·외부, pitch, 라이다 정합, 재측정 방법 |
| 7 | [07-tensorrt.md](07-tensorrt.md) | **후보 4종 FP16 비교와 모델 선정**, 엔진 만들기, C++ 추론, 검증 |
| 8 | [08-other-missions.md](08-other-missions.md) | 방지턱, 서행, 보행자, 라바콘, 신호등, 주차 |
| 9 | [09-hardware-and-dev-env.md](09-hardware-and-dev-env.md) | 차량, 실차 명령, 녹화와 분석 도구 |
| 10 | [10-lessons-learned.md](10-lessons-learned.md) | **실차 기록으로 다시 본 실패와 수정** |
| 11 | [11-timeline.md](11-timeline.md) | 날짜별 진행 |

### 시간이 없다면

- 3차선을 만든다면: 05와 10의 1\~5번.
- 조향을 만진다면: 04를 읽고 `src/ar_lane_follower/config/lane_follower.yaml` 주석부터.
- 차를 새로 받았다면: 06의 순서대로 보정하고 `vehicle.yaml` 한 곳만 고칩니다.
- 새 모델을 올린다면: 07의 엔진 입출력 형식과 검증 표.

### 문서 속 값에 대해

모든 값은 본선 코드(`5edef2d`) 기준입니다. 날짜가 붙은 값은 그날의 기록이라 지금 값과 다를 수 있습니다.
실차로 확인한 값인지, 시뮬레이션·bag 재생으로만 확인한 값인지 구분해서 적었습니다.

## 팀 원자료 (그대로 둠)

| 경로 | 내용 |
|---|---|
| [team-readme.md](team-readme.md) | 팀 저장소의 원래 README (패키지 구조, 개발 규칙) |
| `Autorace2026_규정집_v3.pdf` | 대회 규정집 (11/12 v3, 기준 문서) |
| `Autorace2026_mission_detail_draft.docx.pdf` | 미션 상세 (9/28 초안) |
| `2026Track*` | 트랙 도면 (PDF/DWG/DXF/PNG, 10m × 6m) |
| `LIMO 로봇 기능 현황.pdf` | 차량 기능 점검 (10/26) |
| `meetings/` | 팀 회의 안건·결과 |
| `parking/` | T자 주차 설계 자료, 구간 초기화 방법론 |
| `superpowers/` | 설계 문서(`specs/`)와 구현 계획(`plans/`) |
| `lane-control.md`, `HANDOFF.md` | 차선 주행 진행 기록과 인계 문서 |
| `debate/`, `curve_debate/`, `Autorace2026_제어로직_토론요약.md` | 차선 추종 제어 설계 토론 기록 |
