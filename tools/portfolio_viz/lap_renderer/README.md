# 인지·판단·제어 한 바퀴 시각화 영상

    ./make_video.sh <출력.mp4> <bag폴더> [<bag폴더> ...]

예) 전체 주행 + 주차만 녹화한 bag 이어 붙이기

    ./make_video.sh ~/Downloads/lap.mp4 "~/Downloads/2026 오토레이스 - 최우수상/bags/arall_1118_135742" "~/Downloads/2026 오토레이스 - 최우수상/bags/ar4_1118_135516"

- 평상시(미션 0): 인지(카메라+HybridNets v6 마스크) / 판단(BEV+DA 무게중심 경로) / 제어(Pure Pursuit) 3패널
- 미션 구간: 미션 전용 3패널. 미션 진입·완료는 좌측 상단 작은 알림 (영상은 멈추지 않음)
- 3차선: race.log 의 `Frenet 좌표 고정`·`[PATH] … pass …` 기록으로 고정 지도 위에 실제로 고른 경로를 그림
  (통과점은 로그 그대로, 통과점 사이 곡선은 노드 규칙으로 다시 그린 근사). race.log 가 없으면 3차선은 평상시 화면.
- 주차: /parking/debug 자세 + race.log 의 칸 판정·모서리 여유
- 값은 모두 bag·race.log 에서 읽음 (DA·차선·흰 가로선 마스크만 오프라인 추론)

파일: extract_all.py(bag 추출) → infer.py(HybridNets v6) → render_lap.py(+three_lane_view.py, park_view.py) → assemble.py
작업 폴더: ./work/<bag이름>/ (data, frames). 화면을 고친 뒤 다시 그리려면 frames 폴더를 지우고 다시 실행.
환경: ./env (venv, HybridNets 코드, hybridnets_mt_v6_best.pt). PY / HYB / WEIGHT / WORK / WORKERS 환경변수로 바꿀 수 있음.
