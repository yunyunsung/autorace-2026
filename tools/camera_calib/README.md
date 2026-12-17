# camera_calib: LIMO 카메라 보정 도구 (Python, 데이터 도구)

체커보드로 내부 보정(K, D)을, 바닥에 눕힌 체커보드나 지면 표식으로 외부 보정(장착 위치, 자세)을 한다.
LIMO Pro 치수는 [limo-viewer](https://github.com/smoony0226/limo-viewer)의 위키 공식값(축거 200, 윤거 175, 전장 322, 전폭 220mm)을 쓴다.
뷰어에서 실측 전 추정으로 표시한 카메라 높이·위치는 쓰지 않고, 줄자 실측값(cam_x 0.244m, 높이 0.19m)을 초기값으로 쓴다.
좌표: 원점은 뒷바퀴 축 중앙 바로 아래 바닥, x 전방, y 왼쪽, z 위. 회전 Rz(yaw)·Ry(pitch)·Rx(roll), 양의 pitch 가 하향.

| 명령 | 하는 일 | 출력 |
|---|---|---|
| `capture` | 카메라 토픽이나 bag에서 보드 프레임을 자세별로 수집 | PNG |
| `intrinsic` | K, D 계산, 학습에 쓰지 않은 이미지로 검증 | ROS camera_calibration 형식 YAML (plumb_bob) |
| `board-points` | 바닥에 눕힌 보드의 교차점을 지면 표식 CSV로 추출 (앞쪽 변 양 끝 교차점만 실측) | CSV |
| `points` | 영상에서 지면 표식을 클릭해 CSV 작성 | CSV |
| `extrinsic` | 장착 위치와 자세, 표식을 하나씩 뺀 거리 오차, BEV 확인 이미지(차체·앞바퀴 판정선 표시) | YAML, PNG, lane_follower 파라미터 |

각 명령의 인자는 `python3 calib_tool.py <명령> -h`.

## 예 (LIMO, 체커보드 13x9 교차점, 칸 4cm)

```bash
python3 calib_tool.py capture --topic /camera/color/image_raw --cols 13 --rows 9 --out data/limo --show
python3 calib_tool.py intrinsic --images data/limo --cols 13 --rows 9 --square 0.04 --name limo --out result/limo.yaml
python3 calib_tool.py board-points --image data/ground.png --cols 13 --rows 9 --square 0.04 \
  --left 0.75 0.24 --right 0.75 -0.24 --intrinsic result/limo.yaml --out result/limo_points.csv
python3 calib_tool.py extrinsic --intrinsic result/limo.yaml --points result/limo_points.csv \
  --name limo --image data/ground.png --out result/limo_extrinsic.yaml --bev-out result/limo_bev.png
```

바닥 보드는 앞쪽 교차점 줄이 뒷바퀴 축에서 0.6~1.0m일 때만 검출된다(합성 시험 기준). 카메라가 낮아 보드가 납작하게 보이기 때문이다.

## 결과

`result/limo.yaml`: 2026-11-05 LIMO 1280x720 내부 보정. 30장, 학습 재투영 0.38px, 검증 0.44px, 커버리지 62%.
공장 camera_info 대비 fx +1.5%, cy −12.9px. 외부 보정은 아직 하지 않았다.

## 시험

```bash
python3 test_calib_tool.py      # 합성 영상: 좌표 규칙, 내부·외부 보정 복원
python3 test_ground_board.py    # LIMO 기하에서 바닥 보드 검출 거리와 외부 보정 정확도
```
