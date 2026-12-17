# 갈림길 A/B 표지판: 낮은 문턱 후보 + 원본 크롭 + 3클래스 분류기 (2026-11-16)

## 왜

- 갈림길 방향은 M7(`ar_static_obstacle`)이 정한다. M7은 `/ar/perception/detections`에서 sign_A/sign_B(점수 0.3 이상)가
  보인 프레임 수를 세고, 먼저 `fork_sign_frames`(6)가 된 쪽으로 확정한다.
- 이 검출은 640×360으로 줄인 영상에서 나오고, 모델은 합성 표지판(`synth_signs_v2`)으로 배웠다.
- 11/16 03:02 실차 bag(`arall_1116_030233`, 표지판 B를 노트북 화면에 띄움)의 M7 구간(36–58 s)에서 같은 B 표지판이
  sign_B 138회, slow 114회, sign_A 34회로 잡혔다. 파란 원통은 parking으로 잡혔다.
  즉 박스는 대체로 찾지만 **A/B 클래스가 흔들린다**.
- 교수님 제안: 검출 문턱을 낮춰 후보를 늘리고, 늘어난 오탐은 크롭을 2단계 분류기에 넣어 거른다.

## 목표 / 비목표

- 목표: M7이 받는 표지판 신호를 "프레임당 최대 1개, 분류기가 확인한 A 또는 B"로 바꾼다.
- 목표: 인지 노드(`ar_lane_perception`)·M7 코드를 건드리지 않는다. 바꾸는 건 yaml 두 줄과 launch 한 줄.
- 비목표: HybridNets 재학습, 갈림길 주행 로직 변경, M7 확정 규칙 변경.
- 실패로 보는 것: 새 노드가 죽거나 모델이 없을 때 M7이 아무것도 못 받아 표지판을 놓치는 것.
  → 모델을 못 읽으면 원래 sign_A/sign_B 검출을 그대로 넘긴다(통과 모드).

## 방식 (고른 것)

1. **새 노드 + M7 토픽만 교체 (채택)**: `ar_fork_sign`이 확인한 표지판을 `/ar/perception/fork_signs`
   (`ar_msgs/DetectionArray`)로 내고, M7의 `detections_topic`만 바꾼다. 되돌리기는 yaml 한 줄.
2. 인지 노드 안에서 크롭·분류: 영상을 두 번 안 받지만 모든 미션이 쓰는 노드를 대회 전날 고친다. 버림.
3. M7 코드에 분류기를 넣기: 실차 튜닝 중인 팀원 코드와 충돌. 버림.

분류기는 사용자가 **② 사전학습 CNN 특징(고정) + 선형 분류기**를 골랐다(① 픽셀 선형, ③ 파인튜닝 대비).
학습은 선형층만, 특징은 ImageNet ResNet18의 전역 평균 풀링 출력(512).

## 설계

### 런타임 `src/ar_fork_sign` (C++17, 팀 규칙: ROS 없는 로직 + gtest, 설정은 yaml, README에 입출력 표)

- 켜는 조건: `/ar/mission_state`의 `mission_id`가 `active_missions`([7])에 있을 때만 원본 영상·검출을 구독한다.
  끝나면 구독을 끊는다(나머지 주행 동안 비용 0).
- 입력: `/camera/color/image_raw`(rgb8 1280×720, sensor QoS depth 1 → 최근 `image_buffer`장 링버퍼),
  `/ar/perception/detections`(640×360 좌표, 입력 header 그대로).
- 짝짓기: 검출 header.stamp와 같은 stamp의 영상(허용 `stamp_tol`). 없으면 그 프레임은 빈 결과.
- 후보: 표지판류 클래스(`candidate_classes`: sign_A, sign_B, slow, parking, pedestrian, bump) 중
  `candidate_min_score` 이상, 점수 순 최대 `max_candidates`개.
- 크롭: 박스를 원본 해상도로 키우고(×2) 사방 `crop_margin`(0.3) 여유, 최소 `crop_min_px` 정사각, 영상 안으로 자름.
- 분류: 흑백 → 96×96(INTER_AREA) → CLAHE → ONNX(`cv::dnn`, CPU). 출력 확률 [A, B, 없음]. 정규화는 ONNX 안에 있다(첫 conv 에 접음).
- 고르기: 후보 중 max(pA, pB)가 가장 큰 것. 그 값이 `min_prob` 이상이고 |pA − pB| ≥ `min_margin`이면
  그 클래스로 1개 낸다. 아니면 빈 결과.
- 출력: `/ar/perception/fork_signs`(`DetectionArray`, 검출 header 그대로, 640×360 좌표, score = 분류기 확률).
  활성 중 매 검출 프레임마다 1개 낸다(빈 것 포함).
- 통과 모드: 모델 로드 실패면 경고 후 원래 sign_A/sign_B 검출을 그대로 낸다.
- 디버그(선택 `publish_debug`): 후보 크롭과 확률을 붙인 이미지.

### 학습 도구 `tools/fork_sign/` (Python, 맥/PC)

- `bag_crops.py`: bag → M7 구간(± 여유)의 표지판류 후보 → 원본 JPEG에서 같은 규칙으로 크롭 → IoU 추적으로 트랙 묶기
  → 크롭·`crops.csv`·트랙별 몽타주. 라벨은 bag 단위 표지판(A|B)과 트랙 라벨(표지판/없음)로 정한다.
- `synth_crops.py`: `synth_signs_v2` 라벨에서 A/B 크롭 + 다른 클래스·배경 크롭을 "없음"으로.
- `train.py`: 크롭 → (흑백·CLAHE) → 고정 ResNet18 특징 → 선형층(로지스틱 회귀) 학습.
  증강: 밝기·대비·블러·축소 후 확대·JPEG·위치 흔들기. **좌우 반전 없음**(A를 뒤집으면 B가 아님).
  평가는 bag 단위로 나눈 실차 크롭, `test_venue`, `test_bag`.
- `export_onnx.py`: 정규화 + ResNet18 + 선형 + softmax를 opset 11 ONNX로. `cv2.dnn`과 torch 출력 일치 확인.

### 설정 변경

- `ar_lane_perception/config/lane_perception.yaml`: `det_score_thresh` 0.10 → 0.05, `det_max` 50 → 100.
  검출을 쓰는 다른 노드는 M7(0.3)과 신호등(0.3)뿐이고 둘 다 자체 문턱으로 다시 거른다.
- `ar_static_obstacle/config/static_obstacle.yaml`: `detections_topic` → `/ar/perception/fork_signs`.
- `ar_bringup/launch/autorace.launch.py`: `ar_fork_sign` 노드 추가.
- 모델 파일은 git에 넣지 않는다. 경로는 yaml `model_path`(로봇 홈 아래), scp 또는 release로 옮긴다.

## 제약

- 대회: 11/17 17–20 자유연습, 11/18 연습, 11/19 14:00 1차. 오늘 밤 구현, 11/17 밤 실물 데이터로 재학습.
- 로봇: Jetson Orin Nano, JetPack 6(CUDA 12.6, TRT 10.3), ROS 2 Humble. 인지가 GPU를 쓰므로 분류기는 CPU.
- ros2dev(OpenCV 4.5.4, dnn 있음)에서 빌드·테스트. 로봇 OpenCV 버전은 현장에서 확인.
- 표지판은 한 번 주행(bag) 안에서는 바뀌지 않는다(사용자 확인). 주행마다 바뀔 수 있다.

## 제가 정한 것 (확인 부탁)

- ResNet18: OpenCV 4.5 `dnn`에서 확실히 도는 연산만 쓴다.
- 인지 문턱 0.05: 0.02까지 내리면 후보가 늘어 분류기 부담·오탐 위험이 커져 중간값으로 시작.
- 활성 구간은 M7만. M2 구간에는 표지판을 지나친 뒤다.
- 프레임당 1개만 낸다: M7의 "양쪽 다 세기"를 코드 수정 없이 막는다.

## 빌더에게 남긴 것

- 크롭 여유·최소 크기, `min_prob`·`min_margin` 기본값은 bag 평가로 정한다.
- 트랙 묶기 IoU 문턱, 증강 세기.
