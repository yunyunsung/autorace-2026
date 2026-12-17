# ar_fork_sign

갈림길 A/B 표지판 확인. M7(3차선) 동안 인지 검출 중 **표지판류 후보**를 원본 영상(1280×720)에서 잘라
분류기(A / B / 없음)로 확인하고, **프레임당 최대 1개**를 `/ar/perception/fork_signs`로 냅니다.
M7(`ar_static_obstacle`)은 `detections_topic`을 이 토픽으로 두고, 지금처럼 sign_A·sign_B 프레임 수를 세서 방향을 정합니다.

왜: 11-16 실차 bag에서 같은 B 표지판이 인지에서 sign_B 138회, slow 114회, sign_A 34회로 흔들렸습니다.
인지는 640×360으로 줄여서 보고 합성 표지판으로 배웠기 때문입니다. 설계는
[`docs/superpowers/specs/2026-11-16-fork-sign-classifier-design.md`](../../docs/superpowers/specs/2026-11-16-fork-sign-classifier-design.md).

```
/ar/perception/detections (낮은 문턱) ─┐
/camera/color/image_raw (1280×720) ───┼─ 후보 → 원본 크롭 → 흑백·CLAHE·96px → 분류기 → 1개 ─→ /ar/perception/fork_signs → M7
/ar/mission_state (M7 일 때만 켬) ────┘
```

- 분류기: 고정 ResNet18 특징 + 선형층, ONNX를 `cv::dnn`(CPU)으로 실행. 학습·내보내기는
  [LimoPro_FOSCAR_Vision](https://github.com/mastic-choi/LimoPro_FOSCAR_Vision)의 `scripts/train_fork_cls.py`.
- 모델 파일은 git에 없습니다. Vision 레포 사전 릴리즈 [`fork-sign-v0.1`](https://github.com/mastic-choi/LimoPro_FOSCAR_Vision/releases/tag/fork-sign-v0.1)
  (원 바깥 가림 증강 모델, 검증 전, 실차 bag 2개로만 시험)에서 받아 로봇의 `~/ar_models/fork_sign.onnx`에 둡니다(`model_path` 기본값).
  ```bash
  mkdir -p ~/ar_models && gh release download fork-sign-v0.1 -R mastic-choi/LimoPro_FOSCAR_Vision -p 'fork_sign.onnx*' -D ~/ar_models --clobber
  ```
  노드가 켜질 때 `분류기 읽음: …/fork_sign.onnx`가 나오면 분류기로, `분류기를 못 읽음 … 통과 모드`가 나오면 예전처럼 동작합니다.
- **통과 모드**: 모델을 못 읽으면 경고를 남기고 인지의 sign_A·sign_B를 그대로 냅니다. 이때 M7은 예전과 같게 동작합니다.
- 분류기가 있어도 **영상이 `image_timeout`(0.5 s) 넘게 안 오거나** 추론이 실패한 프레임은 통과 모드로 냅니다(M7 이 표지판을 통째로 못 받지 않게).
  분류기가 "없음"이라고 한 프레임은 빈 결과입니다(인지 오답 — 파란 원통을 sign_A 등 — 을 막으려고).
- **끄기**: `ros2 launch ar_bringup autorace.launch.py use_fork_sign:=false` → 이 노드를 띄우지 않고 M7 은 `/ar/perception/detections` 를 직접 셉니다.
  `ar_fork_sign` 이 설치돼 있지 않아도(빌드 실패 등) 같은 식으로 나머지는 뜹니다. 노드가 죽으면 launch 가 1 s 뒤 다시 띄웁니다.
- 크롭·전처리 규칙은 Vision 레포 `scripts/fork_crop_rule.py`와 같아야 합니다(같은 숫자를 양쪽 테스트가 확인).

## Subscribed Topics

| 토픽 | 타입 | 설명 |
|---|---|---|
| `/ar/mission_state` (`mission_topic`) | `ar_msgs/MissionState` | `active_missions`일 때만 아래 둘을 구독 |
| `/ar/perception/detections` (`det_topic`) | `ar_msgs/DetectionArray` | 640×360 좌표, 입력 영상 header 그대로 |
| `/camera/color/image_raw` (`image_topic`) | `sensor_msgs/Image` | rgb8·bgr8. 최근 `image_buffer`장, stamp로 검출과 짝 |

## Published Topics

| 토픽 | 타입 | 설명 |
|---|---|---|
| `/ar/perception/fork_signs` (`out_topic`) | `ar_msgs/DetectionArray` | 검출 프레임마다 1개(빈 것 포함). 표지판이면 sign_A/sign_B 1개, score = 분류기 확률, 박스는 인지 박스 |
| `~/debug` | `sensor_msgs/Image` | `publish_debug`일 때만. 후보 크롭과 A/B/없음 확률 |

## Parameters

| 이름 | 기본값 | 설명 |
|---|---|---|
| `active_missions` | [7] | 켜는 미션 번호 |
| `candidate_classes` | sign_A, sign_B, slow, parking, pedestrian, bump | 후보로 받을 인지 클래스 |
| `candidate_min_score` | 0.05 | 후보 점수 하한 (인지 `det_score_thresh`와 같게) |
| `max_candidates` | 5 | 프레임당 분류할 최대 후보 수 |
| `crop_margin`, `crop_min_px` | 0.3, 64 | 크롭 여유 비율, 최소 한 변 [원본 px] |
| `input_size` | 96 | 분류기 입력 [px] |
| `model_path` | `~/ar_models/fork_sign.onnx` | 분류기 ONNX. 없으면 통과 모드 |
| `min_prob`, `min_margin` | 0.6, 0.2 | max(pA,pB) 하한, \|pA−pB\| 하한. 못 넘거나 확신 있는 A·B 후보가 같이 있으면 그 프레임은 빈 결과. softmax 라 min_prob ≥ (1+min_margin)/2 면 min_margin 은 안 걸림. `ros2 param set` 으로 바로 바뀜 |
| `image_buffer`, `stamp_tol` | 15, 0.005 | 영상 버퍼 장수, stamp 허용 차 [s]. 검출이 영상보다 먼저 오면 그 영상이 올 때까지 기다렸다가 분류 |
| `image_timeout` | 0.5 | 영상이 이만큼 안 오면(토픽 이름 오류·카메라 끊김) 그 프레임은 통과 모드(인지 sign_A/B 그대로) [s] |
| `publish_debug` | false | `~/debug` 발행 |

## 시험

```bash
colcon build --packages-select ar_fork_sign --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select ar_fork_sign && colcon test-result --verbose
# 실제 모델로 분류기 테스트까지: AR_FORK_SIGN_MODEL=~/ar_models/fork_sign.onnx colcon test --packages-select ar_fork_sign
```
