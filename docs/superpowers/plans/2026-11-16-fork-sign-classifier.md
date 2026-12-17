# 갈림길 표지판 분류기 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** M7이 받는 갈림길 표지판 신호를 "프레임당 최대 1개, 원본 크롭 분류기가 확인한 A 또는 B"로 바꾼다.

**Architecture:** 새 패키지 `ar_fork_sign`이 M7 동안만 원본 영상·검출을 구독하고, 표지판류 후보를 1280 원본에서 잘라
고정 ResNet18 특징 + 선형 분류기(ONNX, `cv::dnn` CPU)로 A/B/없음을 가른 뒤 `/ar/perception/fork_signs`로 낸다.
M7은 yaml의 `detections_topic`만 바꾼다. 학습 도구는 `tools/fork_sign/`(Python).

**Tech Stack:** C++17, ROS 2 Humble, OpenCV 4.5.4 (`dnn`, `imgproc`), gtest / Python 3, torch·torchvision(맥 venv), rosbags, onnx.

**Spec:** `docs/superpowers/specs/2026-11-16-fork-sign-classifier-design.md`

## Global Constraints

- 패키지는 `src/ar_fork_sign/package.xml`. 루트 `README.md`와 `src/README.md` 패키지 표에 `ar_fork_sign`을 넣는다(`tests/test_repo_layout.py`).
- 로직은 ROS를 모르는 라이브러리 `ar_fork_sign_logic`, 토픽 연결은 `src/fork_sign_node.cpp`. 로직은 gtest 먼저.
- 설정은 `config/fork_sign.yaml`. README에 Subscribed / Published / Parameters 표.
- 분류기 입력 규칙(파이썬·C++ 같아야 함): 크롭 → 흑백(`rgb8`이면 RGB2GRAY, `bgr8`이면 BGR2GRAY) → 96×96 `INTER_AREA`
  → CLAHE(clip 2.0, 타일 4×4) → float /255 → 텐서 1×1×96×96. 출력 softmax [A, B, 없음].
- 크롭 규칙(파이썬·C++ 같아야 함): 검출 좌표 중심을 원본 크기로 키우고, 한 변 = max(w·sx, h·sy)·(1 + 2·margin),
  최소 `min_px`, `side_i = lround(side)`, `x = lround(cx − side/2)`, 영상보다 크면 `min(img_w, img_h)`로 줄이고
  `x ∈ [0, img_w − side_i]`, `y ∈ [0, img_h − side_i]`로 밀어 넣는다(크기 유지). margin 0.3, min_px 64.
- 좌우 반전 증강 금지. 모델 파일은 git에 넣지 않는다(`model_path`는 yaml, 기본 `~/ar_models/fork_sign.onnx`).
- 빌드·테스트는 ros2dev(`orb -m ros2dev bash -lc '...'`). 커밋은 사용자 확인 후, push는 사용자 요청 시에만.
- 데이터·venv는 저장소 밖 `~/Documents/autorace2026/분석/fork_sign_1116/`(`bags/`, `data/`, `venv/`).

## Review Focus

1. 검출 stamp에 맞는 영상이 버퍼에 없음(카메라 지연·드롭) → 그 프레임은 빈 결과, 죽지 않음. (Task 1 `StampBuffer` 테스트)
2. 모델 파일 없음·깨짐 → 경고 후 통과 모드(원래 sign_A/sign_B를 그대로 냄). (Task 1 `passthrough` 테스트, Task 2 load 실패 테스트)
3. 영상 가장자리·아주 작은·뒤집힌 박스(x2 ≤ x1) → 영상 안의 정사각 크롭, 뒤집힌 박스는 후보에서 뺌. (Task 1)
4. 영상이 1280×720이 아님(640×360 등) → 배율을 실제 크기로 계산. (Task 1 `crop_rect` 배율 1 테스트)
5. M7을 나갔다 다시 들어옴 → 구독 해제 시 버퍼 비움, 예전 영상과 짝짓지 않음. (Task 1 `clear` 테스트, Task 3 노드)

---

### Task 1: 로직 라이브러리 (후보·크롭·고르기·버퍼)

**Files:**
- Create: `src/ar_fork_sign/{package.xml,CMakeLists.txt}`, `include/ar_fork_sign/fork_sign_logic.hpp`, `src/fork_sign_logic.cpp`
- Test: `src/ar_fork_sign/test/test_fork_sign_logic.cpp`

**Interfaces (namespace `ar_fork_sign`):**
- Produces:
  - `struct Box {int class_id; std::string class_name; float score; float x1, y1, x2, y2;};` (검출 좌표)
  - `struct Rect {int x, y, w, h;};` `struct CropParams {double margin; int min_px;};`
  - `std::vector<int> select_candidates(const std::vector<Box> &, const std::vector<std::string> & classes, float min_score, int max_n);` 점수 내림차순 인덱스, x2≤x1·y2≤y1 제외
  - `Rect crop_rect(const Box &, int det_w, int det_h, int img_w, int img_h, const CropParams &);`
  - `struct Probs {float a, b, none;};` `struct Pick {int index; int class_id; float prob;};` (index −1 = 없음, class_id 1 = SIGN_A, 2 = SIGN_B)
  - `Pick pick_sign(const std::vector<Probs> &, float min_prob, float min_margin);` max(a,b)가 가장 큰 후보, `max ≥ min_prob && |a−b| ≥ min_margin`일 때만
  - `std::vector<Box> passthrough(const std::vector<Box> &);` sign_A·sign_B만 그대로
  - `template <class T> class StampBuffer {explicit StampBuffer(size_t cap); void push(int64_t ns, T); std::optional<T> find(int64_t ns, int64_t tol_ns) const; void clear();};`

- [ ] **Step 1: 실패하는 테스트**

```cpp
TEST(CropRect, ScalesCenterAndMargin) {   // 640x360 검출 → 1280x720, margin 0.3, min_px 64
  EXPECT_EQ(crop_rect({1,"sign_A",.5f,300,100,320,120}, 640,360,1280,720,{0.3,64}), (Rect{588,188,64,64}));
}
TEST(CropRect, MinSize) { EXPECT_EQ(crop_rect({1,"",.5f,300,100,305,105},640,360,1280,720,{0.3,64}), (Rect{573,173,64,64})); }
TEST(CropRect, ShiftsInsideAtCorner) { EXPECT_EQ(crop_rect({1,"",.5f,630,0,640,10},640,360,1280,720,{0.3,64}), (Rect{1216,0,64,64})); }
TEST(CropRect, SameSizeImageScaleOne) { EXPECT_EQ(crop_rect({1,"",.5f,300,100,340,140},640,360,640,360,{0.3,32}), (Rect{288,88,64,64})); }
TEST(SelectCandidates, ClassesScoreOrderAndDegenerate) {
  // slow 0.4, parking 0.2(문턱 0.25 미만), sign_B 0.6, 뒤집힌 sign_A, traffic_light → {2, 0}
}
TEST(PickSign, ConfidentA)  { EXPECT_EQ(pick_sign({{.7f,.2f,.1f}}, .6f, .2f).class_id, 1); }
TEST(PickSign, NoneWins)    { EXPECT_EQ(pick_sign({{.2f,.1f,.7f}}, .6f, .2f).index, -1); }
TEST(PickSign, SmallMargin) { EXPECT_EQ(pick_sign({{.62f,.30f,.08f}}, .6f, .4f).index, -1); }
TEST(PickSign, BestOfTwo)   { auto p = pick_sign({{.65f,.1f,.25f},{.05f,.9f,.05f}}, .6f, .2f); EXPECT_EQ(p.index,1); EXPECT_EQ(p.class_id,2); }
TEST(PickSign, Empty)       { EXPECT_EQ(pick_sign({}, .6f, .2f).index, -1); }
TEST(Passthrough, KeepsOnlyAB) { /* sign_A, slow, sign_B → sign_A, sign_B */ }
TEST(StampBuffer, ExactToleranceEvictClear) {
  // cap 2: push 100,200,300 → find(100,0) 없음(밀려남), find(203,5) = 200, find(250,5) 없음, clear 후 find(300,0) 없음
}
```

- [ ] **Step 2:** ros2dev에서 `colcon build --packages-select ar_fork_sign --cmake-args -DBUILD_TESTING=ON && colcon test --packages-select ar_fork_sign` → 컴파일 실패 확인
- [ ] **Step 3:** `fork_sign_logic.cpp` 구현 (크롭은 Global Constraints 규칙 그대로)
- [ ] **Step 4:** 같은 명령 → `colcon test-result --verbose` 0 failures
- [ ] **Step 5:** 변경 스테이징 (커밋은 사용자 확인 후)

### Task 2: 분류기 래퍼 (`cv::dnn`)

**Files:**
- Create: `include/ar_fork_sign/sign_classifier.hpp`, `src/sign_classifier.cpp`
- Test: `test/test_sign_classifier.cpp`

**Interfaces:**
- Consumes: `Probs` (Task 1)
- Produces:
  - `cv::Mat preprocess(const cv::Mat & crop, bool rgb, int size);` → CV_8UC1 size×size (흑백 → INTER_AREA → CLAHE 2.0/4×4)
  - `class SignClassifier {bool load(const std::string & onnx, int size); bool loaded() const; std::vector<Probs> classify(const std::vector<cv::Mat> & gray96);};` 한 번에 N×1×96×96 블롭, 출력 N×3

- [ ] **Step 1: 실패하는 테스트**: `Preprocess.ShapeTypeAndChannelOrder`(빨강 단색 RGB vs BGR 입력의 흑백값이 다름, 결과 96×96 CV_8UC1),
      `SignClassifier.LoadMissingFileReturnsFalse`(`loaded()==false`, `classify`는 빈 벡터), `SignClassifier.RealModelIfPresent`
      (`AR_FORK_SIGN_MODEL` 환경변수가 없으면 GTEST_SKIP, 있으면 3개 확률 합 ≈ 1)
- [ ] **Step 2:** 빌드·테스트 → 실패 확인
- [ ] **Step 3:** 구현 (`cv::dnn::readNetFromONNX`, 예외는 잡아서 false, `blobFromImages(…, 1/255.0)`)
- [ ] **Step 4:** 테스트 통과
- [ ] **Step 5:** 스테이징

### Task 3: 노드, 설정, README

**Files:**
- Create: `src/fork_sign_node.cpp`, `config/fork_sign.yaml`, `README.md`
- Modify: `README.md`(루트), `src/README.md` 패키지 표

**Interfaces:**
- Consumes: Task 1·2 전부
- Produces: 노드 `fork_sign_node`(이름 `fork_sign`), 출력 `/ar/perception/fork_signs` `ar_msgs/DetectionArray`

파라미터(기본값): `mission_topic` `/ar/mission_state`, `det_topic` `/ar/perception/detections`, `image_topic` `/camera/color/image_raw`,
`out_topic` `/ar/perception/fork_signs`, `active_missions` [7], `candidate_classes` [sign_A, sign_B, slow, parking, pedestrian, bump],
`candidate_min_score` 0.05, `max_candidates` 5, `crop_margin` 0.3, `crop_min_px` 64, `input_size` 96, `min_prob` 0.6, `min_margin` 0.2,
`image_buffer` 8, `stamp_tol` 0.005 [s], `model_path` `~/ar_models/fork_sign.onnx`, `publish_debug` false.

- [ ] **Step 1:** 노드 작성: 미션 상태로 영상·검출 구독 생성/해제(해제 시 버퍼 `clear`), 영상은 `rclcpp::SensorDataQoS()`,
      검출마다 stamp 짝 → 후보 → 크롭 → 분류 → `pick_sign` → 1개(또는 빈) `DetectionArray` 발행. 모델 로드 실패면 `RCLCPP_WARN` 후 `passthrough`.
      `~` 는 `$HOME`으로 펼친다. 확정 결과는 `RCLCPP_INFO_THROTTLE`로 남긴다.
      `publish_debug`면 `/ar/fork_sign/debug`(`sensor_msgs/Image` bgr8)에 후보 크롭을 가로로 붙이고 각 크롭 위에 pA/pB/없음을 쓴다.
- [ ] **Step 2:** ros2dev 빌드 + 기존 테스트 통과, `python3 -I` 로 `tests/test_repo_layout.py`의 `test_*` 직접 호출(맥, 저장소 안) → 통과
- [ ] **Step 3:** 스모크: ros2dev에서 노드 실행(모델 없음) → "통과 모드" 경고, 가짜 `MissionState`(7) + 가짜 검출·영상 발행 시 `fork_signs`에 sign_A만 나옴
- [ ] **Step 4:** 스테이징

### Task 4: 학습 데이터 (합성 + bag 크롭)

**Files:**
- Create: `tools/fork_sign/crop_rule.py`, `tools/fork_sign/synth_crops.py`, `tools/fork_sign/bag_crops.py`, `tools/fork_sign/test_crop_rule.py`, `tools/fork_sign/README.md`

**Interfaces:**
- Produces: `crop_rule.crop_rect(box, det_w, det_h, img_w, img_h, margin=0.3, min_px=64) -> (x, y, w, h)`,
  `crop_rule.preprocess(crop, rgb: bool, size=96) -> np.ndarray(uint8, size×size)`.
  데이터 폴더: `data/<source>/<label>/*.png`(label ∈ A, B, none) + `data/<source>/crops.csv`(파일, 원본, 시각, 트랙, 클래스, 점수, 라벨).
- `synth_crops.py <dataset_root> <out>`: train/val/test/test_venue/test_bag의 sign_A·sign_B → A·B, 다른 표지판류·신호등 박스와 무작위 배경 → none. 640 영상이므로 크롭 규칙의 배율 1.
- `bag_crops.py <bag> <msg_dir> <out> --sign A|B`: M7 구간(± 2 s), 표지판류 검출(≥ 0.10, 녹화 문턱) 후보, 같은 stamp의 압축 영상에서 크롭,
  IoU ≥ 0.3 + 시간 간격 ≤ 0.3 s로 트랙 묶기, 트랙별 몽타주 `tracks/<id>.png`. 라벨은 `--track-labels id=sign|none,...`로 주고 sign이면 `--sign`의 A/B.

- [ ] **Step 1:** `test_crop_rule.py`: Task 1 CropRect 4개와 같은 숫자(파이썬 `round`는 짝수 반올림이라 쓰지 않고, lround와 같게 `int(math.copysign(math.floor(abs(v) + 0.5), v))`), preprocess 결과 shape·dtype
- [ ] **Step 2:** `python3 -I tools/fork_sign/test_crop_rule.py` → 실패 확인 → 구현 → 통과
- [ ] **Step 3:** 합성 크롭 생성, bag 030233(B) 크롭·트랙 몽타주 생성 → 트랙 라벨링(몽타주를 보고 표지판/없음)
- [ ] **Step 4:** 스테이징 (데이터는 저장소 밖)

### Task 5: 학습·내보내기·일치 확인

**Files:**
- Create: `tools/fork_sign/train.py`, `tools/fork_sign/export_onnx.py`, `tools/fork_sign/check_dnn.py`

- `train.py <data_dirs...> --val <dirs> --out <dir>`: ResNet18(ImageNet) 특징 추출부 고정. 첫 conv를 1채널로 접는다
  (가중치 = Σ_c W[:,c]/std_c, 편향 = −Σ W·mean/std; 이후 학습·실행 모두 이 접힌 모델을 쓴다). 512 특징 → `nn.Linear(512, 3)`, 가중 교차엔트로피,
  증강(밝기·대비·블러·축소 후 확대·JPEG·위치 ±10%, 반전 없음)은 특징을 뽑기 전에 여러 벌. 출력: 혼동행렬(소스별), `head.pt`.
- `export_onnx.py <head.pt> <out.onnx>`: 접힌 ResNet18 + Linear + Softmax, opset 11, 입력 `input` 1×1×96×96(N 가변), 출력 `prob`.
  기준 입력 16장과 torch 출력 `ref.npz` 저장.
- `check_dnn.py <onnx> <ref.npz>`: `cv2.dnn`으로 같은 입력 → 최대 오차 < 1e-4. **ros2dev의 OpenCV 4.5.4로 실행**.

- [ ] **Step 1:** venv(`분석/fork_sign_1116/venv`)에 torch, torchvision, onnx, opencv-python, rosbags, numpy 설치
- [ ] **Step 2:** 학습. 합격선: 실차 bag 크롭(학습에 안 쓴 bag)과 `test_venue`에서 A↔B 혼동 0건, 표지판 재현율 ≥ 90%
- [ ] **Step 3:** 내보내기 → ros2dev `check_dnn.py` 통과 → Task 2 `RealModelIfPresent` 통과
- [ ] **Step 4:** 스테이징

### Task 6: 연결 (설정·launch)

**Files:**
- Modify: `src/ar_lane_perception/config/lane_perception.yaml`(`det_score_thresh` 0.05, `det_max` 100),
  `src/ar_static_obstacle/config/static_obstacle.yaml`(`detections_topic: "/ar/perception/fork_signs"`),
  `src/ar_bringup/launch/autorace.launch.py`(M7 노드 옆에 `Node(package='ar_fork_sign', executable='fork_sign_node', name='fork_sign', output='screen', parameters=[cfg('ar_fork_sign', 'fork_sign.yaml')])`, 상단 노드 표 주석에 한 줄)
- Modify: `src/ar_bringup/package.xml`(`<exec_depend>ar_fork_sign</exec_depend>`)

- [ ] **Step 1:** 수정 후 ros2dev `colcon build --packages-up-to ar_bringup` + `colcon test --packages-select ar_bringup ar_fork_sign ar_lane_perception` 통과,
      `tests/test_lane_perception_params.py` 맥에서 직접 호출 통과
- [ ] **Step 2:** bag 재생 확인: ros2dev에서 030233 재생 + 노드(실제 모델) → `fork_signs`에 sign_B만, sign_A 0건
- [ ] **Step 3:** 사용자에게 결과·커밋 여부 확인
