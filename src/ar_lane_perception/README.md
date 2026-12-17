# ar_lane_perception

카메라 영상 → 주행 가능 영역(da)·차선(ll) 마스크, 엔진에 있으면 흰 가로선(sl) 마스크. TensorRT C++ 로 FP16 엔진을 돌리고, 전처리·후처리는 CUDA 커널.

- 로직: `TrtSegmenter`(`trt_segmenter.hpp/cpp`), `seg_kernels.hpp/cu` — ROS 를 모른다
- 노드: `lane_perception_node` — 토픽·파라미터만
- 엔진은 저장소 밖 `engine_dir` 에 둔다 (`tools/lane_model` 의 `export_trt.py` 가 만든다)

## Subscribes
| 토픽 (파라미터) | 타입 |
|---|---|
| `/camera/color/image_raw` (`input_topic`) | sensor_msgs/Image (rgb8/bgr8, 16:9. 640x360 이 아니면 INTER_AREA 로 줄임) |

## Publishes
| 토픽 (파라미터) | 타입 |
|---|---|
| `/ar/lane/da_mask` (`da_topic`) | sensor_msgs/Image mono8 640x360, 0/255, 입력 header 그대로 |
| `/ar/lane/ll_mask` (`ll_topic`) | 같은 형식 |
| `/ar/lane/sl_mask` (`sl_topic`) | 같은 형식. 흰 가로선(정지선·주차 시작선·칸 가로선). **엔진에 `sl_prob` 출력이 있을 때만** (`ar_parking` 이 시작선·칸 선을 이것으로 잡는다) |
| `/ar/lane/overlay` (`overlay_topic`) | sensor_msgs/Image bgr8 (`publish_overlay` 일 때만, 디버그) |
| `/ar/perception/detections` (`det_topic`) | `ar_msgs/DetectionArray`: multitask 검출 머리 12클래스 (표지판·신호등 몸체·불빛·LIMO·콘). 박스는 640x360 좌표, 점수 내림차순, 입력 header 그대로. **엔진에 `det_boxes`·`det_scores` 출력이 있을 때만** |

### 객체 검출 출력 (`det_boxes`·`det_scores`) 켜기
`hybridnets_mt_v2`·`hybridnets_mt_v3`·`hybridnets_mt_v3real` 엔진을 **다시 export** 하면 출력이 다섯 개가 된다 (`da_prob, ll_prob, sl_prob, det_boxes, det_scores`).
- `det_boxes` 1xNx4: 앵커마다 디코딩·자른 박스 x1 y1 x2 y2 [px, 640x384 입력] (N = 46035), `det_scores` 1xNx12: 클래스 확률.
- 노드가 학습 평가(HybridNets `utils.postprocess`)와 같은 절차로 고른다: 앵커마다 최대 클래스, 점수 > `det_score_thresh`, 클래스별 NMS (`det_iou_thresh`), 최대 `det_max` 개 (`src/detection.cpp`).
- 옛 엔진도 그대로 돌고 "검출 출력이 없음" 경고만 낸다. 반대로 검출 출력이 있는 엔진을 옛 설정으로 돌려도 남는 출력은 버리는 버퍼에 묶여 멈추지 않는다.
- 문턱 0.10: 낮게 두고 신호등 미션 노드가 몸체 박스 안 불빛만 골라 판정한다. 로봇 카메라 1.2 m 에서 불빛 점수 중앙값은 v3real 빨강 0.90·노랑 0.95·초록 0.68 (세 색 모두 매 프레임 검출, 다른 색으로 오인 0), v3 는 노랑 0.14·초록 0.18.
- `det_ignore_classes` [10, 11]: limo·cone 은 내지 않는다 (M7·주차 LIMO 와 M8 라바콘은 라이다로 보고, limo 는 학습 데이터 0장, v3real 은 cone 을 빼고 학습).
  NMS 가 클래스별이라 다른 클래스 결과는 그대로.

### 흰 가로선 출력 (`sl_prob`) 켜기
`hybridnets_mt_v2`·`hybridnets_mt_v3`·`hybridnets_mt_v3real` 분할은 4채널 [bg, 도로, 차선, 흰 가로선] 이고 da = 도로+차선+가로선, ll = 차선입니다(그대로).
`tools/lane_model` 로 엔진을 **다시 만들면** 출력이 `da_prob, ll_prob, sl_prob` 세 개가 되고, 노드가 `sl_mask` 를 더 냅니다.
옛 엔진(출력 두 개)도 그대로 돌고, 시작할 때 "sl 출력이 없음" 경고만 냅니다.
```bash
cd tools/lane_model   # 저장소 루트에서
~/miniconda3/envs/dl_env/bin/python -m lane_model.export_trt --model hybridnets_mt_v3real   # ~/lane_perception/engines/hybridnets_mt_v3real_fp16.engine (기본 모델)
```

## Parameters
`config/lane_perception.yaml` 에 전부 있고 기본값은 코드에 없다. `model` (tln·yolop·hybridnets·hybridnets_v3·hybridnets_mt_v2·hybridnets_mt_v3·hybridnets_mt_v3real·yolopv2),
`engine_dir`, 임계값(`da_thresh`·`ll_thresh`·`sl_thresh`), 엔진 입출력 계약(텐서 이름 `input_tensor`·`da_tensor`·`ll_tensor`·`sl_tensor`·`det_boxes_tensor`·`det_scores_tensor`, 크기·패딩),
검출 후처리(`det_score_thresh`·`det_iou_thresh`·`det_max`·`det_ignore_classes`·`det_class_names`),
출력 토픽(`da_topic`·`ll_topic`·`sl_topic`·`overlay_topic`·`det_topic`), 모델별 전처리(`models.<이름>.rgb/norm`).
YAML 에 이름이 하나라도 빠지면 노드가 시작하자마자 멈춘다 (`tests/test_lane_perception_params.py` 가 확인).

```bash
ros2 launch ar_lane_perception camera.launch.py                      # 카메라 1280x720
ros2 launch ar_lane_perception lane_perception.launch.py model:=yolop
```

## Test
```bash
colcon build --packages-select ar_lane_perception --cmake-args -DBUILD_TESTING=ON
./build/ar_lane_perception/test_seg_kernels      # 전처리·후처리 = Python preprocess_cpu
./build/ar_lane_perception/test_detection        # 검출 후처리: 실물 신호등 3장(v3)에서 학습 평가 postprocess 와 같은 결과 (엔진 없이)
./build/ar_lane_perception/test_trt_segmenter    # 실제 엔진 3종 × 검증 프레임 3장 = 옛 Python 노드 마스크 (엔진 없으면 건너뜀)
                                                 # + hybridnets_mt_v2 엔진의 sl 마스크, 출력 두 개 엔진은 sl 비움
```
기준 마스크는 `test/make_fixtures.py` (dl_env Python) 로 만든다.

## 속도 (2026-11-09, Orin, 실시간 카메라, hybridnets_v3)
| | 마스크 출력 | 단계 [ms] |
|---|---|---|
| 옛 Python 노드 | 27.0 fps | 전체 34.4 |
| C++ 노드 | 29.1 fps (카메라 29.9) | resize 0.5 · 전처리 0.6 · 추론 29.2 · 후처리 0.2 · 발행 0.3 · 전체 31.0 |
