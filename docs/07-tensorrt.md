# 07 TensorRT FP16 배포

Jetson Orin Nano 한 대에서 카메라 29.9 fps를 놓치지 않고 인지 모델을 돌리는 일입니다. 학습은 팀원 저장소에서 하고, 여기서는 가중치를 받아 엔진으로 바꾸고 C++ 노드로 돌립니다.

```
.pt (학습 결과) ──export_trt.py──▶ ONNX ──TensorRT──▶ <model>_fp16.engine ──▶ ar_lane_perception (C++)
                                                                    └─ verify.py: .pt 와 엔진 마스크 비교
```

## 0. 모델 선정: 후보 4종을 FP16으로 바꿔 Jetson에서 비교

<div align="center">
<img src="../media/model_compare_fp16.jpg" width="820" alt="차선 인지 모델 4종을 TensorRT FP16 으로 바꿔 Jetson 에서 잰 정확도와 속도">
</div>

차선 인지 후보 4종을 모두 TensorRT FP16 엔진으로 바꾼 뒤, 같은 test 542장과 같은 차(Jetson Orin Nano, 15W, 실시간 카메라 1280×720)에서 쟀습니다.

| 모델 | DA / 차선 IoU (FP16) | fps | 추론 [ms] | 전체 처리 [ms] |
|---|---|---|---|---|
| YOLOPv2 | **0.9481** / **0.8282** | 20.3 | 29.2 | 40.7 |
| **HybridNets** | 0.9476 / 0.8242 | 19.9 | 32.1 | 47.3 |
| TwinLiteNet+ | 0.9430 / 0.8100 | 17.9 | 43.2 | 52.5 |
| YOLOP | 0.9350 / 0.7887 | 21.8 | 23.4 | 42.1 |

- **최종 채택: HybridNets.** YOLOPv2가 점수와 속도 모두 조금 높았지만 차이는 DA 0.0005, 차선 0.004, 0.4 fps였습니다.
  HybridNets는 같은 네트워크에 **바운딩박스 검출 머리**가 있어 표지판·신호등을 따로 모델을 돌리지 않고 한 번에 볼 수 있었습니다.
  이 모델을 차선·주행가능영역·흰 가로선·검출 12종 멀티태스크로 키워 본선까지 썼습니다.
- FP16 변환 뒤 PyTorch 대비 전체 IoU 차이는 네 모델 모두 최대 0.0001이었습니다. 프레임별 차이가 0.005를 넘은 장은 HybridNets가 DA 1장, 차선 0장으로 가장 적었습니다.
- test는 학습과 같은 16분 주행에서 나온 데이터라 대회 트랙 성능은 아닙니다. 대회장 성능은 bag 전체 검사로 따로 봤습니다. → [03](03-perception.md#조명에-강건한-인지)
- 이 표는 인지 노드를 C++로 옮기기 전(Python 노드) 측정입니다. 2절처럼 C++ 노드로 옮긴 뒤 HybridNets 계열은 29.1 fps가 됐습니다.

## 1. 엔진 만들기: `tools/lane_model`

| 모듈 | 하는 일 |
|---|---|
| `adapters.py` | 모델별 전처리·후처리와 `.pt` / TensorRT 실행. 학습 코드와 같은 계산 |
| `export_trt.py` | `.pt` → ONNX → FP16 엔진 (`~/lane_perception/engines/<model>_fp16.engine`) |
| `verify.py` | 어댑터 vs 학습 코드, `.pt` vs 엔진 마스크 비교 |
| `evaluate.py` | 라벨 있는 데이터로 IoU |
| `bench.py` | 노드를 띄워 모델별 단계 시간·FPS 측정 |

**엔진 입출력 형식** (C++ 노드가 기대하는 것):

| | 이름 | 모양 |
|---|---|---|
| 입력 | `images` | float32 1×3×384×640 (640×360 + 위아래 12줄 114 패딩) |
| 출력 | `da_prob`, `ll_prob` | float32 1×384×640 확률 (노드가 패딩을 잘라 ≥ 0.5를 마스크로) |
| 출력 (멀티태스크만) | `sl_prob` | 흰 가로선 확률 |
| 출력 (멀티태스크만) | `det_boxes`, `det_scores` | 1×46035×4 디코딩된 xyxy, 1×46035×12 클래스 확률 |

이 형식 하나로 TwinLiteNet, YOLOP, YOLOPv2, HybridNets, HybridNets 멀티태스크 v2\~v6을 설정 `model:` 한 줄로 바꿔 끼웠습니다.

**ONNX로 옮길 때 고친 것**

- EfficientNet 백본의 `MemoryEfficientSwish` 는 사용자 정의 autograd 함수라 ONNX로 추적이 안 됩니다. 출력이 같은 `x * sigmoid(x)` 모듈로 바꿔 내보냅니다.
- YOLOPv2는 TorchScript라 Python 래퍼로 추적이 안 돼 래퍼도 스크립트로 만듭니다.
- 검출 머리는 **앵커 디코딩과 박스 자르기까지만 그래프 안**에 넣고, 점수 문턱과 NMS는 그래프 밖 C++에서 합니다. 그래서 문턱을 실행 설정으로 바꿀 수 있고, 학습 평가 코드(`utils.postprocess`)와 같은 절차인지 시험으로 확인할 수 있습니다.

## 2. C++ 추론: `ar_lane_perception`

11-09에 Python 노드를 C++로 옮겼습니다.

- `TrtSegmenter`: 엔진을 읽고 출력 이름으로 버퍼를 묶어 `enqueueV3` 로 돌립니다. ROS를 모릅니다.
- `seg_kernels.cu`: 리사이즈 뒤 정규화·패딩(전처리)과 확률 → 마스크(후처리)를 CUDA 커널로. 프레임 복사를 없앴습니다.
- **출력이 다른 엔진끼리 호환**: TensorRT는 모든 출력에 주소가 있어야 enqueue됩니다. 설정에 없는 출력(예: 검출 출력이 있는 새 엔진을 옛 설정으로)은 버리는 버퍼에 묶고, 옛 엔진(출력 2개)은 경고만 내고 그대로 돕니다.
  덕분에 모델을 바꾸는 날에도 노드가 멈추지 않았습니다.
- 검출 후처리 `detection.cpp`: 앵커마다 최대 클래스, 점수 > 0.10, 클래스별 NMS(IoU 0.5), 최대 50개. 문턱을 낮게 두고 신호등 노드가 몸체 박스 안 불빛만 골라 판정합니다.

**속도** (11-09, Orin, 실시간 카메라, `hybridnets_v3`)

| | 마스크 출력 | 단계 [ms] |
|---|---|---|
| Python 노드 | 27.0 fps | 전체 34.4 |
| C++ 노드 | **29.1 fps** (카메라 29.9) | resize 0.5 · 전처리 0.6 · 추론 29.2 · 후처리 0.2 · 발행 0.3 · 전체 31.0 |

추론 외 단계가 합쳐 1.6ms라 남은 시간은 거의 모두 모델 추론입니다.

## 3. 검증

엔진이 원래 모델과 같은 답을 내는지 바꿀 때마다 확인했습니다.

| 무엇 | 방법 | 결과 |
|---|---|---|
| CUDA 전처리·후처리 | gtest `test_seg_kernels` vs Python `preprocess_cpu` | 비트 단위로 같음 |
| C++ 노드 vs 옛 Python 노드 | 엔진 3종 × 검증 프레임 3장 (`test_trt_segmenter`) | 마스크가 픽셀 하나까지 같음 |
| 검출 후처리 | 실물 신호등 3장, 학습 평가 `postprocess` 와 비교 (`test_detection`) | 개수·클래스·점수·박스 같음. ONNX−torch 박스 1.8e-4 px |
| 최종 모델 `hybridnets_mt_v6` | `.pt` vs FP16 엔진 | 마스크 1−IoU 최대 **0.0044** (기준 0.005) |
| 갈림길 표지판 분류기 | FP16 엔진 vs ONNX, 같은 입력 5장 (TensorRT 10.3) | 확률 차 최대 **0.0006**, 고른 클래스 모두 같음 |

## 4. 갈림길 표지판 분류기 엔진

`ar_fork_sign` 은 처음(11-16) ONNX를 CPU `cv::dnn` 으로 돌렸고, 같은 날 TensorRT FP16 엔진(입력 N×1×96×96 → 출력 N×3, 최대 5장씩)으로 옮겼습니다.
엔진을 못 읽으면 ONNX로, 그것도 안 되면 인지 결과를 그대로 넘깁니다. TensorRT가 없는 개발 PC에서는 엔진 부분 없이 빌드됩니다.

## 엔진 다시 만들기

```bash
cd tools/lane_model
~/miniconda3/envs/dl_env/bin/python -m lane_model.export_trt --model hybridnets_mt_v6
~/miniconda3/envs/dl_env/bin/python -m lane_model.bench --seconds 60   # 카메라가 켜져 있어야 함
```

엔진은 저장소 밖 `engine_dir` 에 둡니다. 엔진은 GPU와 TensorRT 버전에 묶여 있어 차에서 직접 만들어야 합니다.
