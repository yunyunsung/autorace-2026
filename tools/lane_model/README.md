# tools/lane_model

차선 분할 모델 도구 (Python, dl_env). ROS 노드가 아니다 — 주행 중 추론은 C++ 패키지 `ar_lane_perception`.

| 모듈 | 하는 일 |
|---|---|
| `lane_model/adapters.py` | 모델별 전처리·후처리와 .pt / TensorRT 실행 (학습 코드 ego-lane-v2/v3 와 같은 계산) |
| `lane_model/export_trt.py` | .pt → ONNX → TensorRT FP16 엔진 (`~/lane_perception/engines/<model>_fp16.engine`). 출력 `da_prob, ll_prob`, `hybridnets_mt_v2`·`hybridnets_mt_v3`·`hybridnets_mt_v3real`·`hybridnets_mt_v4`·`hybridnets_mt_v5` 는 흰 가로선 `sl_prob` 와 검출 `det_boxes` (1xNx4 디코딩된 xyxy)·`det_scores` (1xNx12) 도 낸다 (주차 시작선·신호등/표지판 검출, `tests/test_lane_model_export.py`) |
| `lane_model/verify.py` | 어댑터 vs 학습 코드, .pt vs 엔진 마스크 비교 |
| `lane_model/evaluate.py` | 라벨 있는 데이터로 IoU |
| `lane_model/bench.py` | `ar_lane_perception` 노드를 띄워 모델별 단계 시간·FPS 측정 (노드 `timing_csv` 사용) |

```bash
cd ~/autorace2026/tools/lane_model
~/miniconda3/envs/dl_env/bin/python -m lane_model.export_trt --model hybridnets_v3
~/miniconda3/envs/dl_env/bin/python -m lane_model.bench --seconds 60        # 카메라가 켜져 있어야 함
```

엔진 입출력 계약 (C++ 노드가 기대하는 형식): 입력 `images` float32 1x3x384x640, 출력 `da_prob`·`ll_prob` float32 1x384x640 확률.
640x360 을 위아래 12줄 114 로 채워 640x384 로 넣고, 출력은 그 12줄을 잘라 ≥ 0.5 를 마스크로 쓴다.
