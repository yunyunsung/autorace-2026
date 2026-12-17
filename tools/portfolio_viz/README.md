# portfolio_viz: rosbag → 주제별 GIF

README·문서의 `media/bag_*.gif` 를 만드는 스크립트입니다. 대회 코드가 아니라 기록 정리용 도구입니다.
그리는 값은 모두 bag 에 녹화된 토픽과 bag 폴더의 `race.log` 에서 읽습니다. DA·차선·흰 가로선 마스크만 HybridNets v6 로 오프라인 추론합니다.

| 파일 | 하는 일 |
|---|---|
| `lap_renderer/extract_all.py` | bag 에서 영상·인지·판단·제어·미션 토픽을 `data.json` 과 jpg 로 |
| `lap_renderer/infer.py` | HybridNets v6 로 프레임별 마스크 (`ar_lane_perception` 과 같은 전처리: 640×360 + 위아래 12줄 패딩) |
| `lap_renderer/render_lap.py` | 동아리 발표용 인지·판단·제어 3패널 한 바퀴 영상 (`make_video.sh`) |
| `lap_renderer/three_lane_view.py` | 3차선 고정 Frenet 지도: race.log 의 `[PATH]` 통과점과 라이다를 노드와 같은 좌표로 다시 그림 |
| `focus.py` | 문서 주제별 화면: `hero`(한 바퀴), `three_lane`, `lane`(Pure Pursuit), `calib`(카메라·라이다) |
| `make_gifs.sh` | `focus.py` 프레임 → GIF (팔레트 128색) |
| `award_badge.py` | README 맨 위 수상 배지 `media/award_badge.png` |

## 만들기

```bash
cd tools/portfolio_viz/lap_renderer
python extract_all.py <bag 폴더> ../../../src/ar_msgs/msg <작업>/data
python infer.py <작업>/data <HybridNets 코드 폴더> <hybridnets_mt_v6_best.pt> 0 99999
cd .. && ./make_gifs.sh <작업>/data <작업>/frames ../../media hero three_lane lane calib
```

필요한 것: Python 3, `rosbags opencv-python-headless pillow numpy pyyaml torch` 와 HybridNets 코드가 요구하는 패키지
(`efficientnet_pytorch timm==0.6.13 pretrainedmodels webcolors six` 등), 글꼴 `AppleSDGothicNeo.ttc`(macOS).
모델 가중치는 [LimoPro_FOSCAR_Vision](https://github.com/mastic-choi/LimoPro_FOSCAR_Vision) 릴리즈 `multitask-v6` 입니다.

## 그림과 실제의 차이

- 3차선 지도의 통과점은 로그 그대로이고, 통과점 사이 곡선은 노드 규칙(곡률 0.6·kappa_max 안의 가장 짧은 5차 곡선)으로 다시 그린 근사입니다.
- 한 바퀴 궤적은 odom 속도와 IMU 자이로를 적분한 값이라 바퀴를 돌수록 조금씩 어긋납니다.
- 라이다 점을 카메라 영상에 올릴 때는 점이 바닥(z = 0)에 있다고 보고 투영합니다. 수직인 면을 맞힌 점은 그 면이 바닥에 닿는 선에 찍힙니다.
