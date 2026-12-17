# 인계 문서: LIMO Autorace 2026 제어 작업

작성 2026-11-04. 새 세션에서는 이 문서 하나를 먼저 읽고 시작한다. 답변은 한국어로 한다.

---

## 1. 저장소 (먼저 볼 것)

| 저장소 | 용도 | 비고 |
|---|---|---|
| **https://github.com/heojae0281-source/LimoPro_FOSCAR_Control** (private) | **이 작업의 본 레포.** 제어 코드, 토론 기록, 시험 | 로컬 `/home/jjae/limo_autorace_control` (WSL), 브랜치 `main`. 최신 커밋 `393da32` |
| https://github.com/mastic-choi/LimoPro_FOSCAR_Vision | 팀원의 인식 레포. da/ll 세그 모델 파인튜닝 | 남의 레포라 수정 금지. 가중치는 Releases `ego-lane-v2`에 있다 |
| https://github.com/chequanghuy/TwinLiteNetPlus | TwinLiteNet+ 모델 코드 | bag 오프라인 추론에 썼다 |

인식 레포 `ego-lane-v2` 릴리즈 자산:
- 모델 4종의 `*_v2_best_da.pt` / `*_best_ll.pt`: `tln_large`, `hybridnets`, `yolop`, `yolopv2`
- `SHA256SUMS.txt`
- 오프라인 검증에는 `tln_large_v2_best_da.pt`를 썼다. sha256 `342e6660…dfdf6`로 체크섬을 확인했다.

## 2. 사용자가 정한 것 (반드시 지킬 것)

**작업 방식**
- 모든 답변은 한국어로 한다. 명령어와 코드는 그대로 둔다.
- 튜닝 파라미터 수를 최소로 유지한다. 지금은 토픽을 빼면 6개다(아래 5장). 새 기능을 넣어도 YAML 파라미터는 늘리지 말고 내부 상수로 둔다.
- 서브에이전트 토론(기획/비판)은 3라운드에서 사용자가 중단시켰다. 다시 시키지 않는 한 쓰지 않는다.
- GitHub 레포는 private이다. push는 해도 되는 흐름이지만, 공개 범위 변경처럼 밖으로 나가는 조치는 묻고 한다.

**카메라와 인식**
- **카메라 각도는 바꾸지 않는다.** 피치를 바꿔 보는 시험도 하지 않는다. 카메라 피치는 2026-11-10 바닥 스티커 실측(팀 협의)으로 정한 4.4°로 고정한다. (이전: bag 보정 5°)
- 비전 모델 성능은 꽤 좋다. 시뮬 마스크 손상은 **약한 단계(1~2)까지만** 쓴다. 3단계 이상은 비현실적이라고 했다.
- 오버레이 영상 토픽(원본에 da/ll을 겹친 것)은 FPS를 많이 먹으므로 실제 주행 때는 끈다.
- 미션 로직은 아직 구현하지 않는다. **차선 추종만** 한다고 했다.

## 3. 세그 노드 (확정, 상세는 `~/lane_perception/LANE_PERCEPTION_USAGE.md`)

- 토픽: `/perception/da_mask`, `/perception/ll_mask`. `mono8`(0/255), 640×360, reliable, depth 1
- stamp: 두 마스크 모두 원본 프레임과 같다.
- 입력: 카메라가 1280×720으로 직접 낸다. 4:3 크롭이나 찌그러뜨리기는 없다.
- 실측(2026-11-04, `yolop` FP16): 약 22fps, 카메라 stamp부터 처리 완료까지 약 90ms
- 패키지 위치: `~/foscar_ws/src/lane_perception`. 제어 패키지는 같은 워크스페이스에 심볼릭 링크로 넣었다.

## 4. 원자료 위치 (Windows, WSL에서 `/mnt/c/Users/허재/...`)

| 자료 | 경로 |
|---|---|
| 대회 규정집 (10-08 초안 수정본, **우선**) | `C:\Users\허재\Downloads\Autorace2026_규정집 (1).pdf` |
| 미션 상세 초안 (09-28, 미션 번호가 규정집과 다름) | `C:\Users\허재\Downloads\Autorace2026_mission_detail_draft.docx (1).pdf` |
| 트랙 도면 zip (dwg, dxf, pdf, `2026Track.png`) | `C:\Users\허재\Downloads\2026 국민대 LIMO 트랙 도면 (1).zip` |
| 트랙 도면 이미지 | `C:\Users\허재\Downloads\도면.png` |
| 동아리 bag (카메라만, 434장, 43초) | `C:\Users\허재\Desktop\FOSCAR\신입부원 과제\lane_cam_1023_1813-20261024T032837Z-1-001.zip` |
| 패키지 복사본 (현재 레포와 동일) | `C:\Users\허재\Desktop\autorace_control` |
| 토론 요약 (동료 공유용) | `C:\Users\허재\Downloads\Autorace2026_제어로직_토론요약.md`, 레포 `docs/` |

PDF 텍스트 추출에는 `pip install --user pypdf`를 썼다. WSL에는 pdftotext가 없다.

## 5. 대회 규정·트랙 요점

**주행 규정**
- 좌상단 체커기에서 출발해 **시계방향 1바퀴**를 돈다. 제한 10분, 2회 중 좋은 점수로 평가한다.
- 권장 속도 0.3~0.4m/s, 서행 구간은 0.2m/s 이하.
- **차로 이탈**은 한쪽 측면의 앞·뒤 바퀴가 모두 선을 넘는 경우다(II-나). 1회당 −1점이고 재시작은 없다.
- 미션 진입이나 정지 후 15초 안에 진입·발진하지 않으면 그 미션은 0점이다.

**트랙**
- 10m×6m, 차로 폭은 규정 550mm인데 도면은 500+선폭 20mm다. 실측이 필요하다.
- 코너는 모두 시계방향(우회전)이다. 안쪽 선 반경은 약 0.6m이고 바깥 선은 볼록해서, 정점에서 차로 폭이 약 0.76m가 된다. 차로 중심의 반경은 약 0.8m다.
- 코스는 닫힌 루프가 아니라 "6"자 모양으로 한 번 지나가 주차에서 끝난다.

**미션 순서** (규정집 번호, 괄호는 배점)
1. M5 방지턱 서행 (10)
2. M6 지그재그 서행 유도선 (15)
3. M3 보행자·횡단보도 정지 (10)
4. M7 3차선 정차 LIMO 7대 회피 (10)
5. M2 갈림길 A(좌)/B(우) (10)
6. M8 라바콘 (15)
7. M1 신호등과 광고 모니터 (15)
8. M4 T주차 (15)

## 6. 차·카메라 사실

**차 (LIMO Pro)**
- **Ackermann 모드만 쓴다(사용자 지시).** `/limo_status`의 `motion_mode`는 1이다.
- 구동부는 `limo_base_ackerman.launch.py`, 명령은 `/limo/ack_cmd` AckermannDrive다. steering_angle이 +이면 좌회전이다.
- `limo_base.launch.py`의 `/cmd_vel` 경로는 쓰지 않는다.
  - 조향을 2.47로 나눠, 전용 드라이버(1.215)의 약 0.49배만 꺾는다. 포화 지점은 R≈0.82m다.
  - 11-03 bag의 명령 대 자이로가 이 계산과 맞는다. 명령 곡률 1.59에서 실제 0.89, 5.5에서 약 1.0으로 포화.
  - Ackermann 모드에서는 `/odom`도 나오지 않는다.
- 전용 드라이버의 이론 최소 반경은 R≈0.36m이고 `/odom`이 50Hz로 나온다. 실제 곡률은 아직 안 쟀다(`tools/ack_check.py`).
- 로그인 `wego`/`wego`, Ubuntu 22.04 + ROS 2 Humble, `~/wego_ws`. IP는 DHCP라 매번 바뀐다.

**카메라 (Orbbec Dabai DC1)**
- `/camera/color/image_raw`, rgb8 1280×720 (`lane_cam`)
- camera_info: fx=fy=902.07, cx=648.33, cy=317.78. 640×360 환산 fx=451.0, cy=158.9
- 예전 640×480 값(fx=487.6)을 크롭한 것과 초점거리가 8% 다르다. `mask_intrinsics`는 camera_info를 읽으므로 코드 수정은 필요 없다.
- bag 보정 결과 **피치 5°**. 그 bag은 640×480용 camera_info와 함께 썼으므로 해상도가 달라도 값은 유효하다고 본다. 1280×720 트랙 영상으로 다시 재지는 않았다.
- 높이: bag 측정 차로 폭 0.44m(높이 0.16 가정)를 실제 폭 0.50~0.52와 맞추면 약 0.18~0.19m다. 줄자 확인 필요.
- 뒷바퀴 축부터 시야 시작(높이 0.18, cam_x 0.20): **0.53m**, 그 거리 시야 폭 **±0.24m**

**학습 데이터와 bag**
- 인식 모델의 학습 입력은 1280×720 → 640×360에 위아래 12px 패딩을 더한 640×384다. RGB, /255, ImageNet 정규화는 하지 않는다(TwinLiteNet+ 기준).
- bag에는 odom이 없다(`/tf`는 카메라 프레임뿐이다).

## 7. 현재 코드 상태 (`autorace_control` 패키지)

ROS 2 노드 `lane_follower`: da·ll 마스크 → BEV → 중심선 → Pure Pursuit → `/limo/ack_cmd`. base_link 원점은 뒷바퀴 축이다.

**핵심 로직** (`lane.py`, `follower.py`)
1. 전방 0.25~1.05m를 5cm 행으로 훑는다. 가까운 행에서 찾은 중심을 연장해 다음 행을 예측하고, 그 근처 ±12cm의 ll만 경계로 인정한다.
2. ll 선마다 da(내 차로)가 붙은 쪽으로 왼쪽/오른쪽 경계를 판별한다. 한쪽 선만 보이면 선의 법선 방향으로 폭/2만큼 오프셋한다.
3. 우선순위는 양쪽 ll → 오른쪽 ll → da 런 → 왼쪽 ll 순이다.
4. 화면 가장자리에서 잘린 da 경계는 무효로 본다. 신뢰도 분모는 실제로 보이는 행 수다.
5. 근거가 강하면(신뢰도 0.8 이상) 직전 프레임과 달라도 받아들인다. 그래야 한 번 틀린 뒤에도 회복된다.
6. 행 스캔이 실패하면 **da 고리 폴백**을 쓴다. 0.4~0.75m 고리 안에서 차 바로 앞까지 이어진 da 덩어리의 무게중심을 목표로 삼는다. 신뢰도 0.2 미만일 때만 쓴다.
7. 모드: `track` / `weak` / `corner` / `hold` / `lost`
   - `corner`: 직전 조향 곡률이 R1.25m 이하인 채로 차로를 잃으면, 그 방향으로 반경 0.62m 이하로 저속 회전한다. 최대 110°까지 돌고, 60° 전에는 회전 방향과 맞는 차로만 받는다. 고리 폴백 결과로는 코너 기억을 갱신하지 않는다.
   - `hold`: 직선에서 끊기면 직전 경로로 0.8초 더 간다.
   - `lost`: 그래도 끊기면 정지하고, 재획득하면 자동 복귀한다.

**안전**
- 기본은 정지 상태로 시작한다(`autostart: false`). `/lane_follower/enable`(Bool)으로 출발한다.
- Ctrl+C·SIGTERM을 받으면 정지 명령을 3번 보내고 종료한다. Humble 기본 SIGINT 핸들러 문제를 우회한 것이다.

**튜닝 파라미터 6개** (`config/lane_follower.yaml`, 키 `/**`)

| 파라미터 | 현재값 | 정하는 방법 |
|---|---|---|
| `cam_height` | 0.19 | 줄자 19cm |
| `cam_x` | 0.255 | 2026-11-10 바닥 스티커 + 뒷축→앞범퍼 실측 26cm. 결과에 민감함 (이전 추정값 0.20) |
| `cam_pitch_deg_topic` (`ar_bringup/config/vehicle.yaml`, #28) | 6.5 | 2026-11-14 ar_parking 과 같은 값으로 통일 (공장 내부값과 짝. 옛 4.4 는 스티커 보정 축퇴로 과소, 그 전 bag 보정 5.0) |
| `lane_width` | 0.52 | 실측 필요 |
| `v_max` | 0.35 | 주행 튜닝 |
| `lookahead` | 0.53 | 주행 튜닝 |

나머지는 `params.py`의 내부 상수다.

**도구와 시험**

| 파일 | 내용 |
|---|---|
| `calib_pitch` (노드) | 직선 구간에서 좌우 ll이 평행해지는 피치를 찾는다 (0~45° 탐색) |
| `tests/t_lane.py` | 중심선 추정 단위 시험 |
| `tests/t_sim.py` | 단일 코너 폐루프 |
| `tests/t_track.py <2026Track.png>` | 대회 도면 폐루프. 옵션 `--noise 0~2`, `--noise_types`, `--confusers`, `--v_max` |
| `tests/fake_seg.py` | 합성 마스크를 발행하는 ROS 노드 |
| `tools/bag_eval/` | `extract_bag.py`(bag → 프레임), `run_seg.py`(CPU 추론, 4:3 가운데 크롭), `eval_lane.py`(개루프 평가와 몽타주) |

## 8-0. Ackermann 전환 후 검증 (2026-11-04, 앞 장 수치보다 우선)

- 연동: 실제 카메라·`yolop`·전용 드라이버와 토픽 연결 확인. 합성 마스크로 조향 부호와 종료 시 정지 확인. **명령을 차에 보낸 주행은 없다.**
- 도면 폐루프: `cam_x`에 민감하다. 표는 `autorace_control/README.md`. cam_x 0.10~0.15는 대체로 이탈 0, 0.20부터 코너 출구 이탈, 0.25부터는 제한 시간 안에 못 끝나는 경우가 많다.
- 벤더 TF(`camera_tilt_launch.py`)는 뒷축 기준 약 0.33m, 렌즈 좌우 0.05m 치우침, 높이 0.205m지만 차 길이와 맞지 않아 믿지 않았다. `cam_y`는 0으로 두었다.
- 조향 게인, 왼쪽 선 제한, 왼쪽 코너 기억 끄기를 넣었다. da 끝으로 미리 꺾기는 강하게 하면 안쪽을 깎고(단일 코너 23cm), 약하게 하면 높이 0.19에서 효과가 없어 넣지 않았다. bag 재생과 도면 시뮬로만 시험했고 실차 주행 전이다. `v_max` 0.25 기준이다.
- 아래 8장의 수치는 유니사이클 모델, 카메라 640×480 기준이다.

## 8. 검증 결과 (전부 오프라인, 실차 주행은 아직 없음)

**bag 개루프** (실제 모델 마스크)
- 피치 5.00°, 신뢰도 중앙값 1.00, 정지(lost) 프레임 0장
- 신뢰도가 낮은 구간은 bag을 찍을 때 차를 손으로 크게 틀어 놓은 장면이다.

**도면 폐루프** (피치 5°, 높이 0.18, 15fps, 지연 100ms, 깨끗한 마스크)
- v_max 0.35·0.40에서 구간 1(출발 → 3차선 입구)과 구간 2(좌측 → 안쪽 상단)를 **규정상 이탈 0**으로 완주한다.
- 3차선 입구 사선의 이탈은 미션(M7) 구간이라 따로 센다.

**약한 마스크 손상** (seed 3개 × 2구간)

| 손상 단계 | 완주 | 차선 추종 구간 이탈 |
|---|---|---|
| 1 | 4/6 | 4 |
| 2 | 3/6 | 5 |

- 이탈은 **우상단 코너 출구 (~1250,110~150)** 와 **좌상단 코너 출구 (~180~210,130)** 에 몰린다. 직선, 지그재그, 횡단보도는 괜찮다.
- 손상 종류를 하나씩만 켜도 모두 이탈이 났다. 프레임 누락만 켜도 1회가 났다. 즉 코너 출구의 여유가 원래 거의 없다.
- 원인:
  - 저피치 카메라라 코너에서 안쪽 선이 시야 밖으로 나간다.
  - 바깥 선이 볼록해서 차가 바깥으로 붙어 돈다.

**시도했다가 되돌린 것** (다시 시도할 때 참고)
- 코너에서 바깥 선만 보일 때 +0.13m 더 안쪽 오프셋: 깨끗한 경우까지 0/6으로 악화
- 직전 경로와 50% 섞기: 깨끗한 경우에 이탈 3회

**제안했으나 사용자가 보류한 다음 단계**
- 코너를 인식이 아니라 **정해진 동작**으로 돈다. 코너는 모두 시계방향 90°이고, 차로 중심 반경은 약 0.8m다.
- 바깥 선이 휘기 시작하면 odom으로 원호를 따라 90°를 돌고, 차선이 다시 잡히면 차선 추종으로 돌아온다.

## 9. 남은 일

1. `tools/ack_check.py`로 실제 조향 곡률 확인.
2. 코너 견고성 개선(8장 제안). 손상은 1~2단계로만 검증한다.
3. 실측: `cam_height`, `cam_x`, `lane_width`
4. 실차 튜닝: `v_max`, `lookahead`
5. 미션 로직: 설계는 `docs/debate/round_3_plan.md`에 있고, `docs/debate/round_3_critique.md`의 상위 5개는 미반영이다. 초안은 `drafts_missions/`에 있다. 사용자가 시킬 때만 한다.

## 10. 환경 재구성 (scratchpad 파일은 세션이 끝나면 사라짐)

```bash
# 레포
cd /home/jjae/limo_autorace_control && git pull

# ROS (WSL, Humble). user-site numpy 2.x 가 cv_bridge 를 깨므로:
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
mkdir -p ~/ws_ac/src && ln -sfn /home/jjae/limo_autorace_control/autorace_control ~/ws_ac/src/
cd ~/ws_ac && colcon build --symlink-install && source install/setup.bash

# 오프라인 시험 (numpy, opencv 만)
python3 tests/t_lane.py && python3 tests/t_sim.py
mkdir -p /tmp/track && unzip -o "/mnt/c/Users/허재/Downloads/2026 국민대 LIMO 트랙 도면 (1).zip" -d /tmp/track
python3 tests/t_track.py "/tmp/track/2026Track.png" [--noise 1 --seed 0]

# bag 개루프 재현
D=/tmp/bag_eval && mkdir -p $D/frames $D/bag && unzip -o "/mnt/c/Users/허재/Desktop/FOSCAR/신입부원 과제/lane_cam_1023_1813-20261024T032837Z-1-001.zip" -d $D/bag
python3 tools/bag_eval/extract_bag.py $D/bag/lane_cam_1023_1813 $D           # ROS source 필요
python3 -m venv $D/venv && $D/venv/bin/pip install --index-url https://download.pytorch.org/whl/cpu torch torchvision && $D/venv/bin/pip install numpy opencv-python-headless matplotlib
git clone --depth 1 https://github.com/chequanghuy/TwinLiteNetPlus $D/tlnp
gh release download ego-lane-v2 -R mastic-choi/LimoPro_FOSCAR_Vision -p tln_large_v2_best_da.pt -D $D
$D/venv/bin/python -I tools/bag_eval/run_seg.py $D/tlnp $D/tln_large_v2_best_da.pt $D   # CPU 약 95초
python3 tools/bag_eval/eval_lane.py $D [--show 146:230:7]                    # 결과: $D/eval/
```

**환경 주의**
- 백그라운드로 띄운 프로세스는 SIGINT를 무시하므로 Ctrl+C 시험을 할 때 주의한다.
- 시험 뒤 남은 `lane_follower` 프로세스는 꼭 정리한다. 남아 있으면 `/limo/ack_cmd`에 계속 발행해 시험 결과를 오염시킨다.
- `pkill -f`의 패턴이 실행 중인 셸 명령줄과 일치하면 셸 자신을 죽인다.
- gh는 `heojae0281-source`로 로그인돼 있다.
