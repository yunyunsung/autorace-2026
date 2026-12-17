# LimoPro_FOSCAR_Control

> 새 작업 세션은 [`docs/HANDOFF.md`](HANDOFF.md)부터 읽는다.

FOSCAR 팀의 Autorace 2026(국민대 × WeGo-Robotics) LIMO Pro 주행 제어 코드 저장소다. 인식은 [LimoPro_FOSCAR_Vision](https://github.com/mastic-choi/LimoPro_FOSCAR_Vision)이 맡는다. 여기서는 그 레포의 세그 모델이 내는 da(주행가능영역)·ll(차선) 마스크를 받아 `/limo/ack_cmd`(Ackermann)를 만든다.

## 현재 상태 (2026-11-04)

| 항목 | 상태 |
|---|---|
| 제어 로직 설계 | 기획·비판 에이전트 토론 3라운드 완료. 라운드 3 비판은 미반영 |
| 차선 추종 노드 | 구현 완료. 합성 마스크와 ROS 2 Humble(WSL)로 검증 |
| 실제 영상 검증 | 동아리 bag 434장 개루프: 피치 5.00° 보정, 정지 프레임 0 (2026-11-10 바닥 스티커 실측으로 피치 4.4°, `cam_x` 0.255 로 갱신) |
| 트랙 도면 시뮬 | Ackermann 모델로 재검증. `cam_x`에 민감함 ([결과](../src/autorace_control/README.md)) |
| 실제 토픽 연동 | 카메라·`yolop`·전용 드라이버와 연동 확인. 명령을 차에 보낸 주행은 안 함 |
| 실차 주행 | 안 함 |
| 미션 로직 (M1~M8) | 초안만 있음 (`drafts_missions/`) |

## 진행 과정

1. **자료 정리**
   - 참고한 자료: 대회 규정집 초안 수정본(10-08), 미션 상세 초안(09-28), 트랙 도면(DXF/PDF), 인식 레포의 결과와 배포 메모
   - 이 자료들로 공통 브리프 `docs/debate/00_brief.md`를 만들었다.
2. **설계 토론** (`docs/debate/`)
   - 기획자 에이전트가 설계를 쓰면 비판자 에이전트가 심각도·근거·실패 시나리오·대안을 붙여 반박했다. 이를 3번 반복했다.
   - 원래 5교대가 목표였으나 3교대에서 중단했다.
   - 요약: [`docs/Autorace2026_제어로직_토론요약.md`](docs/Autorace2026_제어로직_토론요약.md)

   | 라운드 | 비판 건수 |
   |---|---|
   | 1 | 20건 (치명 2) |
   | 2 | 13건 |
   | 3 | 11건 (치명 0, "구조 수렴" 평가) |

3. **차선 추종 구현** (`autorace_control/`): 미션은 빼고 차선 추종만 먼저 만들었다. 튜닝 파라미터는 6개다.
4. **오프라인 검증** (`tests/`)
   - 합성 마스크로 오프셋·헤딩 추정을 확인했다.
   - 폐루프 시뮬(직선 → 우회전 R0.6 → 직선)에서 최대 횡오차는 7cm였다. 10cm·8° 틀어진 채 출발하면 10.4cm였다.
   - 피치 자동 보정이 참값을 찾는지, Ctrl+C 시 정지 명령이 나가는지 확인했다.
5. **실제 영상 검증** (`tools/bag_eval/`)
   - 동아리 bag(`lane_cam_1023_1813`, 434장)에 세그 모델을 돌려 마스크를 만들고, 차선 추종을 개루프로 검증했다.
   - 이 과정에서 4가지를 고쳤다: 신뢰도 분모, 경계 좌우 판별, 회복 막힘, 크게 비스듬한 장면용 da 고리 폴백.
6. **트랙 도면 시뮬** (`tests/t_track.py`): 대회 도면 PNG로 마스크를 렌더해 폐루프로 주행시켰다. 이 과정에서 3가지를 더했다.
   - 코너 기억 회전: 저피치 카메라는 R0.6 코너에서 차로가 시야 밖으로 빠진다.
   - 회전 방향 검사: 정면에 보이는 옆 차로를 잡지 않게 한다.
   - 한쪽 선 법선 오프셋

## 구조

| 경로 | 내용 |
|---|---|
| `autorace_control/` | ROS 2 패키지: 차선 추종 노드, 피치 보정. 사용법은 [README](../src/autorace_control/README.md) |
| `tests/` | `t_lane.py`(중심선 추정), `t_sim.py`(단일 코너 폐루프), `t_track.py`(대회 도면 폐루프, 도면 PNG 필요), `t_ack.py`(Ackermann 출력, da/ll 짝짓기), `fake_seg.py`(합성 마스크 발행 노드) |
| `tools/bag_eval/` | bag → 프레임 추출(`extract_bag.py`), 세그 추론(`run_seg.py`), 개루프 평가(`eval_lane.py`) |
| `tools/` | `ack_check.py`(조향 실측, 차가 움직임), `bag_viz.py`(오프라인 전체 시각화) |
| `docs/debate/` | 토론 원문(브리프, 라운드별 계획·비판), 도면 DXF 분석 스크립트 |
| `drafts_missions/` | 미션 로직 초안 (미완성, 미사용) |

## 패키지 (C++, 2026-11-09 전환)

| 패키지 | 역할 |
|---|---|
| `ar_msgs` | 메시지 (`LanePath`, `BevGrid`, `LaneFollowerStatus`) |
| `ar_lane_planner` | DA 마스크 → 차로 중심 경로 `/ar/lane/path` |
| `ar_lane_follower` | 경로 → 주행 명령 `/ar/cmd/lane` (Pure Pursuit + 코너 래치) |
| `ar_cmd_switch` | 명령 선택·제한 → `/limo/ack_cmd` (이 노드만 낸다) |
| `ar_bringup` | `lane_drive.launch.py` (위 3개) |
| `autorace_control` | 옛 Python 로직. 오프라인 도구(`bag_viz.py` 등)와 테스트 기준값 생성에만 쓴다 |

## 빠른 실행

```bash
# 차 위에서 (패키지마다 ~/foscar_ws/src 에 심볼릭 링크)
for p in ar_msgs ar_lane_planner ar_lane_follower ar_cmd_switch ar_bringup; do ln -sfn ~/limo_autorace_control/$p ~/foscar_ws/src/$p; done
source ~/wego_ws/install/setup.bash && cd ~/foscar_ws
colcon build --packages-up-to ar_bringup && source install/setup.bash
limo up 0.4        # 카메라·인지·주행·구동부, 정지 상태 (Ld·k_gain 은 ar_lane_follower YAML)
limo go            # 출발 / limo stop

# 테스트 (로직은 ROS 없이)
colcon build --packages-select ar_lane_planner ar_lane_follower ar_cmd_switch --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select ar_lane_planner ar_lane_follower ar_cmd_switch && colcon test-result --verbose
```

## 남은 일

1. 실측: `cam_x`, `cam_height`, `lane_width`, `tools/ack_check.py`로 조향 확인
2. 실차 튜닝: `v_max`, `lookahead`
3. 라운드 3 비판 반영 후 미션 로직 구현
