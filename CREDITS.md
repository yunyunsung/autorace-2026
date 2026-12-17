# CREDITS

이 저장소는 **2026 AUTO RACE 스케일카 자율주행 경진대회**(CO-SHOW, 2026-11-19 \~ 20, 광주 김대중컨벤션센터)에서
최우수상(한국연구재단 이사장상)을 받은 팀 FOSCAR의 작업을, 팀원 최윤성이 개인 포트폴리오와 인수인계 목적으로 다시 정리한 것입니다.

## 원본 저장소

- 팀 저장소: [smoony0226/autorace2026](https://github.com/smoony0226/autorace2026) (비공개)
- 인지 모델 학습·표지판 분류기: [mastic-choi/LimoPro_FOSCAR_Vision](https://github.com/mastic-choi/LimoPro_FOSCAR_Vision)

## 무엇을 가져왔나

| 경로 | 출처 | 비고 |
|---|---|---|
| `src/`, `tools/`, `tests/`, `drafts_missions/`, `.gitignore` | 팀 저장소 `F1mode` 브랜치 `5edef2d` (2026-11-19 23:12) | 수정 없는 스냅샷. 단 `src/*/package.xml` 의 maintainer 개인 메일만 `maintainer@example.com` 으로 가림 |
| `docs/` 의 팀 자료 (규정집, 도면, `superpowers/`, `debate/`, `parking/` 등) | 같은 커밋 | 그대로 |
| `docs/team-readme.md` | 같은 커밋의 `README.md` | 자리를 옮기고 상대 링크만 맞춤 |
| `docs/01-*.md` \~ `docs/11-*.md`, `docs/README.md`, `README.md` | 이 저장소에서 새로 작성 | 코드·설정 주석·커밋 기록을 재구성 |
| `media/bag_*.gif` | 11-18 연습 주행 rosbag `arall_1118_135742` 를 `tools/portfolio_viz` 로 다시 그림 | DA·차선 마스크만 HybridNets v6 오프라인 추론 |
| `media/race_*.gif` | 대회 중계 화면 녹화 (2026-11-20) | 트랙 부분만 잘라 GIF 로 |
| `media/run_*.gif` | 대회장 현장 촬영 주행 영상 (2026-11-19) | 사람 얼굴이 안 나오게 트랙 부분만 잘라 GIF 로 |
| `media/contest_poster.jpg` | 대회 포스터 | |
| `media/light_test.gif`, `media/lighting_failure_grid.jpg`, `media/model_compare_fp16.jpg` | 조명 데이터 수집 영상, 조명 시험 결과, 모델 4종 FP16 비교 (직접 촬영·측정) | 영상은 차량과 조명만 보이게 잘라 GIF 로 |
| `tools/portfolio_viz/lap_renderer/` | 동아리 발표(11-21)용으로 만든 bag 시각화 스크립트 | `make_video.sh` 의 메시지 폴더 기본값만 이 저장소에 맞춤 |

`5edef2d` 는 `F1mode` 브랜치에서 가장 늦게 수정된 커밋이고, 본선은 이 브랜치로 달렸습니다.
팀 저장소 `main` 에는 대회 뒤(12-09) 정리 커밋이 더 있지만 주행에 쓰지 않아 가져오지 않았습니다.

## 팀

FOSCAR(국민대학교 소프트웨어융합대학 자율주행 동아리) 팀원 넷이 함께 개발했습니다.

| GitHub | 주로 맡은 일 (팀 README 기준, 실제로는 대부분 같이 함) |
|---|---|
| [heojae0281-source](https://github.com/heojae0281-source) (허재) | 차선 추종 실차 튜닝, 공통 조향, 라바콘 |
| [smoony0226](https://github.com/smoony0226) (문영) | 미션 매니저, 흰 시작선, 주차 |
| [mastic-choi](https://github.com/mastic-choi) (준수) | 인지 모델 학습, 표지판 분류기, 신호등·보행자 |
| [yunyunsung](https://github.com/yunyunsung) (윤성) | 3차선 회피, 차선 주행 조향, 캘리브레이션, TensorRT, 데이터셋 |

차 한 대와 실차 노트북을 여럿이 나눠 썼기 때문에 커밋 계정이 실제 작업자와 맞지 않는 경우가 많습니다.
그래서 이 저장소는 커밋 수로 기여도를 나누지 않습니다. 커밋 메시지의 `Co-Authored-By` 는 개발 중 쓴 AI 코딩 도구입니다.

## 라이선스

원본 저장소에 라이선스가 없어 이 저장소의 코드도 별도 라이선스 없이 원작자들의 권리가 유지됩니다.
재사용이 필요하면 팀원들에게 먼저 문의해 주세요.
