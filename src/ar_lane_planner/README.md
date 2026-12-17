# ar_lane_planner

DA 마스크 → 차로 중심 경로. 띠 무게중심 + 2차 스무딩, 띠가 모자라면 고리 폴백. 절차는 `include/ar_lane_planner/lane_planner.hpp` 머리 주석.

- 로직: `LanePlanner` (`lane_planner.hpp/cpp`, `geometry.hpp/cpp`) — ROS 를 모른다
- 노드: `lane_planner_node` (`src/lane_planner_node.cpp`) — 토픽·파라미터만

## Subscribes
| 토픽 (파라미터) | 타입 |
|---|---|
| `/ar/lane/da_mask` (`da_topic`) | sensor_msgs/Image (mono8) |
| `/camera/color/camera_info` (`camera_info_topic`) | sensor_msgs/CameraInfo |
| `/odom` (`odom_topic`, `use_odom`) | nav_msgs/Odometry — 직전 경로 예측을 차 이동만큼 보정 |

## Publishes
| 토픽 (파라미터) | 타입 | 주기 |
|---|---|---|
| `/ar/lane/path` (`path_topic`) | ar_msgs/LanePath | 마스크마다 |
| `/ar/lane/bev` (`bev_topic`) | ar_msgs/BevGrid | BEV 를 새로 만들 때 (transient local) |

## Parameters
기본값은 코드에 없다 (YAML 없이 띄우면 시작하지 않는다).
- 카메라 장착값(`cam_height`, `cam_x`, `cam_y`, `cam_pitch_deg_topic`)은 모든 노드 공통 파일 `ar_bringup/config/vehicle.yaml` 에 있다 (#28).
  직접 띄울 때: `ros2 run ar_lane_planner lane_planner_node --ros-args --params-file <vehicle.yaml> --params-file <lane_planner.yaml>`
- `config/lane_planner.yaml`: 차로 폭(`lane_width`), BEV 범위, 띠·스무딩·고리 폴백 값.
`cam_*`·`bev_*`·`lane_width` 를 실행 중 바꾸면 BEV 를 다시 만든다.

## Test
```bash
colcon build --packages-select ar_lane_planner --cmake-args -DBUILD_TESTING=ON
./build/ar_lane_planner/test_lane_planner
```
기준값은 옛 Python 경로 생성(`autorace_control/lane.py`) 결과. 로직을 일부러 바꿨으면 `python3 test/make_fixtures.py` 로 다시 만든다.
