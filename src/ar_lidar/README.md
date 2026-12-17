# ar_lidar

2D 라이다(YDLidar Tmini Plus) `/scan` → base_link 점. base_link 는 `ar_lane_planner` BEV 와 같은 좌표다
(원점 = 뒷바퀴 축 중앙 바닥, x 전방, y 왼쪽). 라이다 점을 카메라 BEV 결과와 같은 숫자로 쓸 수 있다.

- 로직: `scan_to_base` (`lidar_points.hpp/cpp`) — ROS 를 모른다. 장착값으로 옮기고 inf·nan·범위 밖 점을 뺀다
- 노드: `lidar_points_node` — 주행용. 토픽·파라미터만
- 정합 확인 화면: `lidar_overlay_node` (그리기 로직 `lidar_overlay.hpp/cpp`) — 보정·점검할 때만 띄운다

## lidar_points_node

### Subscribes
| 토픽 (파라미터) | 타입 |
|---|---|
| `/scan` (`scan_topic`) | sensor_msgs/LaserScan |

### Publishes
| 토픽 (파라미터) | 타입 | 주기 |
|---|---|---|
| `/ar/lidar/points_base` (`points_topic`) | sensor_msgs/PointCloud2, frame `base_link`, 필드 `x y z range` (float32, z = 0) | 스캔마다 (10Hz) |

### Parameters
`config/lidar_points.yaml` 에 전부 있고 기본값은 코드에 없다 (YAML 없이 띄우면 시작하지 않는다).

| 파라미터 | 값 | 뜻 |
|---|---|---|
| `scan_topic`, `points_topic`, `frame_id` | `/scan`, `/ar/lidar/points_base`, `base_link` | 실행 중 바꿀 수 없다 |
| `lidar_x` | 0.198 | 뒷바퀴 축 중앙 → 라이다 회전축 [m] |
| `lidar_y` | 0.0 | 좌우 [m], 왼쪽 + |
| `lidar_yaw_deg` | -2.0 | yaw [deg], CCW + |
| `range_min`, `range_max` | 0.05, 3.0 | 이 밖의 점은 버린다 [m] |

장착값은 2026-11-10 카메라 BEV(`cam_pitch_deg` 4.4, `cam_x` 0.255)와 정합해 구했다. 상자 4곳 오차 RMS 1.05cm, 최대 1.9cm.
**2026-11-14 카메라 pitch 를 6.5 로 바꿨다. 6.5 BEV 와의 정합은 아직 다시 확인하지 않았다.**
**`lane_planner.yaml` 의 `cam_*` 를 바꾸면 정합을 다시 확인한다.**

## lidar_overlay_node (정합 확인 화면)

라이다 점을 카메라 영상(바닥 접점)과 planner BEV 위에 그린다. 상자처럼 앞면이 수직인 물체를 세워 두고,
BEV 에서 상자가 바닥과 닿는 선에 라이다 점이 올라가는지 본다. 콘처럼 위로 좁아지는 물체는 라이다가 몸통을 맞혀 받침보다 안쪽에 찍힌다.

### Subscribes
| 토픽 (파라미터) | 타입 |
|---|---|
| `/ar/lidar/points_base` (`points_topic`) | sensor_msgs/PointCloud2 |
| `/camera/color/image_raw` (`image_topic`) | sensor_msgs/Image (rgb8/bgr8) |
| `/ar/lane/bev` (`bev_topic`) | ar_msgs/BevGrid (transient local) |
| `/ar/lane/da_mask` (`da_topic`, 빈 문자열이면 끔) | sensor_msgs/Image (mono8) |

### Publishes
| 토픽 (파라미터) | 타입 | 주기 |
|---|---|---|
| `/ar/lidar/overlay` (`overlay_topic`) | sensor_msgs/Image (bgr8) | 최대 `overlay_hz` |

### Parameters
`config/lidar_overlay.yaml`: 토픽, `color_range_min`·`color_range_max` (점 색 거리 범위), `overlay_hz` (10), `bev_scale` (4).

## 보정 절차

```bash
# 카메라, ar_lane_perception, ar_lane_planner 를 먼저 띄운다 (/ar/lane/bev 필요). 주행 노드는 띄우지 않는다
ros2 launch ar_bringup lidar_calib.launch.py             # 라이다 드라이버 + lidar_points + lidar_overlay
ros2 run rqt_image_view rqt_image_view /ar/lidar/overlay
ros2 param set /lidar_points lidar_x 0.20                # 또는 rqt_reconfigure 에서 /lidar_points 슬라이더
```
1. 상자를 정면 가까이·멀리, 좌우에 차례로 놓고 BEV 에서 상자 바닥선과 라이다 점을 비교한다.
2. 거리마다 어긋남이 같으면 `lidar_x`, 좌우가 반대로 밀리면 `lidar_yaw_deg`, 같은 쪽으로 밀리면 `lidar_y` 를 고친다.
   거리가 멀수록 어긋남이 커지면 라이다가 아니라 카메라 피치 문제다 (바닥 스티커로 BEV 를 먼저 확인).
3. 값을 바꿀 때마다 노드가 로그에 찍는 줄을 `config/lidar_points.yaml` 에 옮기고 다시 빌드한다.

## Test
```bash
colcon build --packages-select ar_lidar --cmake-args -DBUILD_TESTING=ON
./build/ar_lidar/test_lidar_points
```
