// 2D 라이다 스캔 → base_link 점. ROS 를 모른다.
// base_link: x 전방, y 왼쪽, 원점 = 뒷바퀴 축 중앙 바닥 (ar_lane_planner BEV 와 같은 좌표).
// 라이다 장착값(lidar_x, lidar_y, lidar_yaw_deg)은 카메라 BEV 와 정합해 구한다 (lidar_camera_calib).
#pragma once

#include <vector>

namespace ar_lidar
{

struct LidarMount
{
  double x;         // 뒷바퀴 축 중앙 → 라이다 회전축 [m], 전방 +
  double y;         // [m], 왼쪽 +
  double yaw_deg;   // [deg], CCW +
};

struct RangeLimit
{
  double min;   // [m] 이보다 가까운 점은 버린다 (차체·잡음)
  double max;   // [m] 이보다 먼 점은 버린다
};

struct BasePoint
{
  float x;       // base_link [m]
  float y;       // base_link [m]
  float range;   // 라이다 측정 거리 [m]
};

// ranges[i] 의 각도 = angle_min + i * angle_increment [rad] (라이다 좌표, x 전방, CCW +).
// inf·nan·0, 드라이버 범위(sensor_min~sensor_max) 밖, limit 밖인 점은 뺀다.
std::vector<BasePoint> scan_to_base(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double sensor_min, double sensor_max, const LidarMount & mount, const RangeLimit & limit);

}  // namespace ar_lidar
