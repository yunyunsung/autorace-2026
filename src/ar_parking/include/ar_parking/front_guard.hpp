#pragma once

#include <vector>

namespace ar_parking
{

// 라이다 장착값은 yunyunsung_LiDER 브랜치 ar_lidar/config/lidar_points.yaml (카메라 BEV 정합, 2026-11-10) 과 같다
struct GuardParams
{
  double lidar_x = 0.198;      // 뒷축 중앙 → 라이다 회전축 [m]
  double lidar_y = 0.0;        // 왼쪽 + [m]
  double lidar_yaw_deg = -2.0;
  double range_min = 0.05, range_max = 3.0;
  double front = 0.26;         // 뒷축 → 앞범퍼 [m]
  double half_width = 0.11;
  double side_margin = 0.03;   // 차 폭 양옆 여유 [m]
  double stop_gap = 0.10;      // 앞범퍼 앞 이 거리 안에 점이 있으면 막힘 [m]
  int min_points = 2;          // 잡음 1점은 무시 (팀 비상정지와 같은 기준)
};

struct GuardResult
{
  bool blocked = false;
  int points = 0;              // 상자 안 점 수
  double min_gap = -1.0;       // 차 폭 안 가장 가까운 점까지 앞범퍼에서 거리 [m] (없으면 −1)
};

// LaserScan 한 장 → 앞범퍼 앞 상자 (ROS 없음). base_link: 뒷축 중앙, x 앞, y 왼쪽
GuardResult front_guard(const std::vector<float> & ranges, double angle_min, double angle_increment,
  const GuardParams & p);

}  // namespace ar_parking
