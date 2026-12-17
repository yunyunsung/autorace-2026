#pragma once

#include <vector>

#include "ar_parking/cell_occupancy.hpp"
#include "ar_parking/reference_path.hpp"

namespace ar_parking
{

// 옆 칸 LIMO 와의 여유를 보고 칸 안 목표를 옆으로 옮긴다 (ROS 없음). 설계 9절. 값은 초안
struct GoalShiftParams
{
  double range = 0.10;      // 옮기는 범위 ± [m] (칸 안 좌우 여유 0.14 − 모서리 여유 0.04)
  double step = 0.02;       // 후보 간격 [m]
  double clear_ok = 0.05;   // 안 옮겼을 때 여유가 이 이상이면 그대로 (튜닝된 동작 유지) [m]
  double limo_x = 0.22;     // 옆 칸 상자를 최소 이 크기로 늘린다 (앞면만 보이므로) [m]
  double limo_y = 0.32;
};

// 차체 사각형을 경로 따라 움직였을 때 상자들과의 최소 거리 [m]. 상자가 없으면 +inf, 겹치면 0
double path_clearance(const ReferencePath & path, const std::vector<Box> & boxes,
  double front, double rear, double half_width);

// 라이다가 본 범위를 최소 LIMO 크기로: x 는 가운데 기준, y 는 북쪽 면에서 남쪽으로
Box grow_to_limo(const Box & seen, const GoalShiftParams & p);

// map.target_col 칸의 목표 옆 이동 [m] (+ = 동쪽). 0 에서 여유가 clear_ok 이상이면 0
double pick_goal_shift(const ParkingMapConfig & map, const std::vector<Box> & neighbours,
  double radius, double front, double rear, double half_width, double lane_offset, double shift_len,
  double shift_x0, const GoalShiftParams & p);

}  // namespace ar_parking
