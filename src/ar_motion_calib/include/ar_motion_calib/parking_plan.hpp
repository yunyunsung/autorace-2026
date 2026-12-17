#pragma once

#include <string>

namespace ar_motion_calib
{

// T자 주차 1행 2열 도면 값 (DXF: 위-왼쪽 원점, X 동쪽, Y 남쪽 [m]). docs/parking/T자주차_설계자료.md 2절
struct ParkingGeometry
{
  double start_line_x = 5.630;   // 주차 구역 시작선 중심
  double lane_center_y = 1.160;  // 회랑(안쪽 위 차로) 중심
  double north_edge_y = 0.920;   // 회랑 북쪽 차선 안쪽 가장자리
  double cell_left_x = 6.630;    // 목표 칸 안쪽 가장자리 (선 안쪽)
  double cell_right_x = 7.130;
  double cell_top_y = 1.440;
  double cell_bottom_y = 2.030;
  // 차체 (뒷축 중앙 기준)
  double front = 0.26;           // 뒷축 → 앞범퍼
  double rear = 0.06;            // 뒷축 → 뒤범퍼
  double half_width = 0.11;
};

// 회랑에서 동쪽으로 오다가 반경 R로 90° 우회전해 칸에 앞으로 들어가는 계획과 여유
struct ParkingPlan
{
  double radius = 0.0;
  double turn_start_from_line = 0.0;  // 뒷축이 시작선 중심을 이만큼 지나면 우회전 시작 [m]
  double post_straight = 0.0;         // 회전이 끝난 뒤 직진 [m] (음수 = 회전만으로 이미 지나침)
  double north_clearance = 0.0;       // 회전 중 차체와 회랑 북쪽 차선 사이 최소 여유 [m]
  double side_clearance = 0.0;        // 칸 줄(Y > cell_top)에 들어간 차체와 목표 칸 양옆 선 사이 최소 여유 [m]
  double cell_margin_x = 0.0;         // 칸 중앙 정렬 시 좌우 여유 [m]
  double cell_margin_y = 0.0;         // 칸 중앙 정렬 시 앞뒤 여유 [m]
  bool feasible = false;              // 여유가 모두 0 이상
};

// radius: 뒷축 회전반경 [m], lateral_offset: 회랑 중앙에서 남쪽(+) 치우침 [m]
ParkingPlan plan_front_right(const ParkingGeometry & g, double radius, double lateral_offset = 0.0);

// 회전반경이 dr 만큼 틀리면 최종 뒷축 위치가 (X, Y) 모두 dr 만큼 틀어진다 (기구학)
// 칸 여유 안에 들려면 |dr| 이 margin 보다 작아야 한다
double max_radius_error(const ParkingPlan & plan);

}  // namespace ar_motion_calib
