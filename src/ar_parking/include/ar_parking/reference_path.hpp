#pragma once

#include <cstddef>
#include <vector>

#include "ar_parking/parking_map.hpp"

namespace ar_parking
{

struct PathPoint
{
  double s, x, y, th, k;   // 거리, 위치, 방향, 곡률 (왼쪽 +)
};

struct PathProjection
{
  size_t idx = 0;
  double s = 0.0;
  double lat = 0.0;   // 차가 경로보다 왼쪽(+) [m]
  double dth = 0.0;   // 차 방향 − 경로 방향 [rad]
  double k = 0.0;     // 경로 곡률
};

// 뒷축 기준 기준 경로 (P 좌표계):
//   회랑 중앙 직진 → 시작선 뒤 shift_len 동안 왼쪽(북쪽)으로 lane_offset 만큼 부드럽게 붙음
//   → 직진 → 반경 R 우회전 90° → 칸 안 직진. 끝점 = 차체 중심이 칸 중심이 되는 뒷축 위치.
// 왼쪽에 붙으면 같은 칸에 더 큰 반경으로 들어갈 수 있어 조향 여유가 생긴다.
class ReferencePath
{
public:
  // front/rear: 뒷축 → 앞·뒤 범퍼. 회전이 칸 끝점 전에 안 끝나거나 붙는 구간과 겹치면 invalid_argument
  static ReferencePath parking(const ParkingMap & map, double radius, double front, double rear,
    double lane_offset = 0.0, double shift_len = 0.5, double x_start = -1.5, double step = 0.01,
    double goal_dx = 0.0, double shift_x0 = 0.0);   // shift_x0: 왼쪽 붙기를 시작하는 x (기본 시작선). goal_dx: 목표(칸 중심) x 를 이만큼 옮겨 경로를 짠다 (회전 시작·원호·칸 안 직진이 같이 이동)

  // hint 근처(앞뒤 window)에서 가장 가까운 점. hint 는 갱신된다 (진행 방향으로만 크게 움직임)
  PathProjection project(const Pose2D & p, size_t & hint, double window = 0.5) const;
  double length() const {return pts_.empty() ? 0.0 : pts_.back().s;}
  const std::vector<PathPoint> & points() const {return pts_;}
  double turn_start_x() const {return x_turn_;}
  double turn_start_s() const {return s_turn_;}   // 회전 시작점의 경로 거리 [m]

private:
  std::vector<PathPoint> pts_;
  double step_ = 0.01;
  double x_turn_ = 0.0;
  double s_turn_ = 0.0;
};

}  // namespace ar_parking
