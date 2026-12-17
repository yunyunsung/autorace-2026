// 정적 장애물 회피 (미션 7, 3차선) 인지: 라이다 점 → 장애물 → 차선 점유 → 차선별 빈 거리. ROS 를 모른다.
//
// 좌표: base_link (x 전방, y 왼쪽, 원점 = 뒷바퀴 축 중앙 바닥). 앞범퍼는 x ≈ 0.26 이다.
// 라이다 점은 수직 물체의 바닥 접촉 위치로 본다 (ar_lidar 가 카메라 BEV 와 정합해 둔 좌표).
//
// 차선 모델: 카메라는 3차선을 한 번에 다 보지 못하므로 내 차선 중심(ar_lane_planner 경로)만 쓰고,
//   옆 차선은 차선 폭만큼 옮겨 만든다. 차선 번호는 왼쪽부터 0, 1, 2. current_lane = 지금 내 차선.
//   차선 k 의 중심 y = c(x) + (current_lane − k)·lane_width, c(x) = x 에서 내 차선 중심.
//
// 절차 (설계 문서 5장)
//   1. ROI: 0 ≤ x ≤ x_max, y 는 3차선 바깥 경계 ± edge_margin 안 (내 차가 어느 차선에 있든 세 차선을 다 본다)
//   2. 클러스터: 점 사이 거리 cluster_dist 이하면 같은 덩어리 (single linkage). 점이 min_pts 미만이면 버림
//   3. 장애물: 덩어리마다 x_min(가장 가까운 거리), y_min~y_max
//   4. 차선 할당: 차선 k 중앙을 내 차가 달릴 때의 통로 (x_min 에서 중심 ± (ego_half_width + side_clearance)) 와
//      장애물의 [y_min, y_max] 가 겹치면 점유. 두 차선 통로에 걸치면 둘 다 점유.
//      차선 전체 폭으로 보면 경계 가까이 붙은 장애물 때문에 실제로는 지나갈 수 있는 옆 차선까지 막힘으로 본다.
//   5. 차선별 빈 거리: 그 차선을 점유한 장애물 중 가장 작은 x_min. 없으면 x_max
#pragma once

#include <optional>
#include <vector>

namespace ar_static_obstacle
{

struct Point2
{
  double x, y;   // base_link [m]
};

struct PerceptionConfig
{
  double x_max;          // 전방 감지 범위 [m]
  double edge_margin;    // 3차선 바깥 경계에서 이만큼 밖까지 감지 [m]
  double cluster_dist;   // 같은 덩어리로 묶는 점 사이 거리 [m]
  int min_pts;           // 덩어리 최소 점 수
  double lane_width;     // 차선 폭 [m]
  double ego_half_width;   // 내 차 반폭 [m] (LIMO 0.11)
  double side_clearance;   // 통로 양옆에 더 두는 안전 여유 [m] (조향 오차 고려)
  int lane_count;        // 차선 수 (3)
  double free_x_min = 0.0;   // 빈 거리 계산에서 x_max 가 이보다 작은(앞범퍼보다 완전히 뒤, 차 옆) 장애물은 뺀다 [m]
                             // 차 옆 장애물은 측면 확인이 따로 본다 (실차: 옆을 지나는 장애물이 "앞 0.07m 막힘" 으로 잡혔다)
};

struct Obstacle
{
  double x_min, x_max, y_min, y_max;   // [m]
  int n;                               // 점 수
  std::vector<int> lanes;              // 점유한 차선 번호 (왼쪽부터 0). 차선 밖이면 비어 있음
};

struct LaneScene
{
  std::vector<Obstacle> obstacles;
  std::vector<double> free_dist;   // 차선별 빈 거리 [m], 크기 lane_count
};

// 내 차선 중심 y 를 x 에서 구한다. center 는 x 오름차순 경로 점.
// 경로 안은 선형 보간, 경로 밖은 가장 가까운 끝 구간의 기울기로 연장. 경로가 비면 0 (차 정면)
double center_at(const std::vector<Point2> & center, double x);

// 차선 k 의 중심 y [m]
double lane_center(const std::vector<Point2> & center, double x, int lane, int current_lane, double lane_width);

// 3차선 바깥 경계 + edge_margin 의 왼쪽(+y)·오른쪽(-y) 끝 [m]
double band_left(const std::vector<Point2> & center, double x, int current_lane, const PerceptionConfig & cfg);
double band_right(const std::vector<Point2> & center, double x, int current_lane, const PerceptionConfig & cfg);

std::vector<Point2> roi_filter(
  const std::vector<Point2> & pts, const std::vector<Point2> & center, int current_lane,
  const PerceptionConfig & cfg);

// lanes 는 비운 채로 돌려준다 (assign_lanes 가 채움)
std::vector<Obstacle> cluster_points(const std::vector<Point2> & pts, const PerceptionConfig & cfg);

void assign_lanes(
  std::vector<Obstacle> & obstacles, const std::vector<Point2> & center, int current_lane,
  const PerceptionConfig & cfg);

std::vector<double> free_distance(const std::vector<Obstacle> & obstacles, const PerceptionConfig & cfg);

// 1~5 를 한 번에
LaneScene analyze(
  const std::vector<Point2> & lidar, const std::vector<Point2> & center, int current_lane,
  const PerceptionConfig & cfg);

// ── 차선 직선 ──
// 3차선 구간은 직선이므로 차선 중심을 직선 y = slope·x + offset 으로 다룬다 (lane_tracker 가 맞춘다).

struct Line
{
  double slope, offset;   // y = slope·x + offset [m]
};

// 차선 추적에 줄 카메라 점의 범위
struct FitConfig
{
  double x_min;          // 이 범위의 DA·LL 점만 쓴다 [m] (카메라가 실제로 보는 구간. 그 앞은 planner 가 연장한 값)
  double x_max;
  double x_max_settle;   // Frenet 축을 정하기 전(settle)에만 LL 점을 이만큼 먼 곳까지 쓴다 [m]
  double obstacle_gap;   // 라이다 장애물 앞면보다 이만큼 앞부터 그 뒤의 점은 버린다 [m] (카메라가 바닥을 못 보고, 차체가 잡힌다)
};

// 직선을 center_at 이 쓰는 두 점 경로로 (x = 0, x_end)
std::vector<Point2> line_to_center(const Line & line, double x_end);

}  // namespace ar_static_obstacle
