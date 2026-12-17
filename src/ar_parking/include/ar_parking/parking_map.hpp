#pragma once

#include <cmath>
#include <vector>

#include "ar_motion_calib/segment_odom.hpp"

namespace ar_parking
{

using ar_motion_calib::Pose2D;

struct Point2
{
  double x = 0.0;
  double y = 0.0;
};

struct Segment
{
  Point2 a, b;
};

inline double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

// a ∘ b : a 좌표계에서 표현된 b 를 a 의 부모 좌표계로
inline Pose2D compose(const Pose2D & a, const Pose2D & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2D{a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw};
}

inline Pose2D inverse(const Pose2D & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2D{-(c * a.x + s * a.y), -(-s * a.x + c * a.y), -a.yaw};
}

// 도면 값 (DXF: 위-왼쪽 원점, X 동쪽, Y 남쪽 [m]). docs/parking/T자주차_설계자료.md 2절
struct ParkingMapConfig
{
  double start_line_x = 5.630;       // 주차 구역 시작선 중심 (두께 0.04)
  double start_line_half_thick = 0.02;
  double lane_center_y = 1.160;      // 회랑 중심
  double lane_half_width = 0.25;     // 시작선 길이 절반
  double cell_col_x[4] = {6.100, 6.620, 7.140, 7.660};  // 칸 세로선 중심. 바깥 둘은 주황(테두리), 안쪽 둘만 흰색
  double cell_top_y = 1.430;         // 칸 위쪽 흰 선 중심 (회랑 경계)
  double cell_mid_y = 2.040;         // 1·2행 사이 흰 선 중심
  double cell_bottom_y = 2.650;      // 2행 아래 주황 테두리 중심 (안쪽 세로선 끝, extra_lines 의 아래 가로선)
  double line_half_width = 0.01;     // 칸 선 두께 절반
  int target_col = 2;                // 1~3 (Discord 11/10: 1행 2열)
  // 색 무관 테이프 정합용: 노란 회랑 차선·주황 테두리도 도면 선으로 넣는다 (흰 선과 같은 설계자료 2절 출처).
  // 실제 테이프가 있는 X 구간만 넣어야 정합이 가짜로 끌리지 않는다 (코디네이터 주의 2).
  double lane_north_y = 0.910;       // 북쪽 노란 차선 중심 Y (회랑 중심 − 0.25) [m, DXF]
  double corridor_x_min = 4.130;     // 회랑 노란선 서쪽 끝 (시작선 1.5 m 앞, 카메라 범위) [m, DXF]
  bool extra_lines = true;           // 노란 회랑선·주황 테두리를 정합 선에 포함 (색 무관 테이프 검출용)
};

// 주차 좌표계 P: 원점 = 시작선 중심과 회랑 중심의 교점, x = 동쪽(회랑 진행 방향), y = 북쪽(진행 왼쪽).
// 차의 뒷축 자세(Pose2D)도 이 좌표계로 쓴다. 남쪽(칸 쪽)이 y 음수.
class ParkingMap
{
public:
  ParkingMap()
  : ParkingMap(ParkingMapConfig{}) {}
  explicit ParkingMap(const ParkingMapConfig & c);

  const std::vector<Segment> & white_lines() const {return white_;}   // 영상 정합용 흰 선 중심선
  // 목표 칸 안쪽 가장자리 (선 안쪽)
  double cell_x_min() const {return cell_x_min_;}
  double cell_x_max() const {return cell_x_max_;}
  double cell_y_min() const {return cell_y_min_;}
  double cell_y_max() const {return cell_y_max_;}
  Point2 cell_center() const {return {0.5 * (cell_x_min_ + cell_x_max_), 0.5 * (cell_y_min_ + cell_y_max_)};}
  double start_line_near_x() const {return -half_thick_;}   // 서쪽에서 올 때 처음 만나는 가장자리

private:
  std::vector<Segment> white_;
  double cell_x_min_, cell_x_max_, cell_y_min_, cell_y_max_;
  double half_thick_;
};

// 차체 네 모서리가 칸 선 안쪽으로 얼마나 들어와 있나 (음수 = 걸치거나 밖). 규정집: 4곳 모두 안쪽 15점
struct CellFit
{
  double min_margin = 0.0;       // 네 모서리 중 가장 작은 여유 [m]
  double margins[4] = {0, 0, 0, 0};   // 앞왼, 앞오른, 뒤왼, 뒤오른
  int corners_out = 0;           // 여유 < 0 인 모서리 수 → 0: 15점, 1: 7점, 2 이상: 0점
};
CellFit cell_fit(const ParkingMap & map, const Pose2D & rear_axle, double front, double rear, double half_width);

// 정지 자세 보고 (동작은 바꾸지 않는 계측). 차가 남쪽(−90°)을 보고 칸 중앙에 섰을 때 기준으로 잰 오차.
struct StopPoseReport
{
  double cx = 0.0;     // 차체 중심의 칸 중심 대비 옆(동서) 오차 [m]. + = 동쪽(차 기준 왼쪽)
  double dyaw = 0.0;   // 방향 오차 [deg]. yaw − (−90°)
  double dy = 0.0;     // 깊이 오차 [m]. 뒷축 y − 목표 y (+ = 덜 들어감, 북쪽)
};
// rear_axle: 뒷축 자세 (P 좌표). front/rear: 뒷축 → 앞·뒤 범퍼.
StopPoseReport stop_pose_report(const ParkingMap & map, const Pose2D & rear_axle, double front, double rear);

}  // namespace ar_parking
