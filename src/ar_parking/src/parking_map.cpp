#include "ar_parking/parking_map.hpp"

#include <algorithm>
#include <limits>

namespace ar_parking
{

ParkingMap::ParkingMap(const ParkingMapConfig & c)
{
  half_thick_ = c.start_line_half_thick;
  auto X = [&](double dxf_x) {return dxf_x - c.start_line_x;};
  auto Y = [&](double dxf_y) {return c.lane_center_y - dxf_y;};   // 남쪽 → y 음수
  // 시작선 (회랑을 가로지름)
  white_.push_back({{0.0, -c.lane_half_width}, {0.0, c.lane_half_width}});
  // 칸 위쪽 선, 1·2행 사이 선 (1~3열 전체)
  const double x0 = X(c.cell_col_x[0]), x3 = X(c.cell_col_x[3]);
  white_.push_back({{x0, Y(c.cell_top_y)}, {x3, Y(c.cell_top_y)}});
  white_.push_back({{x0, Y(c.cell_mid_y)}, {x3, Y(c.cell_mid_y)}});
  // 칸 사이 세로선 (안쪽 둘)
  for (int k = 1; k <= 2; ++k) {
    white_.push_back({{X(c.cell_col_x[k]), Y(c.cell_top_y)}, {X(c.cell_col_x[k]), Y(c.cell_bottom_y)}});
  }
  const int col = std::clamp(c.target_col, 1, 3);
  cell_x_min_ = X(c.cell_col_x[col - 1]) + c.line_half_width;
  cell_x_max_ = X(c.cell_col_x[col]) - c.line_half_width;
  cell_y_max_ = Y(c.cell_top_y) - c.line_half_width;
  cell_y_min_ = Y(c.cell_mid_y) + c.line_half_width;

  // ── 색 무관 테이프 정합용 추가 선 (노란 회랑 차선·주황 테두리) ──
  // 어느 선인지는 색이 아니라 도면 위치로 구분하므로, 테이프 점이 이 선들에도 맞아야 한다.
  // 위 흰 선에는 바깥 세로선(1·4열)이 없어 여기서만 들어간다 (중복 없음).
  if (c.extra_lines) {
    const double cx_west = X(c.corridor_x_min);        // 회랑 서쪽 끝 (카메라 범위)
    const double cells_e = X(c.cell_col_x[3]);          // 칸 구역 동쪽 가장자리
    // 북쪽 노란 차선: 회랑 전체 (서쪽 끝 ~ 칸 구역 동쪽). P y = +0.25
    // 남쪽 노란 차선은 흰 칸 위쪽 선(−0.27)과 2 cm 차라 지도에서 뺀다 (코디네이터 결정 c, 실측 띠 −0.28~−0.31)
    white_.push_back({{cx_west, Y(c.lane_north_y)}, {cells_e, Y(c.lane_north_y)}});
    // 주황 테두리: 바깥 칸 세로선(1·4열) + 2행 아래 가로선
    white_.push_back({{X(c.cell_col_x[0]), Y(c.cell_top_y)}, {X(c.cell_col_x[0]), Y(c.cell_bottom_y)}});
    white_.push_back({{X(c.cell_col_x[3]), Y(c.cell_top_y)}, {X(c.cell_col_x[3]), Y(c.cell_bottom_y)}});
    white_.push_back({{X(c.cell_col_x[0]), Y(c.cell_bottom_y)}, {X(c.cell_col_x[3]), Y(c.cell_bottom_y)}});
  }
}

CellFit cell_fit(const ParkingMap & map, const Pose2D & p, double front, double rear, double half_width)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  const double fx = c, fy = s, lx = -s, ly = c;   // 앞, 왼쪽
  const double lon[4] = {front, front, -rear, -rear};
  const double lat[4] = {half_width, -half_width, half_width, -half_width};
  CellFit f;
  f.min_margin = std::numeric_limits<double>::infinity();
  for (int k = 0; k < 4; ++k) {
    const double x = p.x + lon[k] * fx + lat[k] * lx;
    const double y = p.y + lon[k] * fy + lat[k] * ly;
    const double m = std::min({x - map.cell_x_min(), map.cell_x_max() - x,
        y - map.cell_y_min(), map.cell_y_max() - y});
    f.margins[k] = m;
    f.min_margin = std::min(f.min_margin, m);
    if (m < 0.0) {++f.corners_out;}
  }
  return f;
}

StopPoseReport stop_pose_report(const ParkingMap & map, const Pose2D & p, double front, double rear)
{
  const double kRad2Deg = 180.0 / std::acos(-1.0);
  const Point2 cen = map.cell_center();
  // 차체 중심 = 뒷축에서 앞으로 (front − rear)/2
  const double mid = 0.5 * (front - rear);
  const double body_cx = p.x + mid * std::cos(p.yaw);
  const double y_goal = cen.y + mid;   // 남쪽을 보고 차체 중심이 칸 중심일 때 뒷축 y
  StopPoseReport r;
  r.cx = body_cx - cen.x;
  r.dyaw = wrap(p.yaw - (-0.5 * std::acos(-1.0))) * kRad2Deg;
  r.dy = p.y - y_goal;
  return r;
}

}  // namespace ar_parking
