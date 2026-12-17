#include "ar_motion_calib/report.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace ar_motion_calib
{
namespace
{
std::string num(double v, int prec = 4)
{
  if (!std::isfinite(v)) {return "null";}
  std::ostringstream o;
  o << std::fixed << std::setprecision(prec) << v;
  return o.str();
}
}  // namespace

std::string to_yaml(const TestParams & p, const CalibResult & r, const ParkingPlan * plan)
{
  std::ostringstream y;
  y << "test: " << to_string(p.kind) << "\n";
  y << "params: {speed: " << num(p.speed, 3) << ", steer: " << num(p.steer, 3)
    << ", angle_deg: " << num(p.angle_deg, 1) << ", distance: " << num(p.distance, 3)
    << ", post_distance: " << num(p.post_distance, 3) << ", lead_deg: " << num(p.lead_deg, 1)
    << "}\n";
  y << "ok: " << (r.ok ? "true" : "false") << "\n";
  if (!r.ok) {
    y << "reason: \"" << r.reason << "\"\n";
  }
  y << "gyro_bias: " << num(r.gyro_bias, 5) << "        # [rad/s]\n";

  if (p.kind == TestKind::kCircle) {
    y << "radius: " << num(r.radius) << "           # 뒷축 회전반경 [m]\n";
    y << "l_eff: " << num(r.l_eff) << "            # 유효 축거 = R·tan|steer| [m]\n";
    y << "mean_speed: " << num(r.mean_speed) << "       # [m/s]\n";
    y << "yaw_rate: " << num(r.yaw_rate) << "         # [rad/s], 왼쪽 +\n";
    y << "measured_deg: " << num(r.measured_deg, 1) << "\n";
  } else {
    y << "dist_at_stop_cmd: " << num(r.dist_at_stop_cmd) << " # 정지 명령까지 odom 거리 [m]\n";
    y << "speed_at_stop_cmd: " << num(r.speed_at_stop_cmd) << "\n";
    y << "stop_distance: " << num(r.stop_distance) << "    # 정지 명령 → 정지 [m]\n";
    y << "stop_time: " << num(r.stop_time, 3) << "         # [s]\n";
    y << "total_distance: " << num(r.total_distance) << "   # 출발 → 정지 odom 거리 [m]\n";
  }
  if (p.kind == TestKind::kTurn) {
    y << "turn_deg: " << num(r.turn_deg, 1) << "\n";
    y << "final_pose: {x: " << num(r.final_pose.x) << ", y: " << num(r.final_pose.y)
      << "}   # 뒷축, 출발 기준 x 앞 y 왼쪽 [m]\n";
    y << "final_yaw_deg: " << num(r.final_yaw_deg, 1) << "\n";
    y << "bumper: {x: " << num(r.bumper_x) << ", y: " << num(r.bumper_y)
      << "}   # 앞범퍼 중앙, 출발 때 앞범퍼 기준 [m]\n";
    y << "tape: {bumper_x: null, bumper_y: null, yaw_deg: null}   # 줄자 실측을 적어서 보내기\n";
  }
  if (p.kind == TestKind::kStraight) {
    y << "tape: {distance: null}   # 줄자로 잰 앞범퍼 이동거리를 적어서 보내기\n";
  }

  if (plan != nullptr) {
    y << "parking_plan:            # 이 R로 1행 2열 전면 진입 (docs/parking/T자주차_설계자료.md)\n";
    y << "  radius: " << num(plan->radius) << "\n";
    y << "  turn_start_from_line: " << num(plan->turn_start_from_line, 3)
      << "   # 뒷축이 시작선을 지나 이만큼 가면 우회전 [m]\n";
    y << "  post_straight: " << num(plan->post_straight, 3) << "\n";
    y << "  north_clearance: " << num(plan->north_clearance, 3) << "\n";
    y << "  side_clearance: " << num(plan->side_clearance, 3) << "\n";
    y << "  cell_margin_x: " << num(plan->cell_margin_x, 3) << "\n";
    y << "  cell_margin_y: " << num(plan->cell_margin_y, 3) << "\n";
    y << "  max_radius_error: " << num(max_radius_error(*plan), 3)
      << "   # R 이 이만큼 틀려도 칸 안 [m]\n";
    y << "  feasible: " << (plan->feasible ? "true" : "false") << "\n";
  }
  return y.str();
}

}  // namespace ar_motion_calib
