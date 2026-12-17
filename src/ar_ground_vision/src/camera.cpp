#include "ar_ground_vision/camera.hpp"

#include <cmath>

namespace ar_ground_vision
{
namespace
{
const double kPi = std::acos(-1.0);
}  // namespace

bool project_ground(const CameraModel & c, double x, double y, double & u, double & v)
{
  // ar_lane_planner/geometry.cpp ground_homography 와 같은 식 + 왜곡
  const double dx = x - c.cam_x, dy = y - c.cam_y, dz = -c.cam_h;
  const double xl = -dy, yl = -dz, zl = dx;   // 수평 광학 프레임 (x 오른쪽, y 아래, z 앞)
  const double th = c.pitch_deg * kPi / 180.0;
  const double cp = std::cos(th), sp = std::sin(th);
  const double xc = xl, yc = yl * cp - zl * sp, zc = yl * sp + zl * cp;   // 아래로 숙인 카메라
  if (zc <= 1e-6) {return false;}
  const double a = xc / zc, b = yc / zc, r2 = a * a + b * b;
  const auto & d = c.d;
  const double rad = (1 + d[0] * r2 + d[1] * r2 * r2 + d[4] * r2 * r2 * r2) /
    (1 + d[5] * r2 + d[6] * r2 * r2 + d[7] * r2 * r2 * r2);
  const double ad = a * rad + 2 * d[2] * a * b + d[3] * (r2 + 2 * a * a);
  const double bd = b * rad + d[2] * (r2 + 2 * b * b) + 2 * d[3] * a * b;
  u = c.fx * ad + c.cx;
  v = c.fy * bd + c.cy;
  return u >= 0.0 && u < c.width - 1 && v >= 0.0 && v < c.height - 1;
}

}  // namespace ar_ground_vision
