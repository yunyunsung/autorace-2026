#include "ar_lane_planner/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace ar_lane_planner
{

CameraIntrinsics mask_intrinsics(const CameraIntrinsics & k, int mask_w, int mask_h)
{
  const double s = static_cast<double>(mask_w) / k.width;
  return {k.fx * s, k.fy * s, k.cx * s, k.cy * s - (k.height * s - mask_h) / 2.0, mask_w, mask_h};
}

cv::Matx33d ground_homography(const CameraIntrinsics & k, double cam_x, double cam_y, double cam_h, double pitch)
{
  // 바닥점 d = (X−cam_x, Y−cam_y, −cam_h) 를 카메라 광학 좌표(x 오른쪽, y 아래, z 전방)로:
  //   xc = −(Y−cam_y),  yc = −sinθ·(X−cam_x) + h·cosθ,  zc = cosθ·(X−cam_x) + h·sinθ
  const double s = std::sin(pitch), c = std::cos(pitch);
  const cv::Matx33d a(0.0, -1.0, cam_y,
    -s, 0.0, s * cam_x + cam_h * c,
    c, 0.0, -c * cam_x + cam_h * s);
  const cv::Matx33d kk(k.fx, 0.0, k.cx, 0.0, k.fy, k.cy, 0.0, 0.0, 1.0);
  return (kk * a).inv();       // 바닥 → 픽셀 의 역
}

Bev::Bev(const cv::Matx33d & ground_h, double x_min, double x_max, double y_half, double res)
: h_(ground_h), x_min_(x_min), x_max_(x_max), y_half_(y_half), res_(res),
  rows_(static_cast<int>(std::lround((x_max - x_min) / res))),
  cols_(static_cast<int>(std::lround(2.0 * y_half / res)))
{
  const cv::Matx33d s(0.0, -1.0 / res, y_half / res,
    -1.0 / res, 0.0, x_max / res,
    0.0, 0.0, 1.0);
  m_ = s * h_;
}

cv::Mat Bev::warp(const cv::Mat & img) const
{
  cv::Mat out;
  cv::warpPerspective(img, out, cv::Mat(m_), cv::Size(cols_, rows_), cv::INTER_NEAREST);
  return out;
}

int Bev::row_of(double x) const
{
  return static_cast<int>(std::clamp((x_max_ - x) / res_, 0.0, static_cast<double>(rows_ - 1)));
}

int Bev::col_of(double y) const
{
  return static_cast<int>(std::clamp((y_half_ - y) / res_, 0.0, static_cast<double>(cols_ - 1)));
}

double Bev::x_of(int row) const {return x_max_ - (row + 0.5) * res_;}

double Bev::y_of(int col) const {return y_half_ - (col + 0.5) * res_;}

}  // namespace ar_lane_planner
