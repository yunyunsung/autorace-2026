// 라이다 ↔ 카메라 BEV 정합 확인 그림. ROS 를 모른다 (OpenCV 만 쓴다).
// BEV 정보는 ar_lane_planner 의 BevGrid 와 같은 뜻이다: 마스크 픽셀 (u, v) ↔ 바닥 base_link (x, y),
// 격자 row 0 = x_max(먼 쪽), col 0 = +y_half(왼쪽), 한 칸 res [m].
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace ar_lidar
{

struct BevView
{
  int mask_w, mask_h;          // BEV 가 기준으로 삼는 마스크 크기 [px]
  int rows, cols;              // 격자 크기
  double x_min, x_max, y_half, res;
  cv::Matx33d ground_to_px;    // 바닥 (x, y, 1) → 마스크 픽셀 (BevGrid.ground_h 의 역행렬)
  cv::Matx33d grid_m;          // 마스크 픽셀 → 격자 칸 (BevGrid.grid_m)
};

struct OverlayStyle
{
  double color_range_min;   // 점 색 (거리) 범위 [m]
  double color_range_max;
  int bev_scale;            // BEV 한 칸을 이 배수로 키워 그린다
};

// planner 의 mask_intrinsics 와 같은 변환: 가로 기준 비율 유지 축소 후 세로 가운데 크롭/패딩
cv::Mat to_mask_frame(const cv::Mat & bgr, int mask_w, int mask_h);

// 바닥점 (x, y, 0) → 마스크 픽셀. 카메라 뒤쪽이면 nullopt
std::optional<cv::Point2d> ground_to_pixel(const BevView & bev, const cv::Point2d & ground);

// 바닥점 → 키운 BEV 그림의 픽셀 (scale = bev_scale)
cv::Point bev_pixel(const BevView & bev, const cv::Point2d & ground, int scale);

// 거리 → JET 색 (가까울수록 파랑)
std::vector<cv::Scalar> range_colors(const std::vector<float> & range, double r_min, double r_max);

// 확인 화면 한 장: 왼쪽 마스크 해상도 영상(라이다 점의 바닥 접점), 오른쪽 BEV(20cm 눈금).
// bgr: 원본 해상도 영상, da: 마스크 해상도 mono8 (비어 있으면 겹치지 않음), points: base_link [m]
cv::Mat draw_overlay(
  const cv::Mat & bgr, const cv::Mat & da, const BevView & bev, const std::vector<cv::Point2d> & points,
  const std::vector<float> & range, const OverlayStyle & style, const std::string & caption);

}  // namespace ar_lidar
