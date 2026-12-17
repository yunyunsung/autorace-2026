// 카메라·바닥 좌표 변환과 BEV 격자. ROS 를 모른다.
//
// 좌표 규약 (모든 ar_ 패키지 공통)
//   base_link: x 전방, y 왼쪽. 원점 = 뒷바퀴 축 중앙 (Ackermann 회전 기준점)
//   BEV 격자: row 0 = bev_x_max(먼 쪽), col 0 = +bev_y_half(왼쪽), 한 칸 = res [m]
#pragma once

#include <opencv2/core.hpp>

namespace ar_lane_planner
{

// camera_info 의 내부 파라미터 (원본 영상 해상도 기준)
struct CameraIntrinsics
{
  double fx, fy, cx, cy;
  int width, height;
};

// 원본 내부 파라미터를 마스크 해상도로 바꾼다. 가로는 영상 전체를 비율대로 줄였다고 보고,
// 세로가 남으면 위아래 크롭, 모자라면 위아래 패딩 (예: 640x480 → 640x360 가운데 크롭이면 cy 가 60 줄어든다).
// 반환의 width/height 는 마스크 크기.
CameraIntrinsics mask_intrinsics(const CameraIntrinsics & k, int mask_w, int mask_h);

// 이미지 픽셀 (u, v, 1) → 바닥 base_link (x, y, 1) 호모그래피.
// cam_x, cam_y: 카메라 위치 [m], cam_h: 바닥→렌즈 높이 [m], pitch: 아래로 숙인 각 [rad]
cv::Matx33d ground_homography(const CameraIntrinsics & k, double cam_x, double cam_y, double cam_h, double pitch);

// 바닥 조감도 격자
class Bev
{
public:
  Bev(const cv::Matx33d & ground_h, double x_min, double x_max, double y_half, double res);

  // 마스크(이미지 해상도) → BEV 격자. 최근접 보간이라 마스크 값이 섞이지 않는다
  cv::Mat warp(const cv::Mat & img) const;

  int row_of(double x) const;   // 격자 밖이면 끝 칸
  int col_of(double y) const;
  double x_of(int row) const;   // 칸 가운데 좌표
  double y_of(int col) const;

  int rows() const {return rows_;}
  int cols() const {return cols_;}
  double x_min() const {return x_min_;}
  double x_max() const {return x_max_;}
  double y_half() const {return y_half_;}
  double res() const {return res_;}
  const cv::Matx33d & ground_h() const {return h_;}      // 이미지 → 바닥
  const cv::Matx33d & grid_m() const {return m_;}        // 이미지 → BEV 격자

private:
  cv::Matx33d h_, m_;
  double x_min_, x_max_, y_half_, res_;
  int rows_, cols_;
};

}  // namespace ar_lane_planner
