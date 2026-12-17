// 정적 장애물 회피 디버그 화면 (위에서 본 base_link 미터 격자). ROS 를 모른다 (OpenCV 만 쓴다).
// 그리는 것: 카메라 BEV 배경(있으면), 차선 경계, 차선별 통로(차선 색 얇은 선), 라이다 점, 이번 스캔 장애물(점유 차선 색),
//   차선별 빈 거리 막대, 상태 글.
// 화면 범위: x 0 ~ x_max + 0.1, y ±((lane_count − 0.5)·lane_width + edge_margin + 0.1). row 0 = 먼 쪽, col 0 = 왼쪽.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "ar_static_obstacle/obstacle_lanes.hpp"

namespace ar_static_obstacle
{

struct CameraBackground
{
  cv::Mat bgr;               // 원본 해상도 영상
  int mask_w, mask_h;        // BevGrid.mask_width/height
  cv::Matx33d ground_h;      // 마스크 픽셀 (u, v, 1) → 바닥 (x, y, 1) (BevGrid.ground_h)
};

struct OverlayBox
{
  std::vector<Point2> corners;   // base_link 네 점
  bool confirmed;                // 확정 상자 (흰 실선), 아니면 회색
};

// 주행 정보 (없으면 비워 둔다)
struct DriveOverlay
{
  std::vector<Point2> target_line;          // 고른 경로 (base_link 점열)
  std::optional<Point2> lookahead;          // 전방주시 점
  std::vector<OverlayBox> boxes;            // 기억한 장애물 상자
  std::vector<Point2> pass_points;          // 통과점 (줄 가운데 s)
  std::string line2;                        // 둘째 줄 글 (경로/정지·속도·조향)
};

struct ViewConfig
{
  double res;    // 화면 한 칸 [m]
  int scale;     // 한 칸을 이 배수로 키워 그린다
};

// raw_path: planner 경로 (얇은 노란 선), center: 실제로 쓴 차선 중심 (굵은 노란 선, 직선 두 점)
cv::Mat draw_scene(
  const std::optional<CameraBackground> & bg, const std::vector<Point2> & lidar,
  const std::vector<Point2> & raw_path, const std::vector<Point2> & center, int current_lane,
  const LaneScene & scene,
  const PerceptionConfig & cfg, const ViewConfig & view, const std::string & caption,
  const DriveOverlay & drive = {});

}  // namespace ar_static_obstacle
