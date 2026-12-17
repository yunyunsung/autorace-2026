#include "ar_static_obstacle/debug_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <opencv2/imgproc.hpp>

namespace ar_static_obstacle
{

namespace
{
constexpr double kMarginX = 0.1;   // 화면을 x_max 보다 이만큼 더 그린다 [m]
constexpr double kMarginY = 0.1;   // 화면을 감지 범위보다 이만큼 더 그린다 [m]
constexpr double kStep = 0.05;     // 차선 경계 선 샘플 간격 [m]
const cv::Scalar kText(255, 255, 255);
const cv::Scalar kGrid(80, 80, 80);
const cv::Scalar kRoi(0, 200, 255);
const cv::Scalar kLidar(200, 200, 200);
const cv::Scalar kUnassigned(160, 160, 160);
// 차선 색 (왼쪽, 가운데, 오른쪽, 그 밖)
const cv::Scalar kLane[] = {{255, 140, 0}, {0, 220, 0}, {0, 120, 255}, {255, 0, 255}};

cv::Scalar lane_color(int k)
{
  return kLane[std::clamp(k, 0, 3)];
}

std::string lane_name(int k, int count)
{
  if (count == 3) {
    static const char * names[] = {"L", "C", "R"};
    return names[k];
  }
  return std::to_string(k);
}

// planner 의 mask_intrinsics 와 같은 변환 (ar_lidar lidar_overlay 와 같다)
cv::Mat to_mask_frame(const cv::Mat & bgr, int mask_w, int mask_h)
{
  const double s = static_cast<double>(mask_w) / bgr.cols;
  const int nh = static_cast<int>(std::lround(bgr.rows * s));
  cv::Mat small;
  cv::resize(bgr, small, cv::Size(mask_w, nh), 0, 0, cv::INTER_AREA);
  if (nh >= mask_h) {
    const int top = (nh - mask_h) / 2;
    return small.rowRange(top, top + mask_h).clone();
  }
  cv::Mat out;
  const int top = (mask_h - nh) / 2;
  cv::copyMakeBorder(small, out, top, mask_h - nh - top, 0, 0, cv::BORDER_CONSTANT, cv::Scalar::all(0));
  return out;
}

struct Canvas
{
  double x_hi, y_half, px_per_m;
  cv::Point to_px(double x, double y) const
  {
    return {static_cast<int>(std::lround((y_half - y) * px_per_m)),
      static_cast<int>(std::lround((x_hi - x) * px_per_m))};
  }
  // 바닥 (x, y, 1) → 화면 픽셀
  cv::Matx33d ground_to_canvas() const
  {
    return {0.0, -px_per_m, y_half * px_per_m, -px_per_m, 0.0, x_hi * px_per_m, 0.0, 0.0, 1.0};
  }
};
}  // namespace

cv::Mat draw_scene(
  const std::optional<CameraBackground> & bg, const std::vector<Point2> & lidar,
  const std::vector<Point2> & raw_path, const std::vector<Point2> & center, int current_lane,
  const LaneScene & scene,
  const PerceptionConfig & cfg, const ViewConfig & view, const std::string & caption,
  const DriveOverlay & drive)
{
  // 내 차가 끝 차선에 있으면 3차선이 한쪽으로 (lane_count − 0.5)·폭 + 여유만큼 뻗는다: 어느 차선이든 다 보이게
  const double y_half = (cfg.lane_count - 0.5) * cfg.lane_width + cfg.edge_margin + kMarginY;
  const Canvas cv_{cfg.x_max + kMarginX, y_half, view.scale / view.res};
  const int w = static_cast<int>(std::lround(2.0 * cv_.y_half * cv_.px_per_m));
  const int h = static_cast<int>(std::lround(cv_.x_hi * cv_.px_per_m));
  cv::Mat out(h, w, CV_8UC3, cv::Scalar::all(0));

  // 카메라 BEV 배경: 마스크 픽셀 → 바닥 → 화면
  if (bg && !bg->bgr.empty()) {
    const cv::Mat small = to_mask_frame(bg->bgr, bg->mask_w, bg->mask_h);
    const cv::Matx33d m = cv_.ground_to_canvas() * bg->ground_h;
    cv::Mat warped;
    cv::warpPerspective(small, warped, cv::Mat(m), out.size(), cv::INTER_LINEAR);
    cv::addWeighted(warped, 0.6, out, 0.4, 0.0, out);
  }

  // 20cm 눈금과 ROI
  for (double x = 0.2; x <= cv_.x_hi + 1e-6; x += 0.2) {
    cv::line(out, cv_.to_px(x, cv_.y_half), cv_.to_px(x, -cv_.y_half), kGrid, 1);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%.1f", x);
    cv::putText(out, buf, cv_.to_px(x, cv_.y_half) + cv::Point(2, -2), cv::FONT_HERSHEY_SIMPLEX, 0.4, kGrid, 1);
  }
  {
    std::vector<cv::Point> roi;   // 감지 범위: 3차선 바깥 경계 + edge_margin, x 0 ~ x_max
    for (double x = 0.0; x <= cfg.x_max + 1e-6; x += kStep) {
      roi.push_back(cv_.to_px(x, band_left(center, x, current_lane, cfg)));
    }
    for (double x = cfg.x_max; x >= -1e-6; x -= kStep) {
      roi.push_back(cv_.to_px(x, band_right(center, x, current_lane, cfg)));
    }
    cv::polylines(out, roi, true, kRoi, 1);
  }

  // 차선 경계: 바깥 경계는 굵게 (가장자리 차선 침범 감점)
  const double half = cfg.lane_width / 2.0;
  for (int b = 0; b <= cfg.lane_count; ++b) {
    // 경계 b 는 차선 b 의 왼쪽 (b = lane_count 이면 마지막 차선의 오른쪽)
    const int k = std::min(b, cfg.lane_count - 1);
    const double side = (b == cfg.lane_count) ? -half : half;
    const bool outer = (b == 0 || b == cfg.lane_count);
    std::vector<cv::Point> line;
    for (double x = 0.0; x <= cfg.x_max + 1e-6; x += kStep) {
      line.push_back(cv_.to_px(x, lane_center(center, x, k, current_lane, cfg.lane_width) + side));
    }
    cv::polylines(out, line, false, outer ? cv::Scalar(255, 255, 255) : cv::Scalar(200, 200, 200), outer ? 2 : 1);
  }
  // 차선별 통로 (내 차가 차선 중앙을 달릴 때 차지하는 폭): 장애물이 여기 겹치면 그 차선 점유
  const double corridor = cfg.ego_half_width + cfg.side_clearance;
  for (int k = 0; k < cfg.lane_count; ++k) {
    for (double side : {-corridor, corridor}) {
      std::vector<cv::Point> line;
      for (double x = 0.0; x <= cfg.x_max + 1e-6; x += kStep) {
        line.push_back(cv_.to_px(x, lane_center(center, x, k, current_lane, cfg.lane_width) + side));
      }
      cv::polylines(out, line, false, lane_color(k) * 0.6, 1);
    }
  }
  // planner 경로 (얇게) 와 실제로 쓴 차선 중심 직선 (굵게)
  const auto draw_path = [&](const std::vector<Point2> & path, const cv::Scalar & col, int thick) {
      std::vector<cv::Point> line;
      for (const auto & p : path) {
        line.push_back(cv_.to_px(p.x, p.y));
      }
      if (line.size() >= 2) {
        cv::polylines(out, line, false, col, thick);
      }
    };
  draw_path(raw_path, cv::Scalar(0, 160, 160), 1);
  draw_path(center, cv::Scalar(0, 255, 255), 2);

  // 차선별 빈 거리 막대: 차선 중심을 따라 0 ~ free_dist
  for (int k = 0; k < cfg.lane_count && k < static_cast<int>(scene.free_dist.size()); ++k) {
    const double f = scene.free_dist[static_cast<size_t>(k)];
    const double c0 = lane_center(center, 0.0, k, current_lane, cfg.lane_width);
    const double cf = lane_center(center, f, k, current_lane, cfg.lane_width);
    cv::line(out, cv_.to_px(0.0, c0), cv_.to_px(f, cf), lane_color(k), 4);
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%s %.2f", lane_name(k, cfg.lane_count).c_str(), f);
    cv::putText(out, buf, cv_.to_px(0.05, c0) + cv::Point(-22, -6), cv::FONT_HERSHEY_SIMPLEX, 0.45, lane_color(k), 1);
  }

  // 라이다 점, 장애물 상자 (첫 점유 차선 색, 두 차선이면 이름 둘)
  for (const auto & p : lidar) {
    cv::circle(out, cv_.to_px(p.x, p.y), 2, kLidar, cv::FILLED);
  }
  for (const auto & o : scene.obstacles) {
    const cv::Scalar col = o.lanes.empty() ? kUnassigned : lane_color(o.lanes.front());
    cv::rectangle(out, cv_.to_px(o.x_max, o.y_max), cv_.to_px(o.x_min, o.y_min), col, 2);
    std::string label;
    for (int k : o.lanes) {
      label += (label.empty() ? "" : ",") + lane_name(k, cfg.lane_count);
    }
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%s %.2f", label.empty() ? "-" : label.c_str(), o.x_min);
    cv::putText(out, buf, cv_.to_px(o.x_min, o.y_max) + cv::Point(0, 14), cv::FONT_HERSHEY_SIMPLEX, 0.45, col, 1);
  }

  // 차 앞범퍼 위치 표시 (x = 0.26)
  cv::line(out, cv_.to_px(0.26, 0.11), cv_.to_px(0.26, -0.11), cv::Scalar(255, 255, 255), 2);

  // 주행: 기억한 상자(흰색 확정·회색 대기), 고른 경로(분홍), 통과점(마름모), 전방주시 점
  const cv::Scalar kTarget(255, 0, 255);
  for (const auto & b : drive.boxes) {
    std::vector<cv::Point> poly;
    for (const auto & c : b.corners) {poly.push_back(cv_.to_px(c.x, c.y));}
    cv::polylines(out, poly, true, b.confirmed ? cv::Scalar(255, 255, 255) : cv::Scalar(140, 140, 140), 1);
  }
  for (size_t k = 1; k < drive.target_line.size(); ++k) {
    cv::line(out, cv_.to_px(drive.target_line[k - 1].x, drive.target_line[k - 1].y),
      cv_.to_px(drive.target_line[k].x, drive.target_line[k].y), kTarget, 2);
  }
  for (const auto & p : drive.pass_points) {
    cv::drawMarker(out, cv_.to_px(p.x, p.y), kTarget, cv::MARKER_DIAMOND, 12, 2);
  }
  if (drive.lookahead) {
    cv::circle(out, cv_.to_px(drive.lookahead->x, drive.lookahead->y), 7, kTarget, 2);
    cv::line(out, cv_.to_px(0.0, 0.0), cv_.to_px(drive.lookahead->x, drive.lookahead->y), kTarget, 1);
  }
  if (!drive.line2.empty()) {
    cv::putText(out, drive.line2, {8, 38}, cv::FONT_HERSHEY_SIMPLEX, 0.5, kTarget, 1, cv::LINE_AA);
  }
  return out;
}

}  // namespace ar_static_obstacle
