#include "ar_lidar/lidar_overlay.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <opencv2/imgproc.hpp>

namespace ar_lidar
{

namespace
{
const cv::Scalar kText(255, 255, 255);
const cv::Scalar kGrid(90, 90, 90);
const cv::Vec3f kDaColor(0.0f, 160.0f, 0.0f);
constexpr float kDaAlpha = 0.4f;
constexpr double kGridStep = 0.2;   // BEV 눈금 [m]

void tint_da(cv::Mat & img, const cv::Mat & da)
{
  if (da.empty() || da.size() != img.size() || da.type() != CV_8UC1) {
    return;
  }
  for (int r = 0; r < img.rows; ++r) {
    for (int c = 0; c < img.cols; ++c) {
      if (da.at<uint8_t>(r, c) > 127) {
        auto & px = img.at<cv::Vec3b>(r, c);
        for (int k = 0; k < 3; ++k) {
          px[k] = cv::saturate_cast<uint8_t>(px[k] * (1.0f - kDaAlpha) + kDaColor[k] * kDaAlpha);
        }
      }
    }
  }
}

cv::Mat draw_camera(
  const cv::Mat & img, const BevView & bev, const std::vector<cv::Point2d> & points,
  const std::vector<cv::Scalar> & colors)
{
  cv::Mat out = img.clone();
  for (size_t i = 0; i < points.size(); ++i) {
    const auto px = ground_to_pixel(bev, points[i]);
    if (px && px->x >= 0 && px->x < out.cols && px->y >= 0 && px->y < out.rows) {
      cv::circle(out, {static_cast<int>(px->x), static_cast<int>(px->y)}, 2, colors[i], cv::FILLED);
    }
  }
  cv::putText(out, "camera (ground contact)", {8, 18}, cv::FONT_HERSHEY_SIMPLEX, 0.5, kText, 1);
  return out;
}

cv::Mat draw_bev(
  const cv::Mat & img, const BevView & b, const std::vector<cv::Point2d> & points,
  const std::vector<cv::Scalar> & colors, int k)
{
  cv::Mat grid, out;
  cv::warpPerspective(img, grid, cv::Mat(b.grid_m), cv::Size(b.cols, b.rows), cv::INTER_LINEAR);
  cv::resize(grid, out, cv::Size(b.cols * k, b.rows * k), 0, 0, cv::INTER_NEAREST);
  for (double x = std::ceil(b.x_min / kGridStep) * kGridStep; x <= b.x_max + 1e-6; x += kGridStep) {
    const cv::Point p0 = bev_pixel(b, {x, b.y_half}, k), p1 = bev_pixel(b, {x, -b.y_half}, k);
    cv::line(out, p0, p1, kGrid, 1);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%.1f", x);
    cv::putText(out, buf, {p0.x + 2, p0.y - 2}, cv::FONT_HERSHEY_SIMPLEX, 0.4, kGrid, 1);
  }
  cv::line(out, bev_pixel(b, {b.x_min, 0.0}, k), bev_pixel(b, {b.x_max, 0.0}, k), kGrid, 1);
  for (size_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    if (p.x >= b.x_min && p.x <= b.x_max && std::abs(p.y) <= b.y_half) {
      cv::circle(out, bev_pixel(b, p, k), std::max(2, k / 2), colors[i], cv::FILLED);
    }
  }
  cv::putText(out, "BEV base_link", {8, 18}, cv::FONT_HERSHEY_SIMPLEX, 0.5, kText, 1);
  return out;
}
}  // namespace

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

std::optional<cv::Point2d> ground_to_pixel(const BevView & bev, const cv::Point2d & ground)
{
  const cv::Vec3d q = bev.ground_to_px * cv::Vec3d(ground.x, ground.y, 1.0);
  if (q[2] <= 1e-9) {
    return std::nullopt;
  }
  return cv::Point2d(q[0] / q[2], q[1] / q[2]);
}

cv::Point bev_pixel(const BevView & bev, const cv::Point2d & ground, int scale)
{
  // 반올림: 버림이면 (1.40 - 1.00) / 0.01 = 39.999… 처럼 부동소수 오차로 한 칸 어긋난다
  return {static_cast<int>(std::lround((bev.y_half - ground.y) / bev.res * scale)),
    static_cast<int>(std::lround((bev.x_max - ground.x) / bev.res * scale))};
}

std::vector<cv::Scalar> range_colors(const std::vector<float> & range, double r_min, double r_max)
{
  if (range.empty()) {
    return {};
  }
  cv::Mat t(static_cast<int>(range.size()), 1, CV_8UC1);
  for (size_t i = 0; i < range.size(); ++i) {
    const double v = std::clamp((range[i] - r_min) / std::max(r_max - r_min, 1e-6), 0.0, 1.0);
    t.at<uint8_t>(static_cast<int>(i)) = static_cast<uint8_t>(v * 255.0);
  }
  cv::Mat lut;
  cv::applyColorMap(t, lut, cv::COLORMAP_JET);
  std::vector<cv::Scalar> out;
  out.reserve(range.size());
  for (int i = 0; i < lut.rows; ++i) {
    const auto c = lut.at<cv::Vec3b>(i);
    out.emplace_back(c[0], c[1], c[2]);
  }
  return out;
}

cv::Mat draw_overlay(
  const cv::Mat & bgr, const cv::Mat & da, const BevView & bev, const std::vector<cv::Point2d> & points,
  const std::vector<float> & range, const OverlayStyle & style, const std::string & caption)
{
  cv::Mat img = to_mask_frame(bgr, bev.mask_w, bev.mask_h);
  tint_da(img, da);
  const auto colors = range_colors(range, style.color_range_min, style.color_range_max);
  const cv::Mat cam = draw_camera(img, bev, points, colors);
  const cv::Mat top = draw_bev(img, bev, points, colors, std::max(1, style.bev_scale));

  const int h = std::max(cam.rows, top.rows);
  cv::Mat out(h, cam.cols + top.cols, CV_8UC3, cv::Scalar::all(0));
  cam.copyTo(out(cv::Rect(0, 0, cam.cols, cam.rows)));
  top.copyTo(out(cv::Rect(cam.cols, 0, top.cols, top.rows)));
  cv::putText(out, caption, {8, h - 10}, cv::FONT_HERSHEY_SIMPLEX, 0.5, kText, 1, cv::LINE_AA);
  return out;
}

}  // namespace ar_lidar
