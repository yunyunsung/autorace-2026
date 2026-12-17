#include "ar_cones/cone_view.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace ar_cones
{

namespace
{
constexpr double kXMin = -0.3, kXMax = 1.7, kYHalf = 0.8, kPxPerM = 200.0;
}  // namespace

cv::Mat draw_cone_bev(
  const std::vector<Pt> & raw, const Midline & m, const MidlineConfig & cfg, const Pt * target,
  const std::string & caption)
{
  const int w = static_cast<int>(std::lround(2.0 * kYHalf * kPxPerM));
  const int h = static_cast<int>(std::lround((kXMax - kXMin) * kPxPerM));
  cv::Mat img(h, w, CV_8UC3, cv::Scalar(30, 30, 30));
  auto px = [&](const Pt & p) {
      return cv::Point(static_cast<int>(std::lround((kYHalf - p.y) * kPxPerM)),
        static_cast<int>(std::lround((kXMax - p.x) * kPxPerM)));
    };

  // 눈금 10cm, 50cm 마다 진하게
  for (int i = static_cast<int>(std::ceil(kXMin * 10)); i <= static_cast<int>(kXMax * 10); ++i) {
    const cv::Scalar c = i % 5 == 0 ? cv::Scalar(80, 80, 80) : cv::Scalar(50, 50, 50);
    cv::line(img, px({i / 10.0, kYHalf}), px({i / 10.0, -kYHalf}), c, 1);
  }
  for (int i = static_cast<int>(std::ceil(-kYHalf * 10)); i <= static_cast<int>(kYHalf * 10); ++i) {
    const cv::Scalar c = i % 5 == 0 ? cv::Scalar(80, 80, 80) : cv::Scalar(50, 50, 50);
    cv::line(img, px({kXMin, i / 10.0}), px({kXMax, i / 10.0}), c, 1);
  }
  // 차, 노란 상자
  cv::rectangle(img, px({kBodyFront, kBodyHalfWidth}), px({-kBodyRear, -kBodyHalfWidth}), cv::Scalar(230, 230, 230), 1);
  cv::circle(img, px({0.0, 0.0}), 3, cv::Scalar(230, 230, 230), -1);
  cv::rectangle(img, px({cfg.x_max, cfg.y_left}), px({-kBodyRear, -cfg.y_right}), cv::Scalar(0, 200, 230), 1);

  for (const auto & p : raw) {cv::circle(img, px(p), 1, cv::Scalar(90, 90, 90), -1);}
  for (const auto & p : m.noise) {cv::circle(img, px(p), 2, cv::Scalar(60, 60, 230), -1);}   // 버린 작은 덩어리: 빨강
  for (const auto & p : m.points) {cv::circle(img, px(p), 2, cv::Scalar(255, 255, 255), -1);}
  for (const auto & c : m.clusters) {   // 장애물 덩어리: 주황 원
    cv::circle(img, px(c.c), 9, cv::Scalar(0, 140, 255), 1, cv::LINE_AA);
  }
  for (size_t i = 1; i < m.path.size(); ++i) {
    cv::line(img, px(m.path[i - 1]), px(m.path[i]), cv::Scalar(80, 230, 80), 2);
    cv::circle(img, px(m.path[i]), 3, cv::Scalar(80, 230, 80), -1);
  }
  if (target) {cv::drawMarker(img, px(*target), cv::Scalar(220, 80, 220), cv::MARKER_CROSS, 14, 2);}

  // 글자: 폭을 넘으면 공백에서 줄바꿈
  std::string line;
  int y = 18;
  auto flush = [&]() {
      cv::putText(img, line, {6, y}, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
      y += 18;
      line.clear();
    };
  size_t pos = 0;
  while (pos <= caption.size()) {
    const size_t sp = std::min(caption.find(' ', pos), caption.size());
    const std::string word = caption.substr(pos, sp - pos);
    const std::string next = line.empty() ? word : line + " " + word;
    int base = 0;
    if (!line.empty() && cv::getTextSize(next, cv::FONT_HERSHEY_SIMPLEX, 0.45, 1, &base).width > w - 12) {
      flush();
      line = word;
    } else {
      line = next;
    }
    pos = sp + 1;
  }
  if (!line.empty()) {flush();}
  return img;
}

}  // namespace ar_cones
