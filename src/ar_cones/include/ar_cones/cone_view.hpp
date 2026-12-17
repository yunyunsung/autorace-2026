// 라바콘 확인 그림 (BEV, 위에서 본 base_link). ROS 를 모른다 (OpenCV 만).
// 위 = 전방(x+), 왼쪽 = y+. 10cm 눈금, 50cm 굵은 눈금.
#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "ar_cones/midline.hpp"

namespace ar_cones
{

// 노란 상자 = 점 거르기 영역, 회색 점 = 버린 점, 흰 점 = 쓰는 점, 초록 선·점 = 중심선, 분홍 + = 목표점,
// 흰 사각형 = 차 (LIMO 0.32×0.22, 뒷바퀴 축 원점). 그릴 범위: 앞 1.7m, 뒤 0.3m, 좌우 0.8m (200px/m)
cv::Mat draw_cone_bev(
  const std::vector<Pt> & raw, const Midline & m, const MidlineConfig & cfg, const Pt * target,
  const std::string & caption);

}  // namespace ar_cones
