#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "ar_ground_vision/bev_mask.hpp"

using ar_ground_vision::Band;
using ar_ground_vision::BandParams;
using ar_ground_vision::BevMask;
using ar_ground_vision::BevParams;
using ar_ground_vision::CameraModel;

namespace
{
// 왜곡 없는 카메라로 픽셀 → 바닥 (project_ground 의 역)
bool pixel_to_ground(const CameraModel & c, double u, double v, double & x, double & y)
{
  const double a = (u - c.cx) / c.fx, b = (v - c.cy) / c.fy;
  const double th = c.pitch_deg * M_PI / 180.0, cp = std::cos(th), sp = std::sin(th);
  const double yl = b * cp + sp, zl = -b * sp + cp;   // 수평 프레임 광선 (x = a)
  if (yl <= 1e-6) {return false;}
  const double lam = c.cam_h / yl;
  x = c.cam_x + lam * zl;
  y = c.cam_y - lam * a;
  return true;
}

struct Stripe
{
  double x0, x1, y0, y1;   // 바닥 사각형 [m]
};

// 640x360 마스크 (카메라 1280x720 을 반으로 줄인 것): 사각형 안 바닥이면 255
std::vector<uint8_t> render(const CameraModel & c, const std::vector<Stripe> & s, int w = 640, int h = 360)
{
  std::vector<uint8_t> m(w * h, 0);
  for (int v = 0; v < h; ++v) {
    for (int u = 0; u < w; ++u) {
      double x, y;
      if (!pixel_to_ground(c, (u + 0.5) * c.width / w, (v + 0.5) * c.height / h, x, y)) {continue;}
      for (const auto & r : s) {
        if (x >= r.x0 && x < r.x1 && y >= r.y0 && y < r.y1) {m[v * w + u] = 255;}
      }
    }
  }
  return m;
}

CameraModel model()
{
  CameraModel c;
  c.d.fill(0.0);
  c.pitch_deg = 6.5;
  return c;
}

std::vector<Band> bands_of(const BevMask & bev, const std::vector<uint8_t> & m)
{
  std::vector<uint8_t> valid, on;
  EXPECT_TRUE(bev.sample(m.data(), 640, 360, 640, valid, on));
  return bev.find_bands(valid, on, BandParams{});
}
}  // namespace

// 정지선(4 cm) 하나: 가까운 가장자리 거리를 1~2 cm 안으로
TEST(BevMask, FindsLineNearEdge)
{
  const CameraModel c = model();
  const BevMask bev(c, BevParams{});
  for (double lx : {0.65, 0.80, 1.00, 1.30}) {
    const auto b = bands_of(bev, render(c, {{lx, lx + 0.04, -0.27, 0.27}}));
    ASSERT_EQ(b.size(), 1u) << lx;
    EXPECT_NEAR(b[0].x_near, lx, 0.015) << lx;
    EXPECT_NEAR(b[0].x_far, lx + 0.04, 0.02) << lx;
    EXPECT_FALSE(b[0].clipped);
  }
}

// 횡단보도: 정지선 + 세로 줄무늬(가로선 아님) + 맞은편 선 → 두 띠, 줄무늬는 띠가 아님
TEST(BevMask, CrosswalkGivesTwoBandsNotStripes)
{
  const CameraModel c = model();
  const BevMask bev(c, BevParams{});
  std::vector<Stripe> s{{0.70, 0.74, -0.27, 0.27}, {1.31, 1.35, -0.27, 0.27}};
  for (int k = 0; k < 4; ++k) {   // 줄무늬 폭 7 cm, 간격 6 cm
    const double y0 = -0.24 + k * 0.13;
    s.push_back({0.77, 1.00, y0, y0 + 0.07});
    s.push_back({1.04, 1.27, y0, y0 + 0.07});
  }
  const auto b = bands_of(bev, render(c, s));
  ASSERT_EQ(b.size(), 2u);
  EXPECT_NEAR(b[0].x_near, 0.70, 0.015);
  EXPECT_NEAR(b[1].x_near, 1.31, 0.02);
}

// 화면 아래끝에 걸친 선은 clipped (가까운 가장자리를 모름)
TEST(BevMask, LineAtImageBottomIsClipped)
{
  const CameraModel c = model();
  const BevMask bev(c, BevParams{});
  const auto b = bands_of(bev, render(c, {{0.40, 0.66, -0.27, 0.27}}));
  ASSERT_EQ(b.size(), 1u);
  EXPECT_TRUE(b[0].clipped);
}

// 두꺼운 덩어리(마름모·글자)와 한쪽만 덮은 띠는 가로선이 아님
TEST(BevMask, RejectsThickBlobAndPartialBand)
{
  const CameraModel c = model();
  const BevMask bev(c, BevParams{});
  EXPECT_TRUE(bands_of(bev, render(c, {{0.80, 1.00, -0.27, 0.27}})).empty());
  EXPECT_TRUE(bands_of(bev, render(c, {{0.80, 0.84, 0.0, 0.27}})).empty());
}

// 가로세로비가 카메라와 다른 마스크는 쓰지 않는다
TEST(BevMask, RejectsWrongAspect)
{
  const CameraModel c = model();
  const BevMask bev(c, BevParams{});
  std::vector<uint8_t> m(640 * 480, 0), valid, on;
  EXPECT_FALSE(bev.sample(m.data(), 640, 480, 640, valid, on));
}
