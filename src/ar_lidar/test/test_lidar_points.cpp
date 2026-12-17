// ar_lidar 테스트: 스캔 → base_link 변환, 걸러내기, 정합 화면의 좌표 변환
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "ar_lidar/lidar_overlay.hpp"
#include "ar_lidar/lidar_points.hpp"

using ar_lidar::BevView;
using ar_lidar::LidarMount;
using ar_lidar::RangeLimit;
using ar_lidar::scan_to_base;

namespace
{
constexpr double kTol = 1e-5;
const RangeLimit kWide{0.01, 10.0};

// planner 의 ground_homography 와 같은 카메라 (바닥 → 픽셀)
cv::Matx33d ground_to_px(double fx, double cx, double cy, double cam_x, double cam_h, double pitch)
{
  const double s = std::sin(pitch), c = std::cos(pitch);
  const cv::Matx33d a(0.0, -1.0, 0.0, -s, 0.0, s * cam_x + cam_h * c, c, 0.0, -c * cam_x + cam_h * s);
  const cv::Matx33d k(fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0);
  return k * a;
}

BevView test_bev()
{
  return {640, 360, 130, 140, 0.10, 1.40, 0.70, 0.01,
    ground_to_px(451.0, 320.0, 160.0, 0.255, 0.19, 4.4 * M_PI / 180.0), cv::Matx33d::eye()};
}
}  // namespace

TEST(ScanToBase, ConfigMountLoads)
{
  const YAML::Node p =
    YAML::LoadFile(std::string(TEST_DIR) + "/../config/lidar_points.yaml")["/**"]["ros__parameters"];
  const double x = p["lidar_x"].as<double>(), y = p["lidar_y"].as<double>(), yaw = p["lidar_yaw_deg"].as<double>();
  EXPECT_GT(x, 0.0);                  // 라이다는 뒷바퀴 축 앞에 있다
  EXPECT_LT(std::abs(y), 0.15);
  EXPECT_LT(std::abs(yaw), 15.0);
  EXPECT_LT(p["range_min"].as<double>(), p["range_max"].as<double>());
}

TEST(ScanToBase, IdentityMountKeepsLidarFrame)
{
  // 0°(정면), +90°(왼쪽) 두 점
  const auto pts = scan_to_base({1.0f, 2.0f}, 0.0, M_PI / 2, 0.0, 100.0, {0.0, 0.0, 0.0}, kWide);
  ASSERT_EQ(pts.size(), 2u);
  EXPECT_NEAR(pts[0].x, 1.0, kTol);
  EXPECT_NEAR(pts[0].y, 0.0, kTol);
  EXPECT_NEAR(pts[1].x, 0.0, kTol);
  EXPECT_NEAR(pts[1].y, 2.0, kTol);
  EXPECT_FLOAT_EQ(pts[1].range, 2.0f);
}

TEST(ScanToBase, MountOffsetAndYaw)
{
  // 정면 1m 점: 라이다가 (0.2, 0.05) 에 있고 왼쪽(CCW)으로 90° 돌아 있으면 base 의 왼쪽 1m 에 찍힌다
  const auto pts = scan_to_base({1.0f}, 0.0, 0.01, 0.0, 100.0, {0.2, 0.05, 90.0}, kWide);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 0.2, kTol);
  EXPECT_NEAR(pts[0].y, 1.05, kTol);
}

TEST(ScanToBase, SmallNegativeYawMovesForwardPointRight)
{
  // 지금 보정값처럼 yaw -2° 이면 정면 점이 오른쪽(-y)으로 r·sin2° 만큼 간다
  const auto pts = scan_to_base({1.0f}, 0.0, 0.01, 0.0, 100.0, {0.198, 0.0, -2.0}, kWide);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].y, -std::sin(2.0 * M_PI / 180.0), kTol);
}

TEST(ScanToBase, DropsInvalidAndOutOfRange)
{
  const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
  // inf, nan, 0, 드라이버 최소(0.1) 미만, limit 최대(3.0) 초과, 정상 1개
  const std::vector<float> r{inf, nan, 0.0f, 0.05f, 3.5f, 1.0f};
  const auto pts = scan_to_base(r, 0.0, 0.1, 0.1, 64.0, {0.0, 0.0, 0.0}, {0.05, 3.0});
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_FLOAT_EQ(pts[0].range, 1.0f);
  EXPECT_NEAR(pts[0].x, std::cos(0.5), kTol);   // 6번째 빔 각도 = 5 × 0.1 rad
}

TEST(Overlay, MaskFrameMatchesPlannerCrop)
{
  // 1280x720 → 640x360 (크롭 없음), 640x480 → 640x360 (위아래 60줄 크롭)
  EXPECT_EQ(ar_lidar::to_mask_frame(cv::Mat(720, 1280, CV_8UC3, cv::Scalar::all(0)), 640, 360).size(),
    cv::Size(640, 360));
  cv::Mat tall(480, 640, CV_8UC3, cv::Scalar::all(0));
  tall.row(60).setTo(cv::Scalar(255, 255, 255));   // 크롭 뒤 첫 줄
  const cv::Mat m = ar_lidar::to_mask_frame(tall, 640, 360);
  ASSERT_EQ(m.size(), cv::Size(640, 360));
  EXPECT_EQ(m.at<cv::Vec3b>(0, 320)[0], 255);
}

TEST(Overlay, GroundPointProjectsAheadAndRejectsBehind)
{
  const BevView b = test_bev();
  const auto ahead = ar_lidar::ground_to_pixel(b, {1.0, 0.0});
  ASSERT_TRUE(ahead);
  EXPECT_NEAR(ahead->x, 320.0, 1e-6);        // 중심선 위 점은 화면 가운데
  const auto nearer = ar_lidar::ground_to_pixel(b, {0.7, 0.0});
  ASSERT_TRUE(nearer);
  EXPECT_GT(nearer->y, ahead->y);            // 가까울수록 화면 아래
  const auto left = ar_lidar::ground_to_pixel(b, {1.0, 0.2});
  ASSERT_TRUE(left);
  EXPECT_LT(left->x, 320.0);                 // 왼쪽(+y) 은 화면 왼쪽
  EXPECT_FALSE(ar_lidar::ground_to_pixel(b, {0.0, 0.0}));   // 카메라 뒤
}

TEST(Overlay, BevPixelFollowsGridConvention)
{
  const BevView b = test_bev();
  EXPECT_EQ(ar_lidar::bev_pixel(b, {1.40, 0.70}, 1), cv::Point(0, 0));       // row 0 = x_max, col 0 = +y_half
  EXPECT_EQ(ar_lidar::bev_pixel(b, {1.00, 0.00}, 4), cv::Point(280, 160));   // 0.70/0.01×4, 0.40/0.01×4
}
