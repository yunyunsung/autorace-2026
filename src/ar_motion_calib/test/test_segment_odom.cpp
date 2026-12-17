#include <gtest/gtest.h>

#include <cmath>

#include "ar_motion_calib/segment_odom.hpp"

using ar_motion_calib::Pose2D;
using ar_motion_calib::SegmentOdom;
using ar_motion_calib::SlipModel;

TEST(SegmentOdom, StraightForward)
{
  SegmentOdom o;
  for (int i = 0; i < 100; ++i) {o.update(0.2, 0.0, 0.02);}
  EXPECT_NEAR(o.pose().x, 0.4, 1e-9);
  EXPECT_NEAR(o.pose().y, 0.0, 1e-9);
  EXPECT_NEAR(o.path_length(), 0.4, 1e-9);
}

TEST(SegmentOdom, ReverseMovesBackwardPathPositive)
{
  SegmentOdom o;
  for (int i = 0; i < 50; ++i) {o.update(-0.2, 0.0, 0.02);}
  EXPECT_NEAR(o.pose().x, -0.2, 1e-9);
  EXPECT_NEAR(o.path_length(), 0.2, 1e-9);
}

// 왼쪽 반원: v 0.2, ω 0.5 → R 0.4, 중심 (0, 0.4) → 180° 뒤 (0, 0.8)
TEST(SegmentOdom, LeftHalfCircle)
{
  const double kPi = std::acos(-1.0);
  SegmentOdom o;
  const double dt = 0.01;
  const int n = static_cast<int>(std::round(kPi / 0.5 / dt));
  for (int i = 0; i < n; ++i) {o.update(0.2, 0.5, dt);}
  EXPECT_NEAR(o.yaw_change(), n * 0.5 * dt, 1e-9);
  EXPECT_NEAR(o.pose().x, 0.0, 2e-3);
  EXPECT_NEAR(o.pose().y, 0.8, 2e-3);
}

TEST(SegmentOdom, ResetToStartPose)
{
  SegmentOdom o;
  o.update(0.2, 0.1, 0.02);
  o.reset(Pose2D{1.0, 2.0, std::acos(-1.0) / 2});
  EXPECT_DOUBLE_EQ(o.path_length(), 0.0);
  EXPECT_DOUBLE_EQ(o.yaw_change(), 0.0);
  for (int i = 0; i < 50; ++i) {o.update(0.2, 0.0, 0.02);}
  EXPECT_NEAR(o.pose().x, 1.0, 1e-9);
  EXPECT_NEAR(o.pose().y, 2.2, 1e-9);
}

TEST(SegmentOdom, IgnoresBadDt)
{
  SegmentOdom o;
  o.update(0.2, 0.3, 0.0);
  o.update(0.2, 0.3, -0.1);
  o.update(0.2, 0.3, 0.5);   // 끊김
  EXPECT_DOUBLE_EQ(o.pose().x, 0.0);
  EXPECT_DOUBLE_EQ(o.yaw_change(), 0.0);
}

// 미끄러짐 보정: 회전 중에는 거리가 늘고, 왼쪽 회전이면 진행 방향이 바깥(오른쪽)으로 밀린다
TEST(SegmentOdom, SlipModelLengthensCornerAndPushesOutward)
{
  SegmentOdom plain, slip(SlipModel{0.6, 0.15});
  for (int i = 0; i < 100; ++i) {
    plain.update(1.0, 1.0, 0.01);
    slip.update(1.0, 1.0, 0.01);
  }
  EXPECT_GT(slip.path_length(), plain.path_length() * 1.1);
  // 같은 방향 변화에서 왼쪽(y)으로 덜 감
  EXPECT_LT(slip.pose().y / slip.path_length(), plain.pose().y / plain.path_length());
}

TEST(SegmentOdom, SlipModelNoEffectOnStraight)
{
  SegmentOdom plain, slip(SlipModel{0.6, 0.15});
  for (int i = 0; i < 100; ++i) {
    plain.update(0.5, 0.0, 0.02);
    slip.update(0.5, 0.0, 0.02);
  }
  EXPECT_NEAR(slip.pose().x, plain.pose().x, 1e-12);
  EXPECT_NEAR(slip.pose().y, plain.pose().y, 1e-12);
}
