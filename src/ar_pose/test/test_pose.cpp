// Pose2D·OdomBuffer 테스트
#include <gtest/gtest.h>

#include <cmath>

#include "ar_pose/pose.hpp"

using namespace ar_pose;

TEST(OdomBuffer, InterpolatesPoseAndWrapsYaw)
{
  OdomBuffer buf(1.5);
  EXPECT_FALSE(buf.at(0.0).has_value());
  buf.push(0.0, {0.0, 0.0, 3.0});
  buf.push(1.0, {1.0, 2.0, -3.0});      // 3.0 → -3.0 은 +0.283 rad 돈 것
  const auto p = buf.at(0.5);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->x, 0.5, 1e-12);
  EXPECT_NEAR(p->y, 1.0, 1e-12);
  EXPECT_NEAR(wrap(p->yaw - (3.0 + 0.5 * (2 * M_PI - 6.0))), 0.0, 1e-12);
  EXPECT_NEAR(buf.at(-1.0)->x, 0.0, 1e-12);     // 버퍼 밖은 가장 가까운 값
  EXPECT_NEAR(buf.at(9.0)->x, 1.0, 1e-12);
  buf.push(3.0, {3.0, 0.0, 0.0});               // horizon 1.5 초 밖은 버린다
  EXPECT_NEAR(buf.at(0.0)->x, 3.0, 1e-12);
}

TEST(Pose2D, BaseWorldRoundTrip)
{
  const Pose2D pose{1.0, 2.0, 0.7};
  const Point2 w = pose.to_world({0.3, -0.2});
  const Point2 b = pose.to_base(w);
  EXPECT_NEAR(b.x, 0.3, 1e-12);
  EXPECT_NEAR(b.y, -0.2, 1e-12);
}

