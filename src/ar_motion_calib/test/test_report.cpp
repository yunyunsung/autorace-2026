#include <gtest/gtest.h>

#include <string>

#include "ar_motion_calib/report.hpp"

using ar_motion_calib::CalibResult;
using ar_motion_calib::ParkingGeometry;
using ar_motion_calib::TestKind;
using ar_motion_calib::TestParams;

namespace
{
bool has(const std::string & s, const std::string & k) {return s.find(k) != std::string::npos;}
}

TEST(Report, CircleWithPlan)
{
  TestParams p;
  p.kind = TestKind::kCircle;
  CalibResult r;
  r.ok = true;
  r.radius = 0.3712;
  r.l_eff = 0.2025;
  const auto plan = ar_motion_calib::plan_front_right(ParkingGeometry{}, r.radius);
  const std::string y = ar_motion_calib::to_yaml(p, r, &plan);
  EXPECT_TRUE(has(y, "test: circle"));
  EXPECT_TRUE(has(y, "ok: true"));
  EXPECT_TRUE(has(y, "radius: 0.3712"));
  EXPECT_TRUE(has(y, "parking_plan:"));
  EXPECT_TRUE(has(y, "turn_start_from_line:"));
  EXPECT_FALSE(has(y, "stop_distance"));   // 원 주행에 없는 항목은 안 적음
}

TEST(Report, AbortedHasReason)
{
  TestParams p;
  p.kind = TestKind::kStop;
  CalibResult r;
  r.ok = false;
  r.reason = "sensor timeout";
  const std::string y = ar_motion_calib::to_yaml(p, r);
  EXPECT_TRUE(has(y, "ok: false"));
  EXPECT_TRUE(has(y, "reason: \"sensor timeout\""));
  EXPECT_FALSE(has(y, "parking_plan:"));
}

TEST(Report, NanWrittenAsNull)
{
  TestParams p;
  p.kind = TestKind::kStraight;
  CalibResult r;   // 값이 전부 NaN
  const std::string y = ar_motion_calib::to_yaml(p, r);
  EXPECT_TRUE(has(y, "total_distance: null"));
  EXPECT_FALSE(has(y, "nan"));
}
