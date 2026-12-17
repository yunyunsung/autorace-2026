#include <gtest/gtest.h>

#include <cmath>

#include "ar_parking/parking_map.hpp"
#include "ar_parking/speed_profile.hpp"

using ar_parking::ParkingMap;
using ar_parking::Pose2D;
using ar_parking::SpeedProfileParams;
using ar_parking::speed_at;
using ar_parking::stop_pose_report;

namespace
{
// 회전 시작 s=1.5, 전체 2.5, v_corridor 0.35, v_track 0.20, a_dec 0.4, margin 0.10
SpeedProfileParams make(double v_corridor = 0.35)
{
  return SpeedProfileParams{v_corridor, 0.20, 0.10, 0.12, 0.4, 0.10, 1.5, 2.5};
}
}  // namespace

// 속도 계획이 어디서나 v_corridor 를 넘지 않는다
TEST(SpeedProfile, NeverExceedsCorridor)
{
  const auto p = make();
  for (double s = 0.0; s < p.path_length; s += 0.01) {
    EXPECT_LE(speed_at(p, s), p.v_corridor + 1e-9) << "s=" << s;
  }
}

// 회전 전까지 s 가 늘수록 속도가 증가하지 않는다 (감속만)
TEST(SpeedProfile, NonIncreasingUntilTurn)
{
  const auto p = make();
  const double s_slow = p.s_turn_start - p.turn_slow_margin;
  double prev = speed_at(p, 0.0);
  for (double s = 0.0; s <= s_slow; s += 0.01) {
    const double v = speed_at(p, s);
    EXPECT_LE(v, prev + 1e-9) << "s=" << s;
    prev = v;
  }
}

// s_slow 에서 정확히 v_track
TEST(SpeedProfile, ReachesVTrackAtSlowPoint)
{
  const auto p = make();
  const double s_slow = p.s_turn_start - p.turn_slow_margin;
  EXPECT_NEAR(speed_at(p, s_slow), p.v_track, 1e-9);
  EXPECT_NEAR(speed_at(p, p.s_turn_start), p.v_track, 1e-9);   // s ≥ s_slow 이면 v_track
}

// 회랑 앞쪽에서는 v_corridor (감속에 필요한 거리가 충분하면)
TEST(SpeedProfile, CorridorFullSpeedFarFromTurn)
{
  const auto p = make();
  EXPECT_NEAR(speed_at(p, 0.0), p.v_corridor, 1e-9);
}

// 끝 final_dist 안이면 v_final
TEST(SpeedProfile, FinalDistUsesVFinal)
{
  const auto p = make();
  EXPECT_NEAR(speed_at(p, p.path_length - 0.05), p.v_final, 1e-9);
  EXPECT_NEAR(speed_at(p, p.path_length), p.v_final, 1e-9);
}

// v_corridor = v_track 이면 회전 전까지 모두 v_track (기존과 같음)
TEST(SpeedProfile, CorridorEqualsTrackMatchesOld)
{
  const auto p = make(0.20);   // v_corridor = v_track
  for (double s = 0.0; s < p.s_turn_start; s += 0.01) {
    if (p.path_length - s < p.final_dist) {continue;}
    EXPECT_NEAR(speed_at(p, s), p.v_track, 1e-9) << "s=" << s;
  }
}

// 감속 구간 모양: v(s_slow − d) = sqrt(v_track² + 2·a·d) 가 v_corridor 로 잘릴 때까지
TEST(SpeedProfile, DecelMatchesFormula)
{
  const auto p = make();
  const double s_slow = p.s_turn_start - p.turn_slow_margin;
  const double d = 0.05;
  const double expect = std::min(p.v_corridor,
    std::sqrt(p.v_track * p.v_track + 2.0 * p.a_dec * d));
  EXPECT_NEAR(speed_at(p, s_slow - d), expect, 1e-9);
}

// 정지 자세 보고: 칸 중앙에 남쪽을 보고 정확히 섰을 때 cx·dyaw·dy 모두 0
TEST(StopPoseReport, ZeroWhenCentered)
{
  const ParkingMap map;
  const double front = 0.26, rear = 0.06;
  // 칸 중심 (1.25, −0.575), 남쪽을 보고 차체 중심이 칸 중심이면 뒷축 y = −0.575 + 0.10
  const auto r = stop_pose_report(map, Pose2D{1.25, -0.475, -M_PI / 2}, front, rear);
  EXPECT_NEAR(r.cx, 0.0, 1e-9);
  EXPECT_NEAR(r.dyaw, 0.0, 1e-9);
  EXPECT_NEAR(r.dy, 0.0, 1e-9);
}

// cx: 뒷축이 동쪽으로 +3 cm 이고 남쪽을 보면 차체 중심도 +3 cm (전방 오프셋은 y 성분만)
TEST(StopPoseReport, LateralOffsetEast)
{
  const ParkingMap map;
  const auto r = stop_pose_report(map, Pose2D{1.28, -0.475, -M_PI / 2}, 0.26, 0.06);
  EXPECT_NEAR(r.cx, 0.03, 1e-9);
  EXPECT_NEAR(r.dyaw, 0.0, 1e-9);
  EXPECT_NEAR(r.dy, 0.0, 1e-9);
}

// dy: 뒷축이 목표보다 북쪽(덜 들어감)이면 +
TEST(StopPoseReport, DepthShallow)
{
  const ParkingMap map;
  const auto r = stop_pose_report(map, Pose2D{1.25, -0.425, -M_PI / 2}, 0.26, 0.06);
  EXPECT_NEAR(r.dy, 0.05, 1e-9);   // −0.425 − (−0.475)
}

// dyaw: yaw 가 −85° 면 +5°
TEST(StopPoseReport, YawError)
{
  const ParkingMap map;
  const auto r = stop_pose_report(map, Pose2D{1.25, -0.475, -85.0 * M_PI / 180.0}, 0.26, 0.06);
  EXPECT_NEAR(r.dyaw, 5.0, 1e-6);
}
