// LanePlanner 테스트. 정답은 옛 Python 경로 생성(autorace_control/lane.py)의 결과 (make_fixtures.py 가 만든 값).
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <opencv2/imgcodecs.hpp>
#include <string>

#include "ar_lane_planner/geometry.hpp"
#include "ar_lane_planner/lane_planner.hpp"
#include "reference_cases.hpp"

using ar_lane_planner::Bev;
using ar_lane_planner::CameraIntrinsics;
using ar_lane_planner::LanePlanner;
using ar_lane_planner::PlannerConfig;
using ar_lane_planner::Source;

namespace
{
const std::string kDir = TEST_DIR;

// 패키지 YAML 을 그대로 읽는다 (설정값이 YAML 한 곳에만 있게). 카메라 장착값은 공통 파일 vehicle.yaml (#28)
PlannerConfig load_yaml()
{
  const YAML::Node p = YAML::LoadFile(kDir + "/../config/lane_planner.yaml")["/**"]["ros__parameters"];
  const YAML::Node v = YAML::LoadFile(kDir + "/../../ar_bringup/config/vehicle.yaml")["/**"]["ros__parameters"];
  PlannerConfig c;
  c.cam_height = v["cam_height"].as<double>();
  c.cam_x = v["cam_x"].as<double>();
  c.cam_y = v["cam_y"].as<double>();
  c.cam_pitch_deg = v["cam_pitch_deg_topic"].as<double>();
  c.lane_width = p["lane_width"].as<double>();
  c.bev_x_min = p["bev_x_min"].as<double>();
  c.bev_x_max = p["bev_x_max"].as<double>();
  c.bev_y_half = p["bev_y_half"].as<double>();
  c.bev_res = p["bev_res"].as<double>();
  c.band_n = p["band_n"].as<int>();
  c.band_crop = p["band_crop"].as<double>();
  c.band_min = p["band_min"].as<int>();
  c.band_min_fill = p["band_min_fill"].as<double>();
  c.comp_min_area = p["comp_min_area"].as<double>();
  c.fit_tol = p["fit_tol"].as<double>();
  c.width_alpha = p["width_alpha"].as<double>();
  c.jump_max = p["jump_max"].as<double>();
  c.conf_pred_min = p["conf_pred_min"].as<double>();
  c.conf_strong = p["conf_strong"].as<double>();
  c.conf_ring = p["conf_ring"].as<double>();
  c.ring_below = p["ring_below"].as<double>();
  c.ring_r0 = p["ring_r0"].as<double>();
  c.ring_dr = p["ring_dr"].as<double>();
  c.ring_min_area = p["ring_min_area"].as<double>();
  c.ring_touch = p["ring_touch"].as<double>();
  c.path_x_min = p["path_x_min"].as<double>();
  c.path_x_max = p["path_x_max"].as<double>();
  c.path_step = p["path_step"].as<double>();
  return c;
}

// make_fixtures.py 와 같은 카메라 (LIMO Dabai DC1 1280x720 실측)
const CameraIntrinsics kCam{902.07, 902.07, 648.33, 317.78, 1280, 720};

LanePlanner make_planner()
{
  LanePlanner planner(load_yaml());
  planner.set_camera(kCam, 640, 360);
  return planner;
}

cv::Mat load_mask(const std::string & png)
{
  cv::Mat m = cv::imread(kDir + "/data/" + png, cv::IMREAD_GRAYSCALE);
  EXPECT_FALSE(m.empty()) << png;
  return m > 0;
}
}  // namespace

TEST(Geometry, MaskIntrinsicsCropsVertically)
{
  // 1280x720 → 640x360 은 같은 비율이라 크롭 없이 절반
  const auto k = ar_lane_planner::mask_intrinsics(kCam, 640, 360);
  EXPECT_NEAR(k.fx, 451.035, 1e-6);
  EXPECT_NEAR(k.cy, 158.89, 1e-6);
  // 640x480 → 640x360 은 위아래 60px 크롭: cy 가 60 줄어든다
  const auto k2 = ar_lane_planner::mask_intrinsics({500, 500, 320, 240, 640, 480}, 640, 360);
  EXPECT_NEAR(k2.cy, 180.0, 1e-9);
}

TEST(Geometry, HomographyMapsGroundPointBack)
{
  const auto k = ar_lane_planner::mask_intrinsics(kCam, 640, 360);
  const cv::Matx33d H = ar_lane_planner::ground_homography(k, 0.20, 0.0, 0.19, 5.0 * M_PI / 180.0);
  // 바닥 (1.0, 0.1) → 픽셀 → 바닥
  const cv::Matx33d G = H.inv();
  cv::Vec3d px = G * cv::Vec3d(1.0, 0.1, 1.0);
  cv::Vec3d g = H * px;
  EXPECT_NEAR(g[0] / g[2], 1.0, 1e-9);
  EXPECT_NEAR(g[1] / g[2], 0.1, 1e-9);
  // 왼쪽(+y) 바닥점은 광축 열(cx = 324.165)보다 왼쪽에 찍힌다
  EXPECT_LT(px[0] / px[2], 324.165);
}

TEST(Geometry, BevRowColRoundTrip)
{
  const auto k = ar_lane_planner::mask_intrinsics(kCam, 640, 360);
  Bev bev(ar_lane_planner::ground_homography(k, 0.2, 0.0, 0.19, 0.0873), 0.10, 1.40, 0.70, 0.01);
  EXPECT_EQ(bev.rows(), 130);
  EXPECT_EQ(bev.cols(), 140);
  EXPECT_EQ(bev.row_of(1.40), 0);
  EXPECT_EQ(bev.row_of(-5.0), 129);          // 격자 밖은 끝 칸으로
  EXPECT_NEAR(bev.x_of(bev.row_of(0.805)), 0.805, 0.006);
  EXPECT_NEAR(bev.y_of(bev.col_of(-0.25)), -0.25, 0.006);
}

TEST(LanePlanner, NotReadyWithoutCamera)
{
  LanePlanner planner(load_yaml());
  EXPECT_FALSE(planner.ready());
  const auto r = planner.plan(cv::Mat::zeros(360, 640, CV_8U));
  EXPECT_EQ(r.source, Source::kNone);
}

// 합성 마스크 8 가지(odom 있는 연속 프레임 포함)에서 Python 과 같은 결과
TEST(LanePlanner, MatchesPythonReference)
{
  for (const auto & c : kRefCases) {
    LanePlanner planner = make_planner();
    for (size_t f = 0; f < c.frames.size(); ++f) {
      const RefFrame & ref = c.frames[f];
      SCOPED_TRACE(std::string(c.name) + " frame " + std::to_string(f));
      std::optional<ar_pose::Pose2D> pose;
      if (ref.has_pose) {pose = ar_pose::Pose2D{ref.px, ref.py, ref.pyaw};}
      const auto r = planner.plan(load_mask(ref.png), pose);
      EXPECT_EQ(static_cast<int>(r.source), ref.source);
      EXPECT_NEAR(r.conf, ref.conf, 1e-6);
      EXPECT_NEAR(r.width, ref.width, 1e-6);
      ASSERT_EQ(r.points.size() * 3, ref.pts.size());
      for (size_t i = 0; i < r.points.size(); ++i) {
        EXPECT_NEAR(r.points[i].x, ref.pts[3 * i], 1e-6);
        EXPECT_NEAR(r.points[i].y, ref.pts[3 * i + 1], 1e-6);
        EXPECT_EQ(static_cast<int>(r.points[i].source), static_cast<int>(ref.pts[3 * i + 2]));
      }
      for (size_t i = 0; i < kRefXs.size(); ++i) {
        EXPECT_NEAR(r.y(kRefXs[i]), ref.y_at[i], 1e-6) << "x=" << kRefXs[i];
      }
    }
  }
}

TEST(LanePlanner, SampledPathFollowsCurve)
{
  LanePlanner planner = make_planner();
  const auto r = planner.plan(load_mask("right_curve_0.png"));
  // 0.05~1.30 m, 0.05 간격 = 26 점. 각 점은 y(x) 위
  ASSERT_EQ(r.path.size(), 26u);
  EXPECT_NEAR(r.path.front().x, 0.05, 1e-9);
  EXPECT_NEAR(r.path.back().x, 1.30, 1e-9);
  for (const auto & p : r.path) {
    EXPECT_NEAR(p.y, r.y(p.x), 1e-9);
  }
}

TEST(LanePlanner, RingPathIsStraightLineToTarget)
{
  LanePlanner planner = make_planner();
  const auto r = planner.plan(load_mask("ring_0.png"));
  ASSERT_EQ(r.source, Source::kDaRing);
  ASSERT_FALSE(r.path.empty());
  // 원점에서 목표점으로 가는 직선: 모든 점의 y/x 가 같다
  const double slope = r.path.front().y / r.path.front().x;
  for (const auto & p : r.path) {
    EXPECT_NEAR(p.y / p.x, slope, 1e-9);
    EXPECT_LE(std::hypot(p.x, p.y), 1.30 + 1e-9);
  }
}

TEST(LanePlanner, EmptyMaskGivesNoPath)
{
  LanePlanner planner = make_planner();
  const auto r = planner.plan(load_mask("empty_0.png"));
  EXPECT_EQ(r.source, Source::kNone);
  EXPECT_DOUBLE_EQ(r.conf, 0.0);
  EXPECT_TRUE(r.path.empty());
}

// 차가 크게 돈 뒤 먼 쪽 da 가 끊긴 프레임: 직전 경로를 odom 으로 보정해야 같은 차로로 본다.
// 보정하지 않으면(11-09 C++ 첫 버전) 감점 → 고리 폴백(곡선 안쪽을 가로지르는 직선)이 된다
TEST(LanePlanner, OdomCompensatedPredictionAvoidsRingFallback)
{
  const ar_pose::Pose2D p0{0.0, 0.0, 0.0}, p1{0.05, 0.0, -0.25};
  LanePlanner with = make_planner();
  with.plan(load_mask("sequence_odom_0.png"), p0);
  const auto r_with = with.plan(load_mask("sequence_odom_1.png"), p1);
  EXPECT_NE(r_with.source, Source::kDaRing);
  EXPECT_NEAR(r_with.conf, 0.5, 1e-9);

  LanePlanner without = make_planner();
  without.plan(load_mask("sequence_odom_0.png"));
  const auto r_without = without.plan(load_mask("sequence_odom_1.png"));
  EXPECT_EQ(r_without.source, Source::kDaRing);
}
