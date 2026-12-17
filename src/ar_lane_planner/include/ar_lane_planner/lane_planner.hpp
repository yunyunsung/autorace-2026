// DA 마스크 → 차로 중심 경로. ROS 를 모른다.
//
// 절차
// 1. da 마스크를 BEV(바닥 좌표, base_link)로 편다.
// 2. 화면 맨 아래(가까운 쪽) 왜곡 구간을 자른다: 카메라가 보기 시작하는 거리 + band_crop 부터 bev_x_max 까지.
// 3. 그 안에서 '내 차로' da 덩어리 하나를 고른다 (가장 가까이서 시작하고 예측 중심에 가까운 덩어리).
// 4. 그 구간을 전방 방향 띠 band_n 개로 나누고, 띠마다 덩어리 da 픽셀의 무게중심을 점으로 찍는다.
//    da 가 band_min_fill 미만인 띠는 버린다. 시야 경계에 닿은 띠도 같은 무게중심 (표시만 kDaEdge).
// 5. 점들을 다항식(4점 이상 2차, 3점 1차)으로 맞춘다. fit_tol 넘게 벗어난 점 하나는 빼고 다시 맞춘다.
//    점 범위 밖은 끝점 접선으로 연장한다.
// 6. 신뢰도 = 유효 띠 수 / band_n. 근거가 약한데(< conf_strong) 직전 경로와 jump_max 넘게 다르면 × 0.3.
// 7. 유효 띠가 band_min 개 미만이거나 신뢰도가 ring_below 미만이면 고리 폴백:
//    차 앞 고리(ring_r0 ~ +ring_dr) 안 내 차로 da 의 무게중심으로 가는 직선.
//
// 예측(3, 6): 직전 경로를 직전 영상 시각 포즈로 world 에 놓고 이번 영상 시각 포즈로 다시 차 기준으로 옮긴다
//   (프레임 사이 차 이동 보정, 옛 Python _pred_y 와 같음). 포즈가 없으면 직전 경로를 그대로 쓴다.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "ar_lane_planner/geometry.hpp"
#include "ar_pose/pose.hpp"

namespace ar_lane_planner
{

// 경로 근거. 값은 ar_msgs/LanePath 의 SOURCE_* 상수와 같다
enum class Source : uint8_t
{
  kNone = 0,     // 경로 없음
  kDa = 3,       // 띠 무게중심, 대부분 띠가 시야 안
  kDaRing = 5,   // 고리 폴백
  kDaEdge = 6,   // 띠 무게중심, 대부분 띠가 시야 경계에 닿음
};

struct PlannerConfig
{
  double cam_height, cam_x, cam_y, cam_pitch_deg, lane_width;
  double bev_x_min, bev_x_max, bev_y_half, bev_res;
  int band_n;
  double band_crop;
  int band_min;
  double band_min_fill, comp_min_area, fit_tol, width_alpha, jump_max, conf_pred_min, conf_strong;
  double conf_ring, ring_below, ring_r0, ring_dr, ring_min_area, ring_touch;
  double path_x_min, path_x_max, path_step;
};

struct BandPoint
{
  double x, y;
  Source source;
};

struct PathPoint
{
  double x, y;
};

// 한 프레임의 결과. 좌표는 그 영상 시각의 base_link
struct LanePath
{
  Source source = Source::kNone;
  double conf = 0.0;
  double width = 0.0;                  // 추정 차로 폭 [m]
  std::vector<BandPoint> points;       // 경로를 만든 띠 점
  std::vector<PathPoint> path;         // path_x_min ~ path_x_max 경로 점 (kNone 이면 비어 있음)

  // 중심선 y(x). 띠 경로는 스무딩 곡선(범위 밖 접선 연장), 고리 폴백은 원점→목표 직선
  double y(double x) const;

  // 내부 표현
  std::vector<double> coef;            // 스무딩 다항식 계수 (낮은 차수부터)
  double x_lo = 0.0, x_hi = 0.0;       // 스무딩에 쓴 점 범위
  std::optional<std::array<double, 2>> ray;   // 고리 폴백 목표점 (x, y)
  double line_b = 0.0;                 // 고리 폴백 기울기 y = b·x
  std::optional<ar_pose::Pose2D> pose_img;    // 이 영상 시각의 world(odom) 포즈 (다음 프레임 예측 보정용)
};

class LanePlanner
{
public:
  explicit LanePlanner(const PlannerConfig & cfg);

  // 설정을 바꾼다. 카메라 관련 값이 바뀌면 BEV 를 다시 만들고 예측을 지운다
  void set_config(const PlannerConfig & cfg);
  // 카메라 내부 파라미터와 마스크 크기로 BEV 를 만든다
  void set_camera(const CameraIntrinsics & k, int mask_w, int mask_h);

  bool ready() const {return bev_.has_value();}
  const Bev & bev() const {return *bev_;}
  const PlannerConfig & config() const {return cfg_;}

  // da: 0 이 아니면 da 인 CV_8U 마스크 (set_camera 의 마스크 크기)
  // pose_img: 그 영상 시각의 odom 포즈 (없으면 직전 경로 예측을 차 이동만큼 보정하지 않는다)
  LanePath plan(const cv::Mat & da, const std::optional<ar_pose::Pose2D> & pose_img = std::nullopt);

  void reset();   // 예측과 폭 추정을 처음으로

private:
  void rebuild();
  LanePath ring_fallback(const cv::Mat & da_b, std::vector<BandPoint> pts) const;
  std::function<double(double)> predictor(const std::optional<ar_pose::Pose2D> & pose_img) const;
  LanePath finish(LanePath r) const;   // 경로 점 채우기
  double vis_start() const;

  PlannerConfig cfg_;
  std::optional<CameraIntrinsics> cam_;
  int mask_w_ = 0, mask_h_ = 0;
  std::optional<Bev> bev_;
  cv::Mat vis_;                        // BEV 에서 카메라에 보이는 칸
  cv::Mat gx_, gy_, gr_;               // 칸마다 바닥 x, y, 원점 거리 (CV_64F)
  double width_ = 0.0;
  std::optional<LanePath> prev_;
};

}  // namespace ar_lane_planner
