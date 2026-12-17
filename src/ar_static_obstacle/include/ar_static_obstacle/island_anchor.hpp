// 섬 위치를 주행 중에 표지판으로 다시 잡는다 (2026-11-19). ROS 를 모른다.
//
// 왜: 계획기는 섬 시작을 도면 거리(시작선 → 섬 4.36 m)로 놓는데, 11-18 저녁 bag 31개에서 실제 표지판(섬 끝 바로 뒤)은
//   계획기의 섬 시작보다 −0.26 ~ +0.24 m 에 있었다 (표지판 중심, bag 19개) (시작선을 못 보고 거리로 들어오면 크게 틀린다). 표지판은 라이다에 작은 덩어리로 찍힌다.
// 표지판으로 보는 조건 (모두 만족해야 한다. 못 채우면 지금처럼 도면 거리)
//   1. 작다: 덩어리의 길이·폭이 둘 다 max_size 이하 (bag 의 표지판 덩어리 0.08~0.22 m. LIMO 는 옆면이 보이면 0.28 m 넘는다)
//   2. 있을 만한 자리: 앞면이 도면상 섬 시작에서 앞뒤 window 안, 가운데 차로 중심에서 옆으로 차로 한 칸(lane_width) 안.
//      (지시서 출발점은 '가운데 차로 폭 안' 이었다. bag 재생에서 노드의 차로 중심선이 섬 근처에서 0.3~0.45 m 옆으로 어긋나
//       — 3차선 축 오차 3~5° 가 5 m 앞에서 그만큼 벌어진다 — 표지판이 그 조건에서 걸러졌다: 184200·193404·183305.
//       넓혀도 31개 bag 에서 장애물을 표지판으로 본 경우는 0 건. 표지판은 섬 가운데 = 가운데 차로 중심선 위에 있으므로,
//       노드는 차로 중심선도 '시작선 쪽 중심 ~ 표지판' 직선으로 바로잡는다 (섬·도로 경계의 옆 위치가 같이 맞는다))
//   3. 카메라가 같은 방향에서 표지판을 봤다 (카메라 위치에서 표지판 검출 상자 가운데로 뻗은 반직선과 덩어리 방향 차이 ≤ cam_tol.
//      bag 19개 검출 532개: 차이 중앙 1.4°, 95 % 4.6°)
//   4. min_scans 스캔 연속으로 같은 자리 (track_tol 안)
//   5. 보정량이 window 를 넘으면 무시
// 섬 끝 = 표지판 앞면 − (√2 − 1)·반지름: 표지판 받침(반지름 r)이 45° 로 뾰족한 섬 끝 안에 서 있으면 받침 중심은 끝에서 √2·r 뒤다
#pragma once

#include <optional>
#include <vector>

#include "ar_static_obstacle/obstacle_lanes.hpp"

namespace ar_static_obstacle
{

struct IslandAnchorConfig
{
  double lane_width = 0.52;   // 가운데 차로 폭 [m] (조건 2)
  double max_size = 0.22;     // 표지판 덩어리 최대 크기 [m] (조건 1): cluster 최소 LIMO 폭과 같은 값
  double window = 0.4;        // 예상 위치 앞뒤·보정 한계 [m] (조건 2·5, 지시서 값)
  double cam_tol = 0.105;     // 카메라와 라이다 방향 차이 한계 [rad] (6°)
  int min_scans = 3;          // 연속 스캔 수 (조건 4)
  double track_tol = 0.08;    // 같은 자리로 보는 거리 [m] (= cluster_dist)
  double cam_x = 0.255;       // 뒷바퀴 축 → 카메라 [m] (ar_bringup vehicle.yaml cam_x)
};

class IslandAnchor
{
public:
  explicit IslandAnchor(const IslandAnchorConfig & cfg = IslandAnchorConfig()) : cfg_(cfg) {}
  void set_config(const IslandAnchorConfig & cfg) {cfg_ = cfg;}
  void reset();

  // 카메라가 표지판을 봤다: 그때 카메라 위치 (계획 좌표 s, d) 와 표지판을 본 방향 (계획 축 기준 각 [rad]).
  // 표지판은 움직이지 않으므로 이 반직선을 기억해 두고, 라이다 덩어리가 그 위에 있으면 '카메라 확인' 이다.
  // (11-19 bag 재생: 카메라는 3 m 밖에서 먼저 보고 라이다 덩어리(3점 이상)는 2 초쯤 뒤 1.5 m 안에서야 생긴다.
  //  같은 순간의 차 기준 방향끼리만 견주면 그 사이 차가 움직이고 돌아서 놓쳤다: 184200·183305·193404)
  void on_camera(const Point2 & cam_sd, double dir);
  // 이번 스캔의 덩어리 (계획 좌표 s-d), 가운데 차로 중심선, island_ref = 도면 거리로 놓은 섬 시작 s (보정 전 값).
  // 조건을 모두 채우면 새 섬 시작 s 를 돌려준다 (그 뒤에도 표지판이 보이는 동안 조금씩 다듬는다). 아니면 nullopt
  std::optional<double> update(const std::vector<Obstacle> & clusters, const Line & center, double island_ref);
  // 표지판으로 확정한 덩어리를 뺀 목록 (섬 가상 상자가 그 자리를 덮으므로 장애물 상자로 또 넣지 않는다)
  std::vector<Obstacle> filter(const std::vector<Obstacle> & clusters) const;

  bool anchored() const {return anchored_;}
  double island_s() const {return island_s_;}          // 다시 잡은 섬 시작 (anchored 일 때)
  Point2 sign() const {return {sign_s_, sign_d_};}     // 확정한 표지판 덩어리 가운데 (s, d): 섬 가운데가 지나는 자리
  int scans() const {return scans_;}
  bool camera_ok() const {return cam_ok_;}
  // 분석용 출력 (three_lane_map_viz.py): 후보 덩어리 자리, 필요한 스캔 수, 카메라가 본 반직선
  bool viz_have() const {return have_;}
  Point2 viz_cand() const {return {cs_, cd_};}
  int viz_min_scans() const {return cfg_.min_scans;}
  bool viz_ray(double & s, double & d, double & dir) const
  {
    if (!ray_) {return false;}
    s = ray_->from.x; d = ray_->from.y; dir = ray_->dir;
    return true;
  }

private:
  IslandAnchorConfig cfg_;
  bool have_ = false, cam_ok_ = false, anchored_ = false;
  double cs_ = 0.0, cd_ = 0.0;        // 후보 덩어리 가운데 (s, d)
  double front_ = 0.0, radius_ = 0.0; // 앞면 s, 반지름
  double sign_s_ = 0.0, sign_d_ = 0.0, sign_r_ = 0.0;   // 확정한 표지판의 가운데·반지름 (후보가 바뀌어도 다시 확정될 때까지 유지)
  int scans_ = 0;
  double island_s_ = 0.0;
  struct Ray {Point2 from; double dir;};
  std::optional<Ray> ray_;            // 카메라가 마지막으로 표지판을 본 반직선
  bool on_ray(double s, double d) const;   // (s, d) 가 그 반직선 위에 있는가 (cam_tol 안)
};

}  // namespace ar_static_obstacle
