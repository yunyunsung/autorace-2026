// 3차선 추적: 가운데 차선 중심선을 월드(odom)에 고정해 두고, 카메라(DA·LL) 평행선 맞춤으로 계속 보정하며 지금 차선 번호를 정한다.
// ROS 를 모른다.
//
// 왜: 카메라 DA 는 "지금 내 차선" 을 잡으므로 차선을 넘어가는 순간 내 차선 중심이 차선 폭만큼 튄다.
//   차선 번호를 파라미터로 고정하면 넘어간 뒤 모든 차선 할당이 한 칸씩 틀린다.
// 방법
//   1. 카메라 점(LanePoints: DA 차선 중심 경로 점 + LL 차선 선 점, 이번 프레임 것)을 월드로 옮긴다.
//   2. 그 점에 평행선 묶음을 맞춘다 (fit_lane_family): "차선 중심 = c + k·lane_width, 차선 선 = 중심 ± lane_width/2".
//      LL 선은 중심이 아니라 '중심과 평행하고 반 차선 옆' 으로 쓴다. LL 이 1개든 3개든 같은 식이고, DA 가 어느 차선을 잡았든 맞는다.
//      방향은 추적 중이면 지금 차선 방향 ± kSpanTrack 에서, 못 찾으면(또는 처음) 차 방향 ± kSpanInit 에서 찾는다.
//   3. 묶음 중 하나를 측정값으로: 처음엔 차(뒷바퀴 축)에 가장 가까운 것 = start_lane 중심, 그 뒤엔 지금 차선의 예상 중심(x_ref)에 가장 가까운 것.
//      예상과 차이는 언제나 lane_width/2 안이라 문턱으로 버리지 않는다 (예전 15cm 문턱은 예상이 한 번 밀리면 맞는 카메라도
//      계속 버려 수십 초 오도메트리만 갔다, 실차 so_1113_214407).
//   4. 차선의 방향·옆 거리를 칼만 필터로 고친다 (openpilot·Autoware 의 차선·위치 추정과 같은 방식).
//      처음 측정은 '많이 불확실' 로 시작해 다음 몇 장이 크게 반영된다: 첫 한 장이 엉뚱한 선에 맞아도 0.3~0.5 초 안에 고쳐진다
//      (예전 15% 고정 비율은 첫 장이 25~30° 틀리자 4 초 넘게 못 고쳐 차가 차선 밖으로 나갔다, 실차 so_1113_230258·230416).
//      자리 잡은 뒤에는 한 장에 약 15% 만 반영해 흔들리지 않는다. 방향이 연속으로 크게(3σ) 어긋나면 방향만 다시 잡는다.
//      옆 거리는 반 차선 가까이(15 cm 넘게) 다르면 어느 차선인지 애매해 쓰지 않고 다시 잡지도 않는다 (차선 번호가 뒤집히지 않게).
//      confident(): 방향·옆 거리가 충분히 확실한가. 노드는 아니면 천천히 가고 회피 경로를 잠그지 않는다.
//   5. 지금 차선 = 차(뒷바퀴 축) 위치에서 가장 가까운 차선. 경계 근처에서 오가지 않게 새 차선 중심이
//      지금 차선보다 kLaneHyst 이상 가까울 때만 바꾼다. 카메라가 없어도 오도메트리로 넘어간 걸 안다.
// 차선 번호는 왼쪽부터 0. 차선 k 중심 = 가운데 차선 중심을 왼쪽(+y)으로 (1 − k)·lane_width 만큼 수직 이동.
#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "ar_static_obstacle/obstacle_lanes.hpp"

namespace ar_static_obstacle
{

struct Pose2
{
  double x, y, yaw;   // odom 프레임 [m, m, rad]
};

struct TrackerConfig
{
  double lane_width;   // [m]
  int lane_count;
  double x_ref;        // 추적 중 예상 차선과 비교해 측정 차선을 고르는 전방 거리 [m] (카메라 BEV 안)
};

// 카메라 점 (base_link). centers = DA 내 차선 중심 경로 점, lines = LL 마스크 차선 선 점
struct LanePoints
{
  std::vector<Point2> centers;
  std::vector<Point2> lines;
};

// 평행 차선 묶음 (월드): 방향 th, 차선 중심 = 왼쪽 법선 방향 거리 d ≡ c (mod lane_width)
struct LaneFamily
{
  double th = 0.0, c = 0.0;
  double inlier = 0.0;   // 3cm 안에 든 점 비율
  size_t n = 0;          // 쓴 점 수
};

// centers·lines(월드 점)에 평행선 묶음을 맞춘다. 방향은 th0 ± span 에서 찾는다.
// 점이 모자라거나 맞는 점 비율이 min_inlier(0 이하면 기본 0.5)보다 적으면(곡선·가려짐·범위 밖) nullopt
std::optional<LaneFamily> fit_lane_family(
  const std::vector<Point2> & centers, const std::vector<Point2> & lines, double th0, double span,
  double lane_width, double min_inlier = 0.0);

class LaneTracker
{
public:
  explicit LaneTracker(const TrackerConfig & cfg) : cfg_(cfg) {}
  void set_config(const TrackerConfig & cfg) {cfg_ = cfg;}
  // settle: Frenet 축을 정하기 전 (노드가 먼 LL 점까지 준다). 맞춤의 맞는 점 비율 문턱을 0.5 → 0.35 로 낮춘다
  void set_settle(bool on) {settle_ = on;}
  // 차로 번호 고정 (켜져 있는 동안 지금 차로를 바꾸지 않는다). 3차선 시작선 앞 커브에서 일찍 추적할 때,
  // 굽은 노란 선 때문에 옆 차로로 잘못 옮겨 가지 않게 (11-15 19:49: 가운데를 왼쪽으로 봤다)
  void set_lane_lock(bool on) {lane_lock_ = on;}
  // 가운데 차로 중심선을 월드 점 (px, py)·방향 th 로 바로 정하고 추적을 시작한 것으로 한다 (3차선 시작선 가운데·각도).
  // 지금 차로 = start_lane, 불확실도는 측정 한 장 수준 (곧바로 confident)
  void init_center_world(double px, double py, double th);
  // 차선 방향을 th ± span [rad] 안에서만 찾는다 (노드가 Frenet 축을 정한 뒤). reset() 이 푼다.
  // 실차 so_1114_204059·204226 재생: 축을 맞게 정한 뒤에도 가까운 굵은 노란 선(입구 굽은 구간)이 이겨 차선 방향이 +18~+20° 로 다시 잡혔다
  void set_heading_limit(double th, double span) {limit_ = std::make_pair(th, span);}

  // 다음 update 에서 카메라로 다시 시작한다 (지금 차선 = start_lane)
  void reset(int start_lane);
  bool initialized() const {return init_;}

  // points: 이번 프레임에 새로 온 카메라 점 (없으면 오도메트리만). 처음에는 맞춤이 돼야 시작한다.
  // 돌려주는 값: 이번 프레임에 카메라로 보정했는지
  bool update(const Pose2 & pose, const LanePoints & points);

  int current_lane() const {return lane_;}
  double last_residual() const {return residual_;}   // 마지막 측정과 예상의 차이 (x_ref 에서) [m]
  bool confident() const;                             // 차선 방향·옆 거리가 충분히 확실한가 (추적 전이면 false)
  double heading_sigma() const;                       // 차선 방향 불확실도 [rad] (1σ)
  double offset_sigma() const;                        // 옆 거리 불확실도 [m] (1σ)

  // 마지막 평행선 맞춤 (상태 글용): 쓴 DA·LL 점 수, 맞는 점 비율, 성공 여부
  struct FitInfo
  {
    size_t centers = 0, lines = 0;
    double inlier = 0.0;
    bool ok = false;
  };
  const FitInfo & last_fit() const {return fit_info_;}

  // 차선 k 의 중심 직선 (base_link). initialized() 일 때만 의미가 있다
  Line lane_line(int k, const Pose2 & pose) const;

  // 가운데 차선 중심선 (world): 지나는 점 (px, py) 와 방향 th [rad]. 미션 7 Frenet 좌표를 고정하고 섬·도로 경계를 놓는 데 쓴다
  void center_world(double & px, double & py, double & th) const {px = px_; py = py_; th = th_;}

private:
  TrackerConfig cfg_;
  bool init_ = false;
  bool settle_ = false;
  bool lane_lock_ = false;
  std::optional<std::pair<double, double>> limit_;   // 방향 찾는 범위 (가운데, ±폭) [rad]
  int start_lane_ = 1;
  int lane_ = 1;
  double residual_ = 0.0;
  // 가운데 차선 중심선 (월드): 점 (px, py), 방향 th
  double px_ = 0.0, py_ = 0.0, th_ = 0.0;
  double var_th_ = 0.0, var_d_ = 0.0;   // 방향 [rad²]·옆 거리 [m²] 분산
  int outliers_ = 0;                    // 연속으로 크게 어긋난 측정 수 (재초기화 판단)
  FitInfo fit_info_;

  std::optional<Line> measure(const Pose2 & pose, const LanePoints & now);
  Line center_base(const Pose2 & pose) const;
  void update_lane(const Pose2 & pose);
  void set_center_from_base(const Line & l, const Pose2 & pose);
};

// 직선을 왼쪽(+y)으로 수직 거리 d 만큼 옮긴다
Line shift_line(const Line & l, double d);

}  // namespace ar_static_obstacle
