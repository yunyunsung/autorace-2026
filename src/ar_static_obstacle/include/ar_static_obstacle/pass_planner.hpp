// 미션 7 회피 경로: 장애물 줄마다 "옆 통과점" 을 잡고 5차 다항으로 잇는다. ROS 를 모른다.
//
// 좌표 (Frenet, 미션이 켜질 때 고정): 원점 = 그때 차(뒷바퀴 축) 위치, s = 그때 차선 방향, d = 왼쪽 +.
//   직선 구간이라 s 축은 직선이다. 이후 카메라 보정은 차선 중심선(center, s-d 직선)에만 들어가고
//   확정한 경로·장애물 상자는 움직이지 않는다 (odom 원점 기준 내적이면 보정할 때마다 경로가 앞뒤로 밀린다).
//
// 1. 상자 (observe): 라이다 덩어리(s-d 범위)를 상자로 기억한다. 겹치거나 merge_dist 안이면 합집합으로 키우기만 하고,
//    안 보여도 미션 동안 지우지 않는다 (정지 장애물). 두 스캔 넘게 보여야 확정 (튀는 점 하나가 길을 막지 않게).
//    계획에 쓸 때는 최소 LIMO 크기(0.32 × 0.22)로 늘린다 (처음엔 앞면 일부만 보여 작게 잡힌다).
//    섬: 가운데 차선 s ≥ island_s 를 가상 상자로 넣는다 → 갈림길 쪽 차선 선택이 같은 충돌 검사로 된다.
// 2. 줄: s 범위가 겹치는 상자끼리 (가까운 4줄). 보는 범위는 차에서 거리가 아니라 3차선 구간 끝(섬 시작 + 0.3)까지. 줄마다 빈 횡구간 = 도로(3차선 바깥 경계) − (상자 ± (반폭 + hard_margin)).
//    11-19: 빈 횡구간은 차 폭이 들어가면 있는 것으로 본다 (hard_margin 을 둘 수 있으면 그만큼 뺀다). 여유는 비용이 본다.
//    통과점 d = 들어오는 d 를 [장애물 옆면 + 반폭 + soft_margin] 구간으로 자른 값 (필요한 만큼만 옮긴다),
//    그 구간이 비면(좁은 틈) 빈 구간 가운데. 유지 구간은 두 가지: 줄 옆 전체(앞으로 0.15m 더: 옆 이동을 일찍 끝낸다) /
//    줄 가운데 한 점 (11-19: 줄 옆을 비스듬히 지난다. 줄 간격 0.35~0.6 m 에서 줄 사이만으로는 옆으로 옮길 자리가 없다).
//    그 앞뒤에서 비스듬히 지나도 되는지는 차체 사각형 충돌 검사가 본다.
// 3. 경로: 줄마다 빈 구간 하나씩(× 유지 구간 2가지) 고른 조합. 시작 상태 = 직전 경로 위 지금 s 의 (d, d′, d″)
//    (차의 실제 자세에서 새로 뽑거나 d″=0 으로 두면 꺾는 도중 조향이 튄다). 통과점 사이는 s 에 대한 5차 다항
//    (끝에서 d′ = d″ = 0). 길이는 곡률이 0.6·kappa_max 안에 드는 가장 짧은 길이 (시작 d′·d″ 포함해 계산)로 잡고,
//    자리가 남으면 늦게 시작한다. 자리가 모자라면 kappa_max 로 되는 길이와 줄 앞에서 끝내는 급한 길이를 둘 다 본다.
//    옆 이동 도중이면 직전 경로의 그 이동 조각을 그대로 잇는다 (남은 거리로 새로 뽑으면 곡률이 튄다).
//    11-19: 통과점이 한 점이면 그 점까지 곧게(기울기 일정, 최대 45°) 가는 선택지도 본다 (꺾이는 점은 추종기 전방주시가 둥글린다).
// 4. 비용 (탈락 없음, 11-13 지시: 정지하지 않는다): 1000·(실제로 겹치는 길이·도로 밖 길이 + Σ 상자마다 hard_margin 안으로 들어온 깊이)
//    + 100·줄 옆 옆 이동 초과 + 20·kappa_max 초과 곡률 적분 + 500·못 내는 곡률 길이 + 10·Σ 상자마다 (soft_margin − 최소 옆 거리)⁺ + Σ|Δd|.
//    넓으면 멀리, 좁으면 한가운데로(여유가 가장 많이 남는 쪽), 막히면 가장 덜 닿게.
//    (11-19 전에는 hard_margin 을 '겹침' 으로 딱 잘라 셌다: 0.30 m 틈은 양쪽 다 닿는 경로가 돼 좌우를 오가다 박았다)
// 5. 잠금 (11-18): 줄마다 처음 고른 쪽(빈 구간)을 그 줄을 다 지날 때까지 유지한다. 뒤 줄도 같다.
//    바꾸는 경우: 잠근 쪽이 실제로 닿는데 잠금 없이 고르면 깨끗한 길이 있을 때, 갈림길 방향이 정해졌을 때의 먼 줄,
//    11-19: 먼 줄(앞범퍼에서 lock_keep_dist 밖)을 다시 고르면 닿는 길이 한 칸(50) 넘게 싸질 때. 가까운 줄은 여유가 조금 모자라도 유지.
//    (대회장 bag arall_1118_134729·134843: 잠금이 첫 줄에만 걸려, 둘째 줄이던 가운데 장애물의 좌우가 비용 1~3 % 차이로
//     4~5 번 뒤집히다 앞범퍼가 닿을 때 마지막으로 바뀌어 정면으로 박았다. 안 뒤집힌 세 주행은 통과)
//    줄 사이 구간은 앞뒤 통과점에만 달려 있어 줄 단위로 가장 싼 이어짐만 남긴다 (후보가 많아도 빠르다).
#pragma once

#include <string>
#include <vector>

#include "ar_static_obstacle/obstacle_lanes.hpp"

namespace ar_static_obstacle
{

// 고정 Frenet 좌표 (직선 s 축)
struct Frenet
{
  double ox = 0.0, oy = 0.0, th = 0.0;   // 원점 (world) 과 s 방향 [rad]
  Point2 to_sd(const Point2 & world) const;
  Point2 to_world(const Point2 & sd) const;
};

struct PlannerConfig
{
  double lane_width;     // [m]
  int lane_count;        // 3
  double half_width;     // 차 반폭 [m] (ego_half_width)
  double body_front;     // 뒷바퀴 축 → 앞범퍼 [m] (bumper_x)
  double body_rear;      // 뒷바퀴 축 → 뒤끝 [m]
  double hard_margin;    // 꼭 지킬 옆 여유 [m] (충돌 검사)
  double soft_margin;    // 가능하면 둘 옆 여유 [m] (통과점·비용)
  double kappa_max;      // 경로 곡률 상한 [1/m] (실측 최소 회전반경의 85%)
  double island_s;       // 섬(가운데 차선 가상 장애물) 시작 s [m]. 0 이하면 섬 없음
  double merge_dist;     // 상자 합치는 거리 [m] (cluster_dist)
  double horizon;        // 섬이 없을 때만: 지금 s 에서 이만큼 앞까지 계획 [m]. 섬이 있으면 3차선 구간 끝(섬 시작 + 0.3)까지
  // 3차선 입구 (도면): 시작선 위는 가운데 차로 폭뿐이고 도로 양 끝 선이 45° 로 벌어져 3차로가 된다.
  // entry_s = 시작선의 계획 s [m] (0 이하면 끔: 처음부터 3차로). 시작선부터 taper_s0 까지 도로 반폭 entry_half,
  // taper_s0 ~ taper_s1 에서 3차로 반폭(lane_count·lane_width/2)까지 늘어난다
  double entry_s = -1.0;
  double entry_half = 0.28;
  double taper_s0 = 0.07, taper_s1 = 0.57;
  // 도로 끝(바깥 선·입구 선 중심)에서 차체를 이만큼 더 띄운다 [m] (11-16: 선 중심까지 허용하니 추종 오차로 선을 밟았다)
  double edge_clearance = 0.0;
  // 3차선 입구(시작선 ~ taper_s1)에서만 더 띄운다 [m] (11-16: 섬 옆은 0.09 로 됐는데 입구는 여전히 살짝 나갔다)
  double entry_clearance = 0.0;
  // 섬 상자를 양옆으로 이만큼 넓힌다 [m] (섬 선과 차체 사이 = hard_margin + 이 값)
  double island_clearance = 0.0;
  // 섬 들어가는 끝의 뾰족한 길이 [m] (도면 45°, 약 0.23 m)와 그 부분을 나눌 계단 수. 0 이면 직사각형
  double island_tip_len = 0.0;
  int island_tip_steps = 4;
  // ── 11-18 (bag arall_1117_171548 실제 LIMO 분석) ──
  // 상자 최소 크기: 라이다는 멀리서 앞면만 본다 (같은 LIMO 가 길이 0.04~0.12 → 옆을 지날 때 0.27~0.45 m).
  //   길이: 보인 길이가 obstacle_len_seen 보다 짧으면(앞면만 보임) obstacle_min_len 까지 늘린다. 그보다 길게 보였으면 그대로.
  //   폭: obstacle_min_wid 보다 좁으면 가운데 기준으로 늘린다 (0 이면 보인 그대로: 옆 여유는 차 반폭·hard_margin 이 본다)
  double obstacle_min_len = 0.32;
  double obstacle_len_seen = 1e9;    // 기본: 항상 최소 길이까지 (예전 동작)
  double obstacle_min_wid = 0.22;
  // 갈림길 방향이 정해졌으면 그쪽 차로 중심에서 먼 만큼 비용 [1/m] (경로 길이 적분). 0 이면 끔.
  //   섬 위치만 바로잡으면 중간 장애물을 반대쪽으로 피했다가 섬 앞에서 차로 두 개를 한 번에 건넜다 (폐루프 시뮬)
  double fork_lane_weight = 0.0;
  // 섬(가상 상자)이 든 줄은 가까운 줄 수 제한(4)을 넘어도 항상 계획에 넣는다
  bool island_always = false;
};

// 장애물 상자 (s-d)
struct Box
{
  double s0, s1, d0, d1;
  int seen = 1;          // 보인 스캔 수
  int last_scan = 0;     // 마지막으로 보인 스캔 번호
  bool virt = false;     // 섬 (가상)
  bool confirmed() const {return virt || seen >= 2;}
};

// s 에 대한 5차 다항 조각. u = s − s0 ∈ [0, s1 − s0]
struct Piece
{
  double s0, s1;
  double c[6];
};

struct DState
{
  double d, d1, d2;   // d, d′ = dd/ds, d″
};

// 조각 이어 붙인 경로. 범위 밖은 끝 조각 값을 그대로 (끝 뒤는 d 유지)
struct SdPath
{
  std::vector<Piece> pieces;
  DState eval(double s) const;
  bool empty() const {return pieces.empty();}
};

// (d0, d0′, d0″) → (d1, 0, 0) 을 길이 L 로 잇는 5차 다항 조각
Piece quintic(double s0, double L, const DState & a, double d1);
Piece hold(double s0, double s1, double d);

struct PassPoint
{
  double s0, s1, d;   // 이 s 범위(뒷바퀴 축)에서 d 유지
};

struct PlanResult
{
  bool ok = false;
  SdPath path;
  std::vector<PassPoint> pass;   // 고른 통과점
  std::vector<Point2> samples;   // 경로 점 (s, d), 5cm 간격, 지금 s 부터
  double cost = 0.0;
  double hit_cost = 0.0;         // 그중 실제로 닿는 몫 (상자·도로 밖·옆 이동 초과). 급한 곡률 비용은 뺀 값
  int candidates = 0, feasible = 0;
  bool locked = false;           // 첫 줄이 전에 고른 쪽으로 잠겨 있다
  std::string why;               // 탈락·잠금 근거 (로그용)
};

class PassPlanner
{
public:
  explicit PassPlanner(const PlannerConfig & cfg) : cfg_(cfg) {}
  void set_config(const PlannerConfig & cfg) {cfg_ = cfg;}
  const PlannerConfig & config() const {return cfg_;}

  // 미션 시작: 상자·직전 경로·잠금을 지운다
  void reset();
  // 모든 줄의 잠금을 푼다 (차선 방향이 아직 불확실할 때 노드가 매번 부른다: 틀린 차선 기준으로 고른 쪽에 묶이지 않게)
  void release_lock() {locks_.clear();}
  // 갈림길 방향: +1 왼쪽 길, -1 오른쪽 길, 0 모름. 정해지면 섬 상자를 반대쪽 차선까지 넓혀(폭 2배) 그 쪽 차선만 남긴다
  // (좌회전이면 가운데+오른쪽 차선을 막아 왼쪽 차선으로). reset 하면 0
  // 갈림길 방향. 바뀌면 고정한 장애물 피하기 방향을 푼다 (11-16 21:53: 방향이 늦게 정해졌을 때 섬 앞 장애물을 이미 왼쪽으로
  //   고정해 둔 채라, 오른쪽 길인데 왼쪽으로 피한 뒤 섬 오른쪽까지 차로를 가로질렀다 → 새 방향 기준으로 다시 고른다)
  //   11-18: 가까운 줄(앞범퍼에서 lock_keep_dist 안)은 풀지 않는다. 134843 은 가운데 장애물 바로 앞에서 방향이 정해져
  //   잠금이 풀렸고, 피할 거리 없이 반대쪽으로 다시 골랐다
  void set_fork(int dir);
  int fork() const {return fork_dir_;}
  // 이번 스캔의 덩어리 (Obstacle 의 x = s, y = d). 상자를 키우거나 새로 만든다
  void observe(const std::vector<Obstacle> & clusters_sd);
  // s_car, d_car, yaw_rel: 지금 차(뒷바퀴 축)의 s, d, 차선 방향에 대한 요 [rad].
  // center: 가운데 차선 중심선 (s-d 직선, y = slope·s + offset)
  PlanResult plan(double s_car, double d_car, double yaw_rel, const Line & center);

  const std::vector<Box> & boxes() const {return boxes_;}
  // 분석용 출력 (주행 계산과 무관). viz_on_ 이면 plan 이 이번에 견준 후보를 viz_cand_ (JSON) 에 적는다. 노드가 듣는 쪽이 있을 때만 켠다
  bool viz_on_ = false;
  std::string viz_cand_;
  // 볼 s 끝: 섬이 있으면 3차선 구간 끝 (차에서 거리로 자르지 않는다), 없으면 차 앞 horizon. 노드가 라이다 점도 여기까지만 쓴다
  double s_limit(double s_car) const;
  // s 에서 도로 반폭 [m] (가운데 차로 중심에서 도로 끝까지). 입구에서 도면대로 넓어진다
  double half_road(double s) const;

private:
  double s_now_ = 0.0;   // 이번 계획의 차 s
  struct Row
  {
    double s0, s1;            // 상자 s 범위 (최소 길이 적용)
    std::vector<Box> boxes;
  };
  struct Gap
  {
    double lo, hi;            // 차 중심 d 가 들어갈 수 있는 범위 (hard 기준)
    double lo_soft, hi_soft;  // soft 여유 범위 (lo_soft > hi_soft 면 좁은 틈)
  };
  struct Lock
  {
    double s0 = 0.0, s1 = 0.0, d = 0.0;   // 줄의 s 범위, 고른 통과점 d
  };
  // 이 거리 안의 줄은 갈림길 방향이 정해져도 고른 쪽을 유지 [m]: 차로 반 폭을 kappa_max 로 옮기는 데 드는 길이
  double lock_keep_dist() const;

  PlannerConfig cfg_;
  int fork_dir_ = 0;
  std::vector<Box> boxes_;
  int scan_ = 0;
  SdPath prev_;
  std::vector<Lock> locks_;   // 줄마다 고른 쪽

  std::vector<Row> rows(double s_car, const Line & center) const;
  std::vector<Gap> gaps(const Row & row, const Line & center) const;
  bool collides(double s, double d, double heading, const std::vector<Box> & bx, const Line & center) const;
};

// 차체 사각형(뒷바퀴 축 (s, d), 방향 heading)과 상자의 최소 옆 거리 [m] (s 가 겹치지 않으면 큰 값)
double lateral_clearance(double s, double d, double heading, const Box & b, const PlannerConfig & cfg);

}  // namespace ar_static_obstacle
