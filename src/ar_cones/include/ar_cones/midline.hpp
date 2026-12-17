// 라바콘 협로 중심선: 라이다 점(base_link) → 좌우 콘 줄 사이 가운데를 이은 경로. ROS 를 모른다.
// 콘을 찾지 않는다 (콘 크기·배치를 몰라도 된다). base_link: 원점 = 뒷바퀴 축 중앙 바닥, x 전방, y 왼쪽.
//
// 1) 점 거르기: 노란 상자(x ≤ x_max, −y_right ≤ y ≤ y_left) 안의 점만 쓴다. 차체 안의 점(차를 든 손·발)은 버린다.
//    그다음 클러스터링: 서로 cluster_tol 안인 점을 한 덩어리로 묶고, 점이 cluster_min 개 이상인 덩어리만 장애물로 쓴다.
//    (cones_1110_190303 bag: 콘은 3~12개 이상, 폭 5~12cm. 튀는 점은 1~2개) 나머지는 noise 로 버린다.
//    묶기는 상자보다 15cm 넓게 한 뒤 상자로 자른다 (상자 끝에 걸친 콘이 점 1~2개로 잘려 노이즈로 버려지지 않게).
// 2) 중심선: 차 앞을 10cm 간격 띠로 자른다 (띠마다 앞뒤 ±20cm 의 점을 본다).
//    직전 중심 c 보다 왼쪽에서 가장 가까운 점 L, 오른쪽에서 가장 가까운 점 R →
//      둘 다 있으면 가운데 (L+R)/2, 폭 = L−R 을 기억
//      한쪽만 있으면 그 점에서 기억한 폭의 절반만큼 안쪽
//      없으면 그 띠는 건너뜀
//    c 는 띠마다 10cm 까지만 옮긴다 (45°). 첫 c 는 차 위치(0).
//    폭이 30cm(차 폭 + 여유)보다 좁은 띠는 건너뛴다. 벽·가로막힘으로 보고 서는 판정은 없다 (협로에 벽이 없다).
// 3) 경로 = [원점, 띠 중심들]. 중심이 하나도 없으면 빈 경로 (점이 차 옆·뒤에만 있는 출구 포함).
#pragma once

#include <vector>

namespace ar_cones
{

struct Pt
{
  double x = 0.0, y = 0.0;
};

// 현장에서 만지는 값은 노란 상자뿐이다
struct MidlineConfig
{
  double x_max = 1.20;     // 앞으로 [m] (뒷바퀴 축 기준, 라이다는 0.2 앞)
  double y_left = 0.50;    // 왼쪽으로 [m]
  double y_right = 0.50;   // 오른쪽으로 [m]
  double cluster_tol = 0.06;   // 같은 덩어리로 묶는 점 간격 [m] (bag: 이웃 점 간격 90% 가 2cm 안)
  int cluster_min = 2;         // 장애물로 볼 최소 점 수 (1 이면 클러스터링 끔). 3 은 실차에서 콘을 놓쳐 부딪힘
  double cluster_near_x = 0.40;   // 이 x [m] 안(차 옆·바로 앞)의 덩어리는 점 수와 관계없이 장애물

  // ── 게이트(콘쌍 중점) 경로: 띠 방식 대신 FSD 식 "마주보는 콘쌍의 중점"을 잇는다 ──
  bool use_gate = true;           // true: 콘쌍 중점(gate) 경로, false: 예전 띠 방식
  double gate_min_w = 0.30;       // 콘쌍으로 인정할 최소 폭 [m] (차 폭 0.22 + 여유)
  double gate_max_w = 0.80;       // 최대 폭 [m] (이보다 벌어지면 다른 줄 콘쌍)
  double gate_smooth = 0.5;       // 시간적 평활화 0~1 (0 없음, 1 직전 경로 고정). 프레임 간 흔들림을 줄인다
  double spline_step = 0.05;      // 공간 스무딩 리샘플 간격 [m] (0 이면 끔). 꺾인 경로를 Catmull-Rom 곡선으로
  bool pair_rows = true;          // 콘 줄을 먼저 정하고 같은 줄 콘끼리는 쌍으로 묶지 않는다: 차 가까운 왼쪽·오른쪽 콘에서 시작해
                                  // 0.6m 안, 진행 방향이 50° 넘게 꺾이지 않는 콘을 번갈아 잇는다 (심한 곡선에서 바깥 줄이
                                  // 차 앞을 가로질러도 같은 줄 이웃 콘 사이에 게이트가 생기지 않게). false 면 예전 규칙

  // ── 경로 펴기: 중심선 대신 협로 안에서 덜 꺾이는 경로 (속도를 줄이지 않고 굽은 협로를 지나가려고) ──
  // 비용 = Σ(중심선에서 벗어남)² + straighten·Σ(곡률)², 제약 = 콘 점에서 kBodyHalfWidth + straighten_margin 이상,
  // 중심선에서 straighten_max_dev 이내. 콘 크기·협로 폭을 몰라도 된다 (콘 점까지 거리로 본다)
  double straighten = 0.0;          // 곡률 무게 [m²] (0 이면 끔). 클수록 더 편다
  double straighten_margin = 0.05;  // 차 옆면 ~ 콘 점 여유 [m]
  double straighten_max_dev = 0.20; // 중심선에서 최대로 벗어나는 거리 [m]

  // ── 붙은 콘 나누기·짧은 경로 늘이기 ──
  double piece_max_y = 0.50;      // 붙은 콘 덩어리를 나눈 조각은 차 옆 이 거리 [m] 안의 것만 콘으로 쓴다 (밖은 장애물로만)
  double extend_max_deg = 45.0;   // 짧은 경로를 늘일 방향 한계 [deg] (차 정면 기준)
  double extend_max_len = 0.60;   // 짧은 경로를 늘이는 길이 한계 [m]
  double cone_max_len = 0.15;     // 이보다 긴(점 범위 대각선) 덩어리는 붙은 콘으로 보고 나눈다 [m]

  // ── 콘 줄 ──
  double seed_max = 0.80;         // 줄 시작 콘은 차에서 이 거리 안 [m] (멀면 좌우가 애매). pair_rows
  double row_link = 0.70;         // 한 줄만 보일 때 한 줄로 이을 콘 간격 한계 [m] (콘 간격 0.25~0.5 + 여유)
  double half_init = 0.275;       // 폭을 아직 못 쟀을 때 한 줄만 보이면 줄에서 띄울 반 폭 [m] (규정 차로 폭 0.55 / 2. 다른 노드는 실측 0.52 를 쓴다, #28)
};

struct Cluster
{
  Pt c;          // 중심 (점 평균)
  int n = 0;     // 점 수
};

struct Midline
{
  std::vector<Pt> points;   // 장애물로 쓴 점 (상자 안 + cluster_min 이상 덩어리)
  std::vector<Pt> noise;    // 상자 안이지만 작은 덩어리라 버린 점
  std::vector<Cluster> clusters;   // 장애물 덩어리
  std::vector<Pt> gates;    // 콘쌍 중점(게이트). use_gate 일 때 경로의 근거, 그림용
  std::vector<Pt> path;     // [원점, 띠 중심...], 점이 없으면 비어 있음
  double width = 0.0;       // 잰 협로 폭 [m] (0 = 못 잼). 게이트 방식: 이번 스캔 콘쌍 평균 폭, 띠 방식: 마지막 띠 폭
};

// 차체 (LIMO 0.32×0.22, 뒷바퀴 축 기준) [m]. 그림·시험에서도 쓴다
constexpr double kBodyFront = 0.26;
constexpr double kBodyRear = 0.06;
constexpr double kBodyHalfWidth = 0.11;

// margin: 상자를 사방으로 이만큼 넓힌다 (클러스터링용). 차체 안 점은 항상 버린다
std::vector<Pt> filter_points(const std::vector<Pt> & raw, const MidlineConfig & cfg, double margin = 0.0);
// pts 를 덩어리로 묶어 cluster_min 이상은 keep·clusters 에, 나머지는 noise 에 넣는다
void cluster_points(
  const std::vector<Pt> & pts, const MidlineConfig & cfg, std::vector<Pt> & keep, std::vector<Pt> & noise,
  std::vector<Cluster> & clusters);
Midline plan_midline(const std::vector<Pt> & raw, const MidlineConfig & cfg);

// 경로 펴기 (straighten > 0 일 때만, 아니면 그대로). obstacles: 장애물 점 (base_link)
std::vector<Pt> straighten_path(const std::vector<Pt> & path, const std::vector<Pt> & obstacles,
  const MidlineConfig & cfg);

// 게이트 방식 플래너 (use_gate). prev_path: 직전 경로(시간적 평활화용, 비우면 평활화 없음).
// 클러스터 중심들에서 "마주보는 콘쌍"의 중점을 뽑아 경로로 잇는다. 콘쌍이 없고 한 줄만 보이면 줄 방향에 수직으로
// 차가 있는 쪽으로 반 폭 (width_hint: 최근에 잰 협로 폭 [m], 0 이면 게이트 폭 범위 가운데).
Midline plan_midline(const std::vector<Pt> & raw, const MidlineConfig & cfg,
  const std::vector<Pt> & prev_path, double width_hint = 0.0);

}  // namespace ar_cones
