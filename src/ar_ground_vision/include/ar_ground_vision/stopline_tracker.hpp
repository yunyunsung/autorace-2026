#pragma once

#include <vector>

#include "ar_ground_vision/bev_mask.hpp"

namespace ar_ground_vision
{

// 횡단보도 정지선 추적 (M3·M1 공용, ROS 없음).
//
// 흰 가로선 마스크(sl)는 정지선과 횡단보도 맞은편 선을 둘 다 칠하고, 줄무늬는 칠하지 않는다
// (11/09 한 바퀴 bag, v2·v3 같음). 그래서 '바로 뒤 줄무늬' 대신 '0.45~0.70 m 뒤에 짝 선이 있는 선'을 정지선으로 본다.
//   M3: 정지선 → 0.57 횡단보도 → 맞은편 선.  M1: 시작선 → 0.88 → 정지선 → 0.51 → 맞은편 선 → 1.84 → 주차 구간선.
// 한 영상에 두 선이 같이 잡히는 일은 드물어서(정지선이 가까울 때 먼 선은 1.2 m 밖), 선마다 odom 경로 길이 위의
// 위치(pos = 영상 시각의 경로 길이 + 뒷축→선 거리)로 묶고, 묶음끼리 짝을 본다. 맞은편 선은 정지선이 화면 아래로
// 사라질 즈음(앞바퀴가 정지선 약 0.35 m 앞) 1.1 m 안에 들어와 짝이 확인된다.
//
// 위치는 가까운 측정(x ≤ pos_x_max)이 있으면 그것만으로 낸다. 11/09 bag(1.1 m/s)에서 1.0~1.1 m 측정이 몇 프레임
// 연속 −0.12 m 치우쳐 따로 묶이고, 그 묶음이 맞은편 선과 짝이 돼 정지선으로 뽑혔다 (12 cm 일찍 섬).
// 그래서 묶는 간격을 넓히고(assoc_gate), 위치가 바뀌어 가까워진 묶음은 합친다. 먼 측정은 선이 있다는 것·짝 확인에만 쓴다.
struct TrackerParams
{
  double meas_x_max = 1.10;   // 이보다 먼 띠는 안 씀 (선이 있다는 것·짝 확인용 상한) [m]
  double pos_x_max = 0.85;    // 위치는 이 안 측정이 있으면 그것만으로 (0.6~0.85 m 측정끼리 ±1 cm, bag) [m]
  double assoc_gate = 0.15;   // 같은 선으로 묶는·합치는 위치 차 [m] (먼 측정 치우침 −0.12 까지 흡수, 짝 간격 0.45 보다 충분히 작게)
  int min_hits = 3;           // 후보가 되려면 이만큼 본 선
  double pair_gap_min = 0.45; // 짝 선 간격 [m] (정지선 가까운 가장자리 → 맞은편 선 가까운 가장자리)
  double pair_gap_max = 0.70;
  int partner_min_hits = 2;
  double forget_behind = 1.0; // 뒷축보다 이만큼 뒤로 간 선은 지운다 [m]
};

struct LineCluster
{
  double pos = 0.0;    // odom 경로 길이 위 선 위치 (가까운 가장자리) [m]. 가까운 측정이 있으면 그것들의 가중 평균
  int hits = 0;
  int near_hits = 0;   // x ≤ pos_x_max 측정 수
  // 가중 합 (가중치 1/x²: 가까울수록 크다)
  double w_all = 0.0, sum_all = 0.0, w_near = 0.0, sum_near = 0.0;
};

struct StopTarget
{
  bool has = false;
  bool confirmed = false;  // 짝 선이 있음 = 횡단보도 정지선
  double pos = 0.0;
  int hits = 0;
};

class StopLineTracker
{
public:
  explicit StopLineTracker(const TrackerParams & p);
  void reset() {clusters_.clear();}
  // s_img: 영상 시각의 odom 경로 길이 [m]. bands: 그 영상의 띠 (BevMask::find_bands)
  void add(double s_img, const std::vector<Band> & bands);
  // pos >= s_min 인 선 중 가장 가까운 후보 (min_hits 이상). 짝이 있으면 confirmed
  StopTarget target(double s_min) const;
  const std::vector<LineCluster> & clusters() const {return clusters_;}
  const TrackerParams & params() const {return p_;}

private:
  bool has_partner(const LineCluster & c) const;
  static void merge_into(LineCluster & a, const LineCluster & b);   // b 의 측정을 a 에 더하고 위치 다시 계산

  TrackerParams p_;
  std::vector<LineCluster> clusters_;   // pos 오름차순
};

}  // namespace ar_ground_vision
