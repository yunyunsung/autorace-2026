#pragma once

#include <algorithm>
#include <cmath>

namespace ar_parking
{

// 경로 진행 거리 s 에 따른 목표 속도 (ROS 없음, 순수 함수).
//
// 직진 회랑은 v_corridor 로 빠르게 가되, 회전 시작(s_turn_start) 전에는 실측으로 보정된
// 회전 속도 v_track 까지 미리 감속한다. 회전 반경·조향 지연은 v_track(0.2 m/s)에서만
// 측정됐으므로 회전 구간은 v_track 을 넘기지 않는다.
//
//   s_slow = s_turn_start − turn_slow_margin
//   v(s) = min(v_corridor, sqrt(v_track² + 2·a_dec·max(0, s_slow − s)))
//     s ≥ s_slow 이면 v_track.
//   남은 거리 (length − s) < final_dist 이면 v_final (기존과 같음).
//
// v_corridor = v_track 이면 어디서나 v_track(또는 끝에서 v_final)이라 기존 동작과 같다.
struct SpeedProfileParams
{
  double v_corridor;        // 회랑 직진 최고 속도 [m/s]
  double v_track;           // 회전·추종 속도 [m/s]
  double v_final;           // 마지막 final_dist 속도 [m/s]
  double final_dist;        // 끝에서 이 거리 동안 v_final [m]
  double a_dec;             // 회전 전 감속 계획 감속도 [m/s²]
  double turn_slow_margin;  // 회전 시작 이만큼 앞에서 이미 v_track [m]
  double s_turn_start;      // 회전 시작점 경로 거리 [m]
  double path_length;       // 전체 경로 길이 [m]
};

inline double speed_at(const SpeedProfileParams & p, double s)
{
  if (p.path_length - s < p.final_dist) {return p.v_final;}
  const double s_slow = p.s_turn_start - p.turn_slow_margin;
  const double head = std::max(0.0, s_slow - s);   // 감속 시작까지 남은 거리
  const double v_decel = std::sqrt(p.v_track * p.v_track + 2.0 * p.a_dec * head);
  return std::min(p.v_corridor, v_decel);
}

}  // namespace ar_parking
