#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "ar_ground_vision/stopline_tracker.hpp"

namespace ar_pedestrian
{

// M3 보행자 정지 (규정: 횡단보도 정지선 기준 앞바퀴 ±5 cm 완전정지, 3초 이상 대기 뒤 15초 안 출발).
// 모드 LANE_MISSION_SPEED: 조향은 차선 노드, 이 노드는 속도 상한(/ar/speed_limit/pedestrian)만 낸다.
struct PedestrianParams
{
  uint8_t mission_id = 3;
  double front_x = 0.20;       // 뒷축 → 앞바퀴 축 [m] (LIMO 축거)
  double stop_offset = 0.02;   // 섰을 때 앞바퀴 축(접지점)이 정지선 가까운 가장자리보다 이만큼 차 쪽 [m].
                               // 판정 기준점(바퀴 앞끝 / 접지점)이 모호해 바퀴 반경의 절반쯤 (둘 다 ±5 cm 안)
  double v_search = 0.20;      // 정지선 후보가 없을 때 상한 [m/s]
  double v_creep = 0.08;       // 정지 직전 기어가는 속도 (정지 명령 시점 속도)
  double a_dec = 0.30;         // 감속 계획 [m/s²]
  double stop_lead = 0.0;      // 지연 보정(tau_v) 뒤에도 남는 밀림 [m] (실차로 맞춘다: 매번 지나치면 늘림)
  double tau_v = 0.14;         // 정지 응답 지연 [s]. 남은 거리에서 v·tau_v 를 빼고 감속·정지 판단.
                               // motion_calib 11/13 정지거리÷속도: 0.1 m/s 0.140, 0.2 m/s 0.131 (7번 0.135±0.009)
  double odom_scale = 1.0;     // 실제 거리 / odom 거리. 11/13 타일 1.015±0.007(7번), 11/10 매트 약 0.99(1번) → 매트에서 재서 넣는다
  double v_go = 1.0;           // 출발 뒤 상한 (차선 속도를 그대로 쓰게 크게)
  double stop_v_eps = 0.01;    // |odom 속도| 가 이 아래면 멈춤 [m/s]
  double stop_hold = 0.3;      // 이만큼 계속 멈춰 있으면 완전정지로 본다 [s]
  double wait_time = 3.5;      // 완전정지 뒤 대기 [s] (규정 3초 이상, 15초 안)
  bool wait_for_go = false;    // true 면 대기 뒤에도 set_go(true) 가 올 때까지 서 있는다 (M1 신호등: 초록불)
  bool pass_on_go = false;     // (wait_for_go 일 때) true 면 출발 허가가 이미 와 있을 때 서지 않고 그대로 지나간다 (11-19 M1: 초록불이면 바로 통과).
                               // 정지선까지 서행(감속 계획)은 평소대로 한다. 정지선 자리에서 허가가 없으면(빨간불) 평소처럼 선다. done 은 정지선 자리에서 보낸다
  double give_up_dist = 3.0;   // 진입 뒤 이만큼 가도 못 서면 포기하고 done [m] (다음 미션을 살린다).
                               // wait_for_go 면 포기 대신 그 자리에 서서 출발 허가를 기다린다
  double pass_margin = 0.10;   // 앞바퀴가 이만큼 넘어간 선은 후보에서 뺀다 [m]
  // 순서표 거리 사전값 (MissionState.s, 앞바퀴 기준). 짝 선을 못 봤을 때만 쓴다. ≤ 0 이면 안 씀
  double stop_line_s = 0.0;
  bool prior_stop = false;     // true 면 정지선을 못 봤을 때 사전값(stop_line_s) 거리에서 선다 (11-18 M1: 대회장에서 인지가 끊김)
  double prior_gate = 0.40;    // 사전값과 이 안이면 짝 없이도 정지선으로 인정 [m]
  ar_ground_vision::TrackerParams tracker;
};

enum class PedPhase
{
  kIdle,       // 내 미션이 아님 (다음 미션이면 정지선 추적만)
  kApproach,   // 정지선을 향해 감속
  kHold,       // 정지 명령, 완전정지 기다림
  kWait,       // 완전정지 뒤 대기
  kGo,         // 출발 (done 보냄)
};

const char * phase_name(PedPhase p);

struct PedOutput
{
  bool active = false;       // 내 미션이고 주행 중: 속도 상한을 낸다
  double speed_limit = 0.0;
  bool done = false;         // 처음 true 일 때 /ar/mission/pedestrian/done
  PedPhase phase = PedPhase::kIdle;
  bool has_target = false;
  bool confirmed = false;    // 짝 선(횡단보도 맞은편 선) 확인 또는 사전값 일치
  double remaining = 0.0;    // 앞바퀴 정지 위치까지 남은 거리 [m]
};

// ROS 없음. 노드가 메시지를 넣고 step() 결과를 낸다. 시각은 모두 odom header 시각 [s].
class PedestrianMission
{
public:
  explicit PedestrianMission(const PedestrianParams & p);

  void on_state(uint8_t mission_id, uint8_t next_mission_id, bool driving, double course_s);
  void on_odom(double t, double x, double y, double v);
  // t_img: 영상(마스크) header 시각. odom 버퍼로 그 시각의 경로 길이를 구해 추적기에 넣는다
  void on_bands(double t_img, const std::vector<ar_ground_vision::Band> & bands);
  // 출발 허가 (wait_for_go 일 때만 씀). 완전정지 + wait_time 뒤 true 여야 출발한다. 출발한 뒤에는 보지 않는다
  void set_go(bool go) {go_ = go;}
  PedOutput step();

  const ar_ground_vision::StopLineTracker & tracker() const {return tracker_;}
  double s_odom() const {return s_;}
  const std::string & last_event() const {return event_;}

private:
  bool s_at(double t, double & s) const;
  double profile(double r) const;
  void reset();

  PedestrianParams p_;
  ar_ground_vision::StopLineTracker tracker_;
  // 미션 상태
  bool mine_ = false, next_mine_ = false, driving_ = false;
  double course_s_ = 0.0;
  double s_state_ = 0.0;   // course_s_ 를 받은 순간의 s_ (그 뒤 간 거리를 더해 쓴다)
  // odom (경로 길이 s: 위치 변화량 누적)
  bool have_odom_ = false;
  double t_ = 0.0, x_ = 0.0, y_ = 0.0, s_ = 0.0, v_ = 0.0;
  double still_since_ = -1.0;
  std::deque<std::pair<double, double>> hist_;   // (t, s) 최근 몇 초
  // 진행
  PedPhase phase_ = PedPhase::kIdle;
  double s_enter_ = 0.0, t_wait0_ = 0.0;
  double hold_pos_ = 0.0;   // 정지 명령을 낸 정지선 위치
  bool done_ = false;
  bool go_ = false;
  std::string event_;
};

}  // namespace ar_pedestrian
