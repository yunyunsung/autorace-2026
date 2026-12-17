#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <utility>

#include <vector>

#include "ar_motion_calib/segment_odom.hpp"
#include "ar_parking/cell_occupancy.hpp"
#include "ar_parking/goal_shift.hpp"
#include "ar_parking/ground_vision.hpp"
#include "ar_parking/map_matcher.hpp"
#include "ar_parking/parking_map.hpp"
#include "ar_parking/reference_path.hpp"
#include "ar_parking/speed_profile.hpp"

namespace ar_parking
{

struct ParkingConfig
{
  ParkingMapConfig map;
  MatchParams match;
  uint8_t mission_id = 4;     // 규정집 미션 번호 (주차)
  // 차 (ar_motion_calib 측정값으로 고칠 것)
  double l_eff = 0.247;       // 유효 축거: 조향 = atan(l_eff · 곡률). parking.yaml 과 같은 실측값 (motion_calib 11-10)
  double steer_max = 0.50;    // [rad]
  double front = 0.26, rear = 0.06, half_width = 0.11;
  // 경로·속도
  double radius_plan = 0.46;  // 계획 회전반경. 최소 반경(≈0.37)보다 크게 잡아 더 꺾을 여유를 남김
  double lane_offset = 0.06;  // 우회전 전에 회랑 중앙보다 왼쪽(북쪽)으로 붙는 거리 [m]
  double shift_len = 0.50;    // 시작선 뒤 이 거리 동안 부드럽게 붙음 [m]
  double goal_dx = 0.0;       // 경로 목표(칸 중심) x 이동 [m]. 음수면 일찍 꺾는다 (회전 시작·칸 안 직진이 같이 당겨짐)
  double min_shift_len = 0.15;  // 열 결정이 늦어 shift_len 만큼 붙을 거리가 없을 때, 남은 거리가 이 이상이면 짧게라도 붙는다 [m]
  double v_approach = 0.20;   // 시작선을 찾는 동안
  double v_track = 0.20;      // 경로 추종 (회전 — 실측 보정값)
  double v_corridor = 0.20;   // 위치 확정 뒤 회전 전 직진 (기본은 v_track 과 같아 기존과 동일)
  double a_dec = 0.4;         // 회전 전 감속 계획 감속도 [m/s²]
  double turn_slow_margin = 0.15;  // 회전 시작 이만큼 앞에서 이미 v_track [m] (tau_v 0.3 s 지연에도 보수적)
  double v_final = 0.10;      // 끝 final_dist 동안
  double final_dist = 0.12;
  double stop_lead = 0.01;    // 정지거리만큼 일찍 정지 명령 [m]
  // 경로 추종 (곡률 = 경로 곡률 − k_lat·옆오차 − k_head·방향오차)
  double k_lat = 36.0;        // [1/m²]
  double k_head = 12.0;       // [1/m]
  double latency = 0.20;      // 조향 지연 보상: 이만큼 앞의 자세로 계산 [s]
  double heading_hold_gain = 4.0;   // 시작선 찾기 전 방향 유지 [1/m]
  // 영상 보정
  bool use_map_match = true;
  double vision_gain = 0.5;   // 정합 보정을 이 비율만 반영
  double max_step_xy = 0.03;  // 한 번에 고치는 위치 상한 [m]
  double max_step_yaw = 0.035;  // 한 번에 고치는 방향 상한 [rad]
  // 초기화 뒤 영상 보정 총량 상한: 시작선 초기화 뒤 odom 오차는 수 cm 라 이보다 큰 보정은 잘못 맞춘 것
  // (도면 선 근처의 가짜 흰 점이 1·2행 사이 선으로 맞으면 24 cm 까지 끌려감, 시뮬레이션)
  double vision_budget_xy = 0.10;   // [m]
  double vision_budget_yaw = 0.10;  // [rad] (약 6°)
  // ── 방향별 정보량 게이팅 (작업 18): 그 축의 정보량(MapMatcher info)이 낮으면 보정 step 을 줄인다.
  // info ≥ full 이면 그대로(가중 1), ≤ zero 이면 0, 사이는 선형. 회랑 후반처럼 가로선만 보여 x 정보량이
  // 바닥(info_x 5~17)인데 가장자리 몇 점이 x 를 서쪽으로 미는 과보정을 막는다 (분석 corridor_x_1112).
  // x 만 기본 켜고(40/15), y·yaw 는 문턱 0 으로 꺼 둔다(정보량이 대개 충분해 불필요; 필요하면 켤 수 있게 일반화).
  double vision_info_full_x = 40.0;   // info_x 이 이상이면 x 보정 가중 1
  double vision_info_zero_x = 15.0;   // info_x 이 이하이면 x 보정 가중 0 (사이 선형)
  double vision_info_full_y = 0.0;    // y 게이팅 기본 꺼짐 (full=zero=0 → 항상 가중 1)
  double vision_info_zero_y = 0.0;
  double vision_info_full_yaw = 0.0;  // yaw 게이팅 기본 꺼짐
  double vision_info_zero_yaw = 0.0;
  // 다시 초기화: 회전 전(x < reanchor_x_max)에 도면 시작선과 reanchor_tol 넘게 다른 곳에서 가로선이 보이면
  // 그 선을 시작선으로 다시 잡음 (너무 일찍 활성화돼 안쪽 횡단보도 뒷선(1.87 m 앞)을 먼저 잡은 경우)
  double reanchor_tol = 0.30;
  double reanchor_x_max = 0.30;
  // 재초기화 안정화: 색 무관 테이프 검출은 시작선을 멀리서도 또렷이 보므로, 한 프레임에 바로 재초기화하면
  // odom 드리프트 중 반복 발동해 진행이 묶인다. 연속 프레임의 도면 위치가 서로 가까울 때만 재초기화한다.
  // 연속 판정(reanchor·near·fallback) 후보를 이 시간 [s] 만큼만 모은다. consec 프레임이 창 안에 들어와야 하므로
  // 처리율이 (consec − 1) / consec_window 이상이어야 확정된다 (consec 3 → 1.33 Hz, 저녁 bag 2.5 Hz 에 여유).
  double consec_window = 1.5;
  int reanchor_consec = 3;          // 연속 이만큼 프레임이 일치해야 재초기화
  double reanchor_agree = 0.03;     // odom 으로 옮긴 선 위치가 서로 이 안이면 일치 [m]
  bool reanchor_before_start = true;  // est.x < 0 (시작선 지나기 전)에서만 재초기화
  double anchor_x_max = 0.95; // 시작선이 이보다 가까울 때만 초기화 (먼 거리는 BEV 거리 오차가 큼, 11/9 bag)
  // 가까운 거리에서 시작선 다시 확정 (작업 16: 남은 pitch 오차 영향 줄이기). 처음 확정은 멀리서 되므로,
  // 선이 near 창 안으로 오면 그 안에서 연속 일치하는 프레임마다 다시 확정한다(시야에서 사라지기 직전 값이 최종).
  // 못 하면 먼 확정을 유지. 연속·일치 조건은 낮은 처리율(2.5 Hz)·저속 접근에서도 성립하게 낮춘다.
  double anchor_near_max = 0.72;  // 시작선 line_x_near 가 이 안이면 near 재확정 후보 [m]
  double anchor_near_min = 0.55;  // 이보다 가까우면(영상 아래끝 한계 ~0.58) 검출 불안정 → 제외 [m]
  int anchor_near_consec = 2;     // near 재확정: 연속 이만큼 프레임 일치
  double anchor_near_agree = 0.04;  // near 후보 x 가 (odom 전진 보정 뒤) 서로 이 안이면 일치 [m]
  // 시작선을 못 봤을 때 칸 선으로 위치 잡기
  double anchor_x_offset = 0.0;  // 시작선·칸 선으로 위치를 잡을 때 x 에 더하는 값 [m]. 회랑에서 x 추정이 실제보다 뒤인 만큼 보정
  double fallback_x = -0.30;  // 진입 순간 뒷축 x 가정 (시작선 0.3 m 앞, 차로와 나란히). ±match.search_range 안에서 찾음
  double x_info_min = 20.0;   // 진행방향(x)을 잡아 주는 흰 점(세로선·시작선)이 이만큼 있어야 위치 확정
  // 칸 선 fallback 위치 확정 게이트 (작업 12 4-D 오검출 수정). 시작선을 아직 has_line 으로 못 본 저각·원거리
  // 프레임에서 먼 흰 표식을 칸 세로선으로 오정합해 x=−0.05 로 잘못 초기화했다(진짜 −0.9). 시작선 재초기화와
  // 같은 수준의 조건: ① 연속 프레임의 fallback x 가 서로 가깝고, ② odom 진행과 모순 없어야 확정한다.
  int fallback_consec = 3;        // 연속 이만큼 프레임의 fallback x 가 일치해야
  double fallback_agree = 0.05;   // 연속 프레임 fallback x 가 (odom 전진 보정 뒤) 서로 이 안이면 일치 [m]
  double fallback_odom_tol = 0.05;  // 프레임 사이 fallback x 변화 − odom 전진량 차가 이보다 크면 모순 [m]
  // 주기(칸 세로선 0.52 m 간격) 모호성 (작업 19): search_x 범위(±0.25)는 한 칸을 못 봐서, 대안 칸이 비슷하게
  // 맞을 수 있다. 비슷한(inliers ≥ ratio·best) 대안 칸 중 '진입 fallback_x + odom 전진' 사전값에 가장 가까운
  // 칸을 고른다. 사전값이 틀리면(먼 곳 출발 + 시작선 판정 실패) 한 칸 어긋날 수 있다는 한계가 있다.
  double fallback_cell_period = 0.52;   // 칸 세로선 간격 [m]
  double fallback_ambig_ratio = 0.8;    // 대안 칸 inliers 가 최선의 이 비율 이상이면 '비슷'으로 보고 사전값 근접 칸 택함
  // 라이다 앞 막힘 (front_guard)
  bool guard_enabled = true;
  double guard_near_goal = 0.15;  // 남은 거리가 이 안이면 막혀도 주차 완료로 정지, 밖이면 실패로 정지 [m]
  double guard_timeout = 0.5;     // 라이다 판정이 이보다 오래되면 무시 [s]
  // ── 빈 칸 찾기 (설계 docs/superpowers/specs/2026-11-17-parking-free-cell-design.md) ──
  // false 면 예전처럼 map.target_col 로 간다. true 면 라이다로 1행의 빈 열을 정한 뒤 그 열 경로를 만든다
  bool auto_col = false;
  int default_col = 2;         // 라이다 스캔이 없을 때(첫 기한까지 한 장도 없거나 scan_timeout 넘게 끊김) 갈 열
  CellScanParams scan;         // 칸 판정 문턱 (초안, bag 으로 보정)
  GoalShiftParams goal_shift;  // 옆 칸 LIMO 여유로 목표 옆 이동
  double scan_timeout = 0.5;   // 마지막 스캔이 이보다 오래되면 라이다 없음으로 본다 [s]
  int scan_keep = 200;         // 위치 확정 전·재확정 때 다시 넣을 스캔 보관 수 (10 Hz 면 20 s)
  // 안전
  double search_dist = 1.2;   // 진입 후 이 거리 안에 기준(시작선·칸 선)을 못 찾으면 실패
  double max_lat_error = 0.15;  // 경로에서 이보다 벗어나면 실패 (정지)
  double timeout = 40.0;
  double still_speed = 0.005, still_time = 0.3;
};

enum class ParkPhase { kIdle, kWatch, kApproach, kTrack, kStopping, kDone, kFail };
std::string to_string(ParkPhase p);

// 방향별 정보량 게이트 (작업 18): info 가 full 이상이면 1, zero 이하면 0, 사이 선형. full<=zero 면 꺼짐(1).
inline double info_gate(double info, double full, double zero)
{
  if (full <= zero) {return 1.0;}
  const double w = (info - zero) / (full - zero);
  return w < 0.0 ? 0.0 : (w > 1.0 ? 1.0 : w);
}

struct ParkingOutput
{
  bool active = false;       // true 일 때만 /ar/cmd/parking 을 낸다
  double speed = 0.0;
  double steer = 0.0;
  bool done = false;         // 처음 true 가 될 때 /ar/mission/parking/done 1회
};

// 주차 미션 (ROS 없음). 노드는 상태·odom·영상을 넣고, 명령 주기마다 step 을 부른다.
class ParkingMission
{
public:
  explicit ParkingMission(const ParkingConfig & cfg);

  void on_state(uint8_t mission_id, uint8_t next_mission_id, bool driving);
  // odom 주기. gz 는 바이어스를 뺀 자이로 z. t 는 영상 stamp 와 같은 시계
  void on_motion(double t, double vx, double gz);
  void on_vision(const VisionObs & obs);
  // 라이다 앞범퍼 앞 상자 판정 (front_guard). gap: 가장 가까운 점까지 거리 (없으면 음수)
  void on_front(double t, bool blocked, double gap);
  // 원본 라이다 스캔 (LaserScan 그대로). auto_col 일 때만 쓴다. t 는 odom·영상과 같은 시계
  void on_scan(double t, const std::vector<float> & ranges, double angle_min, double angle_increment);
  ParkingOutput step(double t);
  int chosen_col() const {return chosen_col_;}   // auto_col: 정한 열 (0 = 아직). 아니면 map.target_col
  const CellOccupancy & occupancy() const {return occ_;}

  ParkPhase phase() const {return phase_;}
  bool anchored() const {return anchored_;}
  Pose2D pose() const;                  // 지금 추정 뒷축 자세 (P)
  const std::string & last_event() const {return event_;}
  CellFit fit_now() const;              // 지금 추정 자세의 칸 여유
  StopPoseReport stop_report() const;   // 지금 추정 자세의 정지 자세 보고 (cx, dyaw, dy)
  const ReferencePath & path() const {return path_;}
  double progress() const {return s_progress_;}
  double lateral_error() const {return lat_;}
  const MatchResult & last_match() const {return last_match_;}   // 마지막 칸 선 정합 (디버그)
  double last_match_ok_time() const {return last_match_ok_t_;}   // 정합이 마지막으로 성공한 영상 시각 (없으면 음수)
  int last_white_points() const {return last_white_n_;}           // 마지막 영상의 흰 점 수
  // 마지막 영상 보정의 축별 정보량 게이트 값 (0~1). 디버그용. (작업 18)
  double last_gate_x() const {return last_gate_[0];}
  double last_gate_y() const {return last_gate_[1];}
  double last_gate_yaw() const {return last_gate_[2];}

private:
  void set_phase(ParkPhase p, const std::string & why);
  void reset_tracking();
  // 영상 시각 t 의 raw 자세 (와 raw 진행거리 s, 주면). odom 이력 사이는 선형 보간
  bool raw_at(double t, Pose2D & out, double * s = nullptr) const;
  void anchor_at(const Pose2D & p_meas, const Pose2D & raw_img, const std::string & why);
  // 칸 선 대체 확정의 주기 모호성: ±1·2 칸 대안 중 비슷하게 맞는 것(inliers ≥ ratio·best)과 best 가운데
  // 사전값 prior_x 에 가장 가까운 x 를 돌려준다.
  double fallback_pick_cell(const Pose2D & best, int best_inliers, double prior_x,
    const std::vector<Point2> & white) const;

  // ── 빈 칸 찾기 (auto_col) ──
  struct ScanRec {double t; Pose2D raw; std::vector<float> ranges; double angle_min, angle_increment;};
  void rebuild_occupancy();                         // 보관한 스캔을 지금 보정(corr_)으로 다시 넣는다
  double deadline_x(int col) const;                 // 그 열로 꺾을 수 있는 마지막 뒷축 x
  bool choose_column(int col, const std::string & why);   // 지도·경로를 그 열로 다시 만든다. 경로가 안 되면 false
  ParkingConfig c_;
  CellOccupancy occ_;
  int chosen_col_ = 0;
  int next_col_ = 1;            // 아직 지나치지 않은 첫 열
  std::deque<ScanRec> scans_;
  bool any_scan_ = false;
  double last_scan_t_ = -1e9;
  ParkingMap map_;
  MapMatcher matcher_;
  ReferencePath path_;
  ParkPhase phase_ = ParkPhase::kIdle;
  std::string event_;
  // 상태 입력
  uint8_t mission_id_ = 0, next_id_ = 0;
  bool driving_ = false;
  // 위치: raw odom (계속 적분) + 보정 변환 corr_ (raw → P)
  ar_motion_calib::SegmentOdom raw_;
  double last_motion_t_ = -1.0;
  double vx_ = 0.0;
  struct OdomSample {double t; Pose2D pose; double s;};   // 시각, raw 자세, raw 진행거리
  std::deque<OdomSample> hist_;
  Pose2D corr_;
  bool anchored_ = false;
  // 진행
  double t_now_ = 0.0, t_active_ = 0.0;
  double last_step_t_ = -1.0;  // step 사이 시간 (정지 판정용)
  double s_at_activate_ = 0.0;
  double hold_yaw_ = 0.0;
  Pose2D raw_act_;            // 진입 순간 raw 자세
  size_t hint_ = 0;
  double s_progress_ = 0.0, lat_ = 0.0;
  double last_steer_ = 0.0;
  double still_t_ = 0.0;
  bool done_sent_ = false;
  MatchResult last_match_;
  Pose2D vis_acc_;            // 초기화 뒤 영상으로 고친 총량 (x, y, yaw)
  double last_match_ok_t_ = -1.0;
  int last_white_n_ = 0;
  double last_gate_[3] = {1.0, 1.0, 1.0};   // 축별 정보량 게이트 (x,y,yaw) 마지막 값, 디버그
  bool front_blocked_ = false;
  double front_t_ = -1e9, front_gap_ = -1.0;
  bool guard_hit(std::string & why);   // 지금 라이다가 막혔나 (새 값만)
  // 초기화 전 최근 옆 위치 측정 — 초기화 프레임에서 노란 차선이 안 보여도 씀
  struct OffsetMeas
  {
    double t, offset, x_near;   // 영상 시각, 선 앞 행에서 잰 옆 위치, 그 행까지 거리
  };
  std::deque<OffsetMeas> recent_y_;
  // 연속 판정 후보 이력 (셋 다 같은 규칙): consec_window [s] 안의 것만 두고, 후보가 못 되는 프레임이
  // 하나라도 끼면 비운다(연속이 끊김). raw_s 는 영상 시각의 raw 진행거리 (처리 지연 변동과 무관하게).
  // 재초기화 후보: 최근 프레임들의 "선의 도면 가까운 가장자리 x" (P 좌표, odom 으로 옮긴 값)
  struct ReanchorCand {double t, line_x;};
  std::deque<ReanchorCand> reanchor_hist_;
  // 칸 선 fallback 위치 확정 후보: 최근 프레임의 (추정 anchor x, 그 프레임 raw 진행거리).
  // 연속 프레임이 서로 가깝고 odom 진행과 모순 없을 때만 확정 (작업 12 4-D 오검출 수정).
  struct FallbackCand {double t, anchor_x, raw_s;};
  std::deque<FallbackCand> fallback_hist_;
  // 가까운 거리 시작선 재확정 후보 (작업 16): (시각, 재확정 x, 그 프레임 raw 진행거리).
  // 연속 일치가 이어지는 동안 매 프레임 다시 확정한다 (전진 중이라 매번 더 가까운 값 = 시야에서 사라지기
  // 직전 값이 최종). 그 프레임은 칸 선 정합 대신 이 직접 측정을 쓴다.
  struct NearCand {double t, x, raw_s;};
  std::deque<NearCand> near_hist_;
};

}  // namespace ar_parking
