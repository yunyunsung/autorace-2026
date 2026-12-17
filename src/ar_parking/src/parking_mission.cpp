#include "ar_parking/parking_mission.hpp"

#include "ar_parking/column_choice.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace ar_parking
{
namespace
{
const double kRad2Deg = 180.0 / std::acos(-1.0);

// 지금 자세에서 곡률 k 로 ds 만큼 간 상대 이동
Pose2D arc_move(double ds, double k)
{
  if (std::abs(k) < 1e-6) {return Pose2D{ds, 0.0, 0.0};}
  return Pose2D{std::sin(k * ds) / k, (1.0 - std::cos(k * ds)) / k, k * ds};
}

std::string pose_str(const char * tag, const Pose2D & p)
{
  char buf[128];
  std::snprintf(buf, sizeof(buf), "%s x=%.3f y=%.3f yaw=%.1fdeg", tag, p.x, p.y, p.yaw * kRad2Deg);
  return buf;
}
}  // namespace

std::string to_string(ParkPhase p)
{
  switch (p) {
    case ParkPhase::kIdle: return "idle";
    case ParkPhase::kWatch: return "watch";
    case ParkPhase::kApproach: return "approach";
    case ParkPhase::kTrack: return "track";
    case ParkPhase::kStopping: return "stopping";
    case ParkPhase::kDone: return "done";
    case ParkPhase::kFail: return "fail";
  }
  return "?";
}

ParkingMission::ParkingMission(const ParkingConfig & cfg)
: c_(cfg),
  occ_(cfg.map, cfg.scan),
  chosen_col_(cfg.auto_col ? 0 : cfg.map.target_col),
  map_(cfg.map),
  matcher_(map_.white_lines(), cfg.match),
  path_(ReferencePath::parking(map_, cfg.radius_plan, cfg.front, cfg.rear, cfg.lane_offset,
    cfg.shift_len, -1.5, 0.01, cfg.goal_dx))
{}

void ParkingMission::set_phase(ParkPhase p, const std::string & why)
{
  if (p == phase_) {return;}
  event_ = to_string(phase_) + " -> " + to_string(p) + (why.empty() ? "" : " (" + why + ")");
  phase_ = p;
}

void ParkingMission::reset_tracking()
{
  anchored_ = false;
  corr_ = Pose2D{};
  hint_ = 0;
  s_progress_ = 0.0;
  lat_ = 0.0;
  last_steer_ = 0.0;
  still_t_ = 0.0;
  done_sent_ = false;
  reanchor_hist_.clear();
  fallback_hist_.clear();
  near_hist_.clear();
  if (c_.auto_col) {
    chosen_col_ = 0;
    next_col_ = 1;
    scans_.clear();
    occ_.reset();
    any_scan_ = false;
    last_scan_t_ = -1e9;
  }
}

void ParkingMission::on_state(uint8_t mission_id, uint8_t next_mission_id, bool driving)
{
  mission_id_ = mission_id;
  next_id_ = next_mission_id;
  driving_ = driving;
  const bool mine = mission_id == c_.mission_id;
  const bool coming = next_mission_id == c_.mission_id;
  switch (phase_) {
    case ParkPhase::kIdle:
    case ParkPhase::kWatch:
      if (mine && driving) {
        reset_tracking();
        t_active_ = -1.0;   // 첫 step 에서 잡음 (odom 이 아직 안 왔을 수 있음)
        s_at_activate_ = raw_.path_length();
        raw_act_ = raw_.pose();
        hold_yaw_ = raw_act_.yaw;
        set_phase(ParkPhase::kApproach, "mission active");
      } else if (mine || coming) {
        set_phase(ParkPhase::kWatch, "");
      } else {
        set_phase(ParkPhase::kIdle, "");
      }
      break;
    case ParkPhase::kApproach:
    case ParkPhase::kTrack:
    case ParkPhase::kStopping:
    case ParkPhase::kFail:
      if (!mine) {
        reset_tracking();
        set_phase(ParkPhase::kIdle, "mission left");
      } else if (!driving) {
        // 재출발 대기: 사람이 차를 시작점에 다시 놓으므로 위치를 버린다
        reset_tracking();
        set_phase(ParkPhase::kWatch, "restart wait");
      }
      break;
    case ParkPhase::kDone:
      break;
  }
}

void ParkingMission::on_motion(double t, double vx, double gz)
{
  if (last_motion_t_ >= 0.0) {
    raw_.update(vx, gz, t - last_motion_t_);
  }
  last_motion_t_ = t;
  t_now_ = std::max(t_now_, t);
  vx_ = vx;
  hist_.push_back({t, raw_.pose(), raw_.path_length()});
  while (!hist_.empty() && hist_.front().t < t - 3.0) {hist_.pop_front();}
}

bool ParkingMission::raw_at(double t, Pose2D & out, double * s) const
{
  if (hist_.empty() || t < hist_.front().t) {return false;}
  if (t >= hist_.back().t) {
    out = hist_.back().pose;
    if (s) {*s = hist_.back().s;}
    return true;
  }
  for (size_t i = 1; i < hist_.size(); ++i) {
    if (hist_[i].t >= t) {
      const auto & a = hist_[i - 1];
      const auto & b = hist_[i];
      const double w = (t - a.t) / std::max(b.t - a.t, 1e-9);
      out = Pose2D{a.pose.x + w * (b.pose.x - a.pose.x),
        a.pose.y + w * (b.pose.y - a.pose.y),
        a.pose.yaw + w * (b.pose.yaw - a.pose.yaw)};
      if (s) {*s = a.s + w * (b.s - a.s);}
      return true;
    }
  }
  return false;
}

Pose2D ParkingMission::pose() const {return compose(corr_, raw_.pose());}

CellFit ParkingMission::fit_now() const
{
  return cell_fit(map_, pose(), c_.front, c_.rear, c_.half_width);
}

StopPoseReport ParkingMission::stop_report() const
{
  return stop_pose_report(map_, pose(), c_.front, c_.rear);
}

double ParkingMission::fallback_pick_cell(
  const Pose2D & best, int best_inliers, double prior_x, const std::vector<Point2> & white) const
{
  double pick = best.x;
  double pick_dist = std::abs(best.x - prior_x);
  for (int k = -2; k <= 2; ++k) {
    if (k == 0) {continue;}
    const double cand = best.x + k * c_.fallback_cell_period;
    const MatchResult alt = matcher_.match(Pose2D{cand, best.y, best.yaw}, white);
    if (alt.ok && alt.inliers >= c_.fallback_ambig_ratio * best_inliers) {
      const double d = std::abs(cand - prior_x);
      if (d < pick_dist - 1e-6) {pick_dist = d; pick = cand;}
    }
  }
  return pick;
}

void ParkingMission::anchor_at(const Pose2D & p_meas, const Pose2D & raw_img, const std::string & why)
{
  // 11-17 bag: 회랑에서 x 추정이 실제보다 8~10 cm 뒤였다 (회전 중 칸 세로선이 보이면 한 번에 고쳐져 옆오차가 튐)
  const Pose2D p_img{p_meas.x + c_.anchor_x_offset, p_meas.y, p_meas.yaw};
  corr_ = compose(p_img, inverse(raw_img));   // raw → P: 영상 시각의 raw 자세가 p_img 가 되게
  anchored_ = true;
  vis_acc_ = Pose2D{};
  hint_ = 0;
  path_.project(pose(), hint_, path_.length() + 1.0);   // 경로 전체에서 가장 가까운 점
  event_ = pose_str(why.c_str(), p_img);
  if (c_.auto_col && chosen_col_ == 0) {rebuild_occupancy();}   // 위치가 바뀌었으니 칸 배정을 처음부터
}

void ParkingMission::on_vision(const VisionObs & obs)
{
  if (phase_ != ParkPhase::kApproach && phase_ != ParkPhase::kTrack) {return;}
  Pose2D raw_img;
  double s_img = 0.0;   // 영상 시각의 raw 진행거리 (연속 판정의 odom 전진 비교용)
  if (!raw_at(obs.stamp, raw_img, &s_img)) {return;}
  last_white_n_ = static_cast<int>(obs.white.size());

  if (!anchored_) {
    // 옆 위치: 노란 차선 측정을 모아 둔다 (선 바로 앞 행에서 잰 값)
    // 시작선 후보: 앞이 빈 가로선만 (횡단보도 선은 앞에 줄무늬·글자가 있음)
    const bool start_line = obs.has_line && obs.line_clear_before;
    if (start_line && obs.has_offset) {
      recent_y_.push_back(OffsetMeas{obs.stamp, obs.offset, obs.line_x_near});
    }
    while (!recent_y_.empty() && recent_y_.front().t < obs.stamp - 0.5) {recent_y_.pop_front();}
    if (start_line && obs.line_x_near <= c_.anchor_x_max) {
      // 시작선: 가까운 가장자리 x = start_line_near_x
      const double th = obs.line_alpha;
      const double x = map_.start_line_near_x() - obs.line_x_near * std::cos(th);
      double y = 0.0;   // 옆 위치를 못 쟀으면 회랑 중앙 가정 (칸 위쪽 선 정합이 뒤에 고침)
      if (!recent_y_.empty()) {
        // 앞 d 에서 잰 옆 위치 → 뒷축: y = offset − d·sin(방향). 방향은 가까운 초기화 프레임 값 (먼 프레임 기울기는 과장됨)
        std::vector<double> ys;
        for (const auto & r : recent_y_) {ys.push_back(r.offset - r.x_near * std::sin(th));}
        std::nth_element(ys.begin(), ys.begin() + ys.size() / 2, ys.end());
        y = ys[ys.size() / 2];   // 최근 0.5초 중앙값
      }
      anchor_at(Pose2D{x, y, th}, raw_img, "anchor start line");
      recent_y_.clear();
      return;
    }
    // 시작선을 못 봤으면 칸 선으로: 진입 순간 = (fallback_x, 0, 차로와 나란히) 로 놓고 x 를 훑음.
    // 저각·원거리 프레임에서 먼 흰 표식에 잘못 맞는 오검출(작업 12 4-D)을 막기 위해, 시작선 재초기화와
    // 같은 수준의 게이트를 건다: 연속 fallback_consec 프레임의 anchor x 가 서로 fallback_agree 안에서
    // 일치하고, 프레임 사이 x 변화가 odom 전진량과 fallback_odom_tol 안에서 모순 없어야 확정한다.
    bool fallback_cand = false;
    if (!obs.has_line && c_.use_map_match && raw_.path_length() - s_at_activate_ > 0.2) {
      const Pose2D act_frame{raw_act_.x, raw_act_.y, hold_yaw_};
      const Pose2D guess = compose(Pose2D{c_.fallback_x, 0.0, 0.0},
        compose(inverse(act_frame), raw_img));
      const MatchResult r = matcher_.search_x(guess, obs.white);
      if (r.ok && r.info[0] >= c_.x_info_min) {
        double anchor_x = guess.x + r.delta.x;
        // 주기(칸 세로선 0.52) 모호성 (작업 19): search_x 범위(±0.25)는 한 칸을 못 봐서, 찾은 해에서
        // ±cell_period 떨어진 대안 칸도 비슷하게(inliers ≥ ratio·best) 맞을 수 있다. 이때 '진입 순간 fallback_x
        // + odom 전진' 사전값(guess.x)에 가장 가까운 칸을 고른다.
        // 한계: 사전값 자체가 틀리면(155156 처럼 시작선을 볼 수 있는 먼 곳에서 출발했는데 시작선 판정이 실패)
        // 한 칸 어긋날 수 있다. '모호하면 확정 안 함'은 칸 선이 주기적이라 정당한 대체 확정까지 막아(시뮬
        // 4건 실패) 쓰지 않았다. 155156 의 근본 원인은 시작선 판정이었고 그쪽(is_start_line_band)을 고쳤다.
        anchor_x = fallback_pick_cell(Pose2D{anchor_x, guess.y + r.delta.y, guess.yaw + r.delta.yaw},
          r.inliers, guess.x, obs.white);
        fallback_cand = true;
        fallback_hist_.push_back({obs.stamp, anchor_x, s_img});
        while (!fallback_hist_.empty() && fallback_hist_.front().t < obs.stamp - c_.consec_window) {
          fallback_hist_.pop_front();
        }
        // 최근 fallback_consec 프레임이 odom 전진을 반영했을 때 서로 fallback_agree 안에서 일치하는가.
        // (각 후보의 anchor x 를 마지막 프레임 시각으로 odom 전진만큼 옮겨 비교: 진짜 선이면 x 가 odom 과 같이 전진.)
        if (static_cast<int>(fallback_hist_.size()) >= c_.fallback_consec) {
          const int base = static_cast<int>(fallback_hist_.size()) - c_.fallback_consec;
          const auto & last = fallback_hist_.back();
          double lo = 1e9, hi = -1e9;
          bool odom_ok = true;
          for (int i = base; i < static_cast<int>(fallback_hist_.size()); ++i) {
            // odom 으로 마지막 프레임까지 전진시킨 anchor x: 진짜 선이면 이 값들이 서로 가깝다
            const double shifted = fallback_hist_[i].anchor_x + (last.raw_s - fallback_hist_[i].raw_s);
            lo = std::min(lo, shifted);
            hi = std::max(hi, shifted);
          }
          // 프레임 사이 x 변화가 odom 전진량과 모순 없는지 (인접 후보끼리)
          for (int i = base + 1; i < static_cast<int>(fallback_hist_.size()); ++i) {
            const double dx = fallback_hist_[i].anchor_x - fallback_hist_[i - 1].anchor_x;
            const double ds = fallback_hist_[i].raw_s - fallback_hist_[i - 1].raw_s;
            if (std::abs(dx - ds) > c_.fallback_odom_tol) {odom_ok = false;}
          }
          if (hi - lo <= c_.fallback_agree && odom_ok) {
            anchor_at(Pose2D{anchor_x, guess.y + r.delta.y, guess.yaw + r.delta.yaw},
              raw_img, "anchor cell lines");
            fallback_hist_.clear();
          }
        }
      }
    }
    if (!fallback_cand) {fallback_hist_.clear();}   // 후보가 못 된 프레임이 끼면 연속 일치 끊김
    return;
  }

  const Pose2D est = compose(corr_, raw_img);
  // 회전 전에 도면 시작선과 안 맞는 곳에서 가로선이 보이면 그 선이 진짜 시작선 (시작선 뒤로는 회랑을 가로지르는 선이 없음).
  // 색 무관 테이프 검출은 시작선을 또렷이·멀리서 보므로, 반복 발동을 막기 위해 연속 프레임이 서로 일치할 때만 재초기화한다.
  const double reanchor_x_lim = c_.reanchor_before_start
    ? std::min({0.0, c_.reanchor_x_max, path_.turn_start_x()})
    : std::min(c_.reanchor_x_max, path_.turn_start_x());
  bool reanchor_cand = false, near_cand = false;
  if (obs.has_line && obs.line_clear_before && obs.line_x_near <= c_.anchor_x_max && est.x < reanchor_x_lim) {
    const double line_x = est.x + obs.line_x_near * std::cos(est.yaw);
    if (std::abs(line_x - map_.start_line_near_x()) > c_.reanchor_tol) {
      reanchor_cand = true;
      reanchor_hist_.push_back({obs.stamp, line_x});
      while (!reanchor_hist_.empty() && reanchor_hist_.front().t < obs.stamp - c_.consec_window) {
        reanchor_hist_.pop_front();
      }
      // 최근 reanchor_consec 프레임의 도면 선 위치가 서로 reanchor_agree 안에서 일치할 때만
      bool agree = static_cast<int>(reanchor_hist_.size()) >= c_.reanchor_consec;
      if (agree) {
        double lo = 1e9, hi = -1e9;
        for (int i = static_cast<int>(reanchor_hist_.size()) - c_.reanchor_consec;
          i < static_cast<int>(reanchor_hist_.size()); ++i)
        {
          lo = std::min(lo, reanchor_hist_[i].line_x);
          hi = std::max(hi, reanchor_hist_[i].line_x);
        }
        agree = hi - lo <= c_.reanchor_agree;
      }
      if (agree) {
        const double th = obs.line_alpha;
        const double x = map_.start_line_near_x() - obs.line_x_near * std::cos(th);
        const double y = obs.has_offset ? obs.offset - obs.line_x_near * std::sin(th) : est.y;
        char buf[64];
        std::snprintf(buf, sizeof(buf), "re-anchor start line (line was at x=%.2f)", line_x);
        anchor_at(Pose2D{x, y, th}, raw_img, buf);
        path_.project(pose(), hint_, path_.length() + 1.0);
        reanchor_hist_.clear();
        near_hist_.clear();
        return;
      }
    } else if (obs.line_x_near >= c_.anchor_near_min && obs.line_x_near <= c_.anchor_near_max) {
      // ── 가까운 거리 재확정 (작업 16): 이 선이 진짜 시작선(도면과 맞음)이고 near 창 안이면,
      //    가까운 검출로 다시 확정해 pitch 오차 지렛대를 줄인다. 연속·odom 일치 게이트. ──
      near_cand = true;
      const double th = obs.line_alpha;
      const double nx = map_.start_line_near_x() - obs.line_x_near * std::cos(th);   // 재확정될 뒷축 x
      near_hist_.push_back({obs.stamp, nx, s_img});
      while (!near_hist_.empty() && near_hist_.front().t < obs.stamp - c_.consec_window) {near_hist_.pop_front();}
      if (static_cast<int>(near_hist_.size()) >= c_.anchor_near_consec) {
        const int b = static_cast<int>(near_hist_.size()) - c_.anchor_near_consec;
        const auto & last = near_hist_.back();
        double lo = 1e9, hi = -1e9;
        bool odom_ok = true;
        for (int i = b; i < static_cast<int>(near_hist_.size()); ++i) {
          // odom 으로 마지막 시각까지 전진시킨 x 가 서로 가까워야 (진짜 고정선이면 x+Δs 가 일정)
          const double shifted = near_hist_[i].x + (last.raw_s - near_hist_[i].raw_s);
          lo = std::min(lo, shifted);
          hi = std::max(hi, shifted);
        }
        for (int i = b + 1; i < static_cast<int>(near_hist_.size()); ++i) {
          const double dx = near_hist_[i].x - near_hist_[i - 1].x;
          const double ds = near_hist_[i].raw_s - near_hist_[i - 1].raw_s;
          if (std::abs(dx - ds) > c_.anchor_near_agree) {odom_ok = false;}
        }
        if (hi - lo <= c_.anchor_near_agree && odom_ok) {
          // 가까운 확정으로 다시 anchor. 연속 일치가 이어지는 동안 매 프레임 갱신한다(전진 중이라 매번 더
          // 가까운 값, 시야에서 사라지기 직전 값이 최종). 이 프레임은 칸 선 정합 대신 이 직접 측정을 쓴다.
          const double y = obs.has_offset ? obs.offset - obs.line_x_near * std::sin(th) : est.y;
          char buf[64];
          std::snprintf(buf, sizeof(buf), "near re-anchor start line (d=%.2f m)", obs.line_x_near);
          anchor_at(Pose2D{nx, y, th}, raw_img, buf);
          path_.project(pose(), hint_, path_.length() + 1.0);
          reanchor_hist_.clear();
          // near_hist_ 는 비우지 않는다: 더 가까운 다음 프레임도 연속 일치로 갱신되게.
          return;
        }
      }
    }
  }
  // 후보가 못 된 프레임이 끼면 그 이력은 연속이 끊긴다 (세 이력 모두 같은 규칙)
  if (!reanchor_cand) {reanchor_hist_.clear();}
  if (!near_cand) {near_hist_.clear();}
  if (!c_.use_map_match) {return;}
  const MatchResult r = matcher_.match(est, obs.white);
  last_match_ = r;
  if (!r.ok) {return;}
  last_match_ok_t_ = obs.stamp;
  auto clampv = [](double v, double m) {return std::max(-m, std::min(m, v));};
  // 한 번에 고치는 양 (gain, step 상한) → 초기화 뒤 총량 상한(budget) 안으로
  auto budget = [&clampv](double & acc, double step, double lim) {
      const double next = clampv(acc + step, lim);
      const double applied = next - acc;
      acc = next;
      return applied;
    };
  // 방향별 정보량 게이팅 (작업 18): 그 축 정보량(info)이 낮으면 보정을 줄인다. info_gate 는 헤더의 순수함수.
  const double gx = info_gate(r.info[0], c_.vision_info_full_x, c_.vision_info_zero_x);
  const double gy = info_gate(r.info[1], c_.vision_info_full_y, c_.vision_info_zero_y);
  const double gyaw = info_gate(r.info[2], c_.vision_info_full_yaw, c_.vision_info_zero_yaw);
  last_gate_[0] = gx; last_gate_[1] = gy; last_gate_[2] = gyaw;
  const double sx = budget(vis_acc_.x, clampv(gx * c_.vision_gain * r.delta.x, c_.max_step_xy), c_.vision_budget_xy);
  const double sy = budget(vis_acc_.y, clampv(gy * c_.vision_gain * r.delta.y, c_.max_step_xy), c_.vision_budget_xy);
  const double syaw = budget(vis_acc_.yaw, clampv(gyaw * c_.vision_gain * r.delta.yaw, c_.max_step_yaw),
      c_.vision_budget_yaw);
  const Pose2D fixed{est.x + sx, est.y + sy, est.yaw + syaw};
  corr_ = compose(fixed, inverse(raw_img));
}

void ParkingMission::on_front(double t, bool blocked, double gap)
{
  front_blocked_ = blocked;
  front_t_ = t;
  front_gap_ = gap;
}

void ParkingMission::on_scan(
  double t, const std::vector<float> & ranges, double angle_min, double angle_increment)
{
  if (!c_.auto_col || chosen_col_ != 0) {return;}
  if (phase_ != ParkPhase::kApproach && phase_ != ParkPhase::kTrack) {return;}
  ScanRec rec{t, raw_.pose(), ranges, angle_min, angle_increment};
  raw_at(t, rec.raw);   // 스캔 시각의 raw 자세 (이력 밖이면 지금 자세)
  any_scan_ = true;
  last_scan_t_ = t;
  t_now_ = std::max(t_now_, t);
  if (anchored_) {occ_.add_scan(compose(corr_, rec.raw), ranges, angle_min, angle_increment);}
  scans_.push_back(std::move(rec));
  while (static_cast<int>(scans_.size()) > c_.scan_keep) {scans_.pop_front();}
}

void ParkingMission::rebuild_occupancy()
{
  occ_.reset();
  for (const ScanRec & r : scans_) {
    occ_.add_scan(compose(corr_, r.raw), r.ranges, r.angle_min, r.angle_increment);
  }
}

double ParkingMission::deadline_x(int col) const
{
  ParkingMapConfig mc = c_.map;
  mc.target_col = col;
  // 회전 시작(칸 중심 + goal_dx − 계획 반경)에서 조향 지연만큼 앞
  return ParkingMap(mc).cell_center().x + c_.goal_dx - c_.radius_plan - std::abs(vx_) * c_.latency;
}

bool ParkingMission::choose_column(int col, const std::string & why)
{
  c_.map.target_col = col;
  map_ = ParkingMap(c_.map);
  const double x_now = pose().x;
  const double x_turn = map_.cell_center().x + c_.goal_dx - c_.radius_plan;
  // 왼쪽 붙기: 기본은 시작선부터. 회전이 일찍 시작하는 열(1열)은 시작선 앞에서. 이미 지났으면 지금 바로,
  // 그래도 회전 전에 못 끝내면 붙지 않는다
  double offset = c_.lane_offset;
  double x0 = std::max(std::min(0.0, x_turn - c_.shift_len), x_now + 0.04);
  double shift_len = c_.shift_len, radius = c_.radius_plan;
  if (x_turn < x0 + c_.shift_len) {
    if (x_turn - x0 >= c_.min_shift_len) {
      shift_len = x_turn - x0;   // 남은 거리만큼 짧게 붙는다
    } else {
      // 붙지 않고 들어간다. 붙기가 없으면 반경이 (칸 안 목표까지 거리) 이하여야 경로가 만들어진다
      offset = 0.0;
      x0 = 0.0;
      const double y_goal = map_.cell_center().y + 0.5 * (c_.front - c_.rear);
      radius = std::min(c_.radius_plan, -y_goal - 0.003);
    }
  }
  // 옆 칸 LIMO: 라이다가 본 범위를 최소 LIMO 크기로 늘려 여유를 본다
  std::vector<Box> nb;
  for (int k : {col - 1, col + 1}) {
    Box b{};
    if (k >= 1 && k <= 3 && occ_.box(k, b)) {nb.push_back(grow_to_limo(b, c_.goal_shift));}
  }
  const double shift = pick_goal_shift(c_.map, nb, radius, c_.front, c_.rear, c_.half_width, offset,
      shift_len, x0, c_.goal_shift);
  try {
    path_ = ReferencePath::parking(map_, radius, c_.front, c_.rear, offset, shift_len, -1.5, 0.01,
        c_.goal_dx + shift, x0);
  } catch (const std::invalid_argument & e) {
    event_ = std::string("column ") + std::to_string(col) + " path failed: " + e.what();
    return false;
  }
  chosen_col_ = col;
  hint_ = 0;
  path_.project(pose(), hint_, path_.length() + 1.0);
  char buf[200];
  std::snprintf(buf, sizeof(buf),
    "column %d chosen (%s) at x=%.2f | hit ratio %.2f/%.2f/%.2f seen %d/%d/%d | lane shift %.2f from x=%.2f, goal shift %+.2f",
    col, why.c_str(), x_now, occ_.stats(1).hit_ratio(), occ_.stats(2).hit_ratio(), occ_.stats(3).hit_ratio(),
    occ_.stats(1).seen_scans, occ_.stats(2).seen_scans, occ_.stats(3).seen_scans, offset, x0, shift);
  event_ = buf;
  return true;
}

bool ParkingMission::guard_hit(std::string & why)
{
  if (!c_.guard_enabled || !front_blocked_ || t_now_ - front_t_ > c_.guard_timeout) {return false;}
  char buf[80];
  std::snprintf(buf, sizeof(buf), "lidar: object %.3f m ahead of bumper", front_gap_);
  why = buf;
  return true;
}

ParkingOutput ParkingMission::step(double t)
{
  const double dt = last_step_t_ >= 0.0 && t > last_step_t_ ? t - last_step_t_ : 0.0;
  last_step_t_ = t;
  t_now_ = std::max(t_now_, t);
  if (t_active_ < 0.0) {t_active_ = t_now_;}
  ParkingOutput out;
  auto steer_for = [this](double k) {
      return std::max(-c_.steer_max, std::min(c_.steer_max, std::atan(c_.l_eff * k)));
    };

  switch (phase_) {
    case ParkPhase::kIdle:
    case ParkPhase::kWatch:
      return out;

    case ParkPhase::kApproach: {
        out.active = true;
        if (t_now_ - t_active_ > c_.timeout) {
          set_phase(ParkPhase::kFail, "timeout");
          return out;
        }
        std::string why;
        if (guard_hit(why)) {   // 기준을 찾기 전에 앞이 막힘: 예상 밖 물체
          set_phase(ParkPhase::kFail, why);
          return out;
        }
      }
      if (!anchored_) {
        if (raw_.path_length() - s_at_activate_ > c_.search_dist) {
          set_phase(ParkPhase::kFail, "no start line or cell lines within search_dist");
          return out;
        }
        // 기준을 찾을 때까지 진입 방향 유지
        const double k = -c_.heading_hold_gain * wrap(raw_.pose().yaw - hold_yaw_);
        out.speed = c_.v_approach;
        out.steer = steer_for(k);
        last_steer_ = out.steer;
        return out;
      }
      set_phase(ParkPhase::kTrack, "anchored");
      [[fallthrough]];

    case ParkPhase::kTrack: {
        out.active = true;
        if (t_now_ - t_active_ > c_.timeout) {
          set_phase(ParkPhase::kFail, "timeout");
          return out;
        }
        const Pose2D now = pose();
        // 조향 지연 보상: latency 뒤의 자세로 조향을 계산
        const double k_last = std::tan(last_steer_) / c_.l_eff;
        const Pose2D pred = compose(now, arc_move(vx_ * c_.latency, k_last));
        if (c_.auto_col && chosen_col_ == 0) {
          // ── 빈 열을 아직 못 정함: 회랑 중앙선을 v_approach 로 따라가며 정한다 (설계 6·8절) ──
          std::string why;
          if (guard_hit(why)) {
            set_phase(ParkPhase::kFail, why);
            return out;
          }
          if (std::abs(now.y) > c_.max_lat_error) {
            set_phase(ParkPhase::kFail, "off corridor centre before a column was chosen");
            return out;
          }
          const bool lidar_ok = any_scan_ && t_now_ - last_scan_t_ <= c_.scan_timeout;
          int pick = 0;
          if (lidar_ok) {
            pick = early_choice(occ_, next_col_);   // 앞 열이 다 막힘 + 이 열이 빔 → 기한 전에 미리 정함
            why = "free";
          } else if (c_.default_col >= next_col_ && now.x >= std::min(-0.05, deadline_x(c_.default_col))) {
            pick = c_.default_col;                  // 라이다 없음: 시작선 직전에 기본 열로 (붙기를 시작선부터)
            why = any_scan_ ? "lidar stale, default" : "no lidar, default";
          }
          while (pick == 0 && next_col_ <= 3 && now.x >= deadline_x(next_col_)) {
            const ColumnAction a = lidar_ok ? decide_at_deadline(occ_, next_col_) :
              (next_col_ >= 3 ? ColumnAction::kEnter : ColumnAction::kPass);
            if (a == ColumnAction::kEnter) {
              pick = next_col_;
              why = lidar_ok ? "most plausible at deadline" : "no lidar, last column";
            } else if (a == ColumnAction::kStop) {
              next_col_ = 4;
            } else {
              ++next_col_;
            }
          }
          if (pick == 0 && next_col_ > 3) {
            set_phase(ParkPhase::kFail, "no free cell: all three columns look blocked");
            return out;
          }
          if (pick != 0 && !choose_column(pick, why)) {
            set_phase(ParkPhase::kFail, event_);
            return out;
          }
          if (chosen_col_ == 0) {
            out.speed = c_.v_approach;
            out.steer = steer_for(-c_.k_lat * pred.y - c_.k_head * wrap(pred.yaw));
            last_steer_ = out.steer;
            lat_ = now.y;
            return out;
          }
        }
        size_t h_now = hint_;
        const PathProjection pn = path_.project(now, h_now);
        const PathProjection pp = path_.project(pred, hint_);
        s_progress_ = pn.s;
        lat_ = pn.lat;
        if (std::abs(pn.lat) > c_.max_lat_error) {
          char buf[96];
          std::snprintf(buf, sizeof(buf), "off path lat=%.3f m at s=%.2f m", pn.lat, pn.s);
          set_phase(ParkPhase::kFail, buf);
          return out;
        }
        const double remaining = path_.length() - pn.s;
        if (remaining <= c_.stop_lead) {
          set_phase(ParkPhase::kStopping, "goal reached");
          out.steer = last_steer_;
          return out;
        }
        std::string why;
        if (guard_hit(why)) {
          // 목표 근처면 이미 칸 안: 그 자리에 정지·완료. 멀면 예상 밖 물체: 정지·실패
          if (remaining <= c_.guard_near_goal) {
            set_phase(ParkPhase::kStopping, why + ", near goal -> park here");
            out.steer = last_steer_;
          } else {
            set_phase(ParkPhase::kFail, why);
          }
          return out;
        }
        // 곡률 = 경로 곡률 − k_lat·옆오차 − k_head·방향오차 (칸이 덜 돌아가 보이면 덜 꺾고, 더면 더 꺾음)
        const double k = pp.k - c_.k_lat * pp.lat - c_.k_head * pp.dth;
        out.steer = steer_for(k);
        // 회랑은 v_corridor 로 빠르게, 회전 전 v_track 까지 미리 감속, 끝은 v_final
        const SpeedProfileParams sp{c_.v_corridor, c_.v_track, c_.v_final, c_.final_dist, c_.a_dec,
          c_.turn_slow_margin, path_.turn_start_s(), path_.length()};
        out.speed = speed_at(sp, pn.s);
        last_steer_ = out.steer;
        return out;
      }

    case ParkPhase::kStopping:
      out.active = true;
      out.steer = last_steer_;
      still_t_ = std::abs(vx_) < c_.still_speed ? still_t_ + dt : 0.0;
      if (still_t_ >= c_.still_time) {
        const CellFit f = fit_now();
        const StopPoseReport r = stop_report();
        char buf[160];
        std::snprintf(buf, sizeof(buf),
          "parked, min corner margin %.3f m, corners out %d, cx=%+.3f m dyaw=%+.1f deg dy=%+.3f m",
          f.min_margin, f.corners_out, r.cx, r.dyaw, r.dy);
        set_phase(ParkPhase::kDone, buf);
      }
      return out;

    case ParkPhase::kDone:
      out.active = true;
      out.steer = last_steer_;
      if (!done_sent_) {
        out.done = true;
        done_sent_ = true;
      }
      return out;

    case ParkPhase::kFail:
      out.active = true;   // 정지 명령 유지 (미션 매니저 시간 초과 → 재출발)
      return out;
  }
  return out;
}

}  // namespace ar_parking
