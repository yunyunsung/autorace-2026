#include "ar_pedestrian/pedestrian_mission.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ar_pedestrian
{

const char * phase_name(PedPhase p)
{
  switch (p) {
    case PedPhase::kIdle: return "idle";
    case PedPhase::kApproach: return "approach";
    case PedPhase::kHold: return "hold";
    case PedPhase::kWait: return "wait";
    case PedPhase::kGo: return "go";
  }
  return "?";
}

PedestrianMission::PedestrianMission(const PedestrianParams & p)
: p_(p), tracker_(p.tracker) {}

void PedestrianMission::reset()
{
  tracker_.reset();
  phase_ = PedPhase::kIdle;
  done_ = false;
}

void PedestrianMission::on_state(
  uint8_t mission_id, uint8_t next_mission_id, bool driving, double course_s)
{
  mine_ = mission_id == p_.mission_id;
  next_mine_ = next_mission_id == p_.mission_id;
  driving_ = driving;
  course_s_ = course_s;
  s_state_ = s_;
  if (!driving_ || (!mine_ && !next_mine_)) {
    if (phase_ != PedPhase::kIdle || !tracker_.clusters().empty()) {reset();}
    return;
  }
  if (mine_ && phase_ == PedPhase::kIdle) {
    phase_ = PedPhase::kApproach;
    s_enter_ = s_;
    char buf[96];
    std::snprintf(buf, sizeof(buf), "진입 s_odom=%.2f 정지선 후보 %zu개", s_, tracker_.clusters().size());
    event_ = buf;
  }
}

void PedestrianMission::on_odom(double t, double x, double y, double v)
{
  if (have_odom_) {
    const double ds = std::hypot(x - x_, y - y_);
    if (ds < 0.5) {s_ += ds * p_.odom_scale;}   // 위치가 튀면(odom 재시작) 버림
  }
  have_odom_ = true;
  t_ = t;
  x_ = x;
  y_ = y;
  v_ = v;
  hist_.emplace_back(t, s_);
  while (!hist_.empty() && hist_.front().first < t - 5.0) {hist_.pop_front();}
  if (std::abs(v) < p_.stop_v_eps) {
    if (still_since_ < 0.0) {still_since_ = t;}
  } else {
    still_since_ = -1.0;
  }
}

bool PedestrianMission::s_at(double t, double & s) const
{
  if (hist_.empty() || t < hist_.front().first) {return false;}
  if (t >= hist_.back().first) {   // 영상이 마지막 odom 보다 늦으면 속도로 조금만 연장
    s = hist_.back().second + std::abs(v_) * std::min(t - hist_.back().first, 0.2);
    return true;
  }
  // front.t <= t < back.t 이므로 it 은 begin 다음 ~ end 앞
  const auto it = std::upper_bound(hist_.begin(), hist_.end(), t,
    [](double tt, const std::pair<double, double> & h) {return tt < h.first;});
  const auto & b = *it;
  const auto & a = *(it - 1);
  const double f = b.first > a.first ? (t - a.first) / (b.first - a.first) : 1.0;
  s = a.second + f * (b.second - a.second);
  return true;
}

void PedestrianMission::on_bands(double t_img, const std::vector<ar_ground_vision::Band> & bands)
{
  if (!driving_ || !(mine_ || next_mine_) || phase_ == PedPhase::kGo) {return;}
  double s_img;
  if (!s_at(t_img, s_img)) {return;}
  tracker_.add(s_img, bands);
}

double PedestrianMission::profile(double r) const
{
  return std::sqrt(p_.v_creep * p_.v_creep + 2.0 * p_.a_dec * std::max(0.0, r - p_.stop_lead));
}

PedOutput PedestrianMission::step()
{
  PedOutput o;
  o.phase = phase_;
  if (phase_ == PedPhase::kIdle || !driving_ || !mine_) {return o;}
  o.active = true;
  const double front = s_ + p_.front_x;
  char buf[160];
  switch (phase_) {
    case PedPhase::kIdle:
      break;
    case PedPhase::kApproach: {
        // 11-19 (사용자 요청): 초록불(출발 허가)이 이미 와 있으면 서지 않고 지나간다. 정지선까지 서행(감속 계획)은 평소대로 하고,
        //   정지 명령을 낼 자리에서 서지 않고 done 을 보내 바로 달린다
        const bool pass = p_.pass_on_go && p_.wait_for_go && go_;
        const auto pass_through = [&](const char * where) {
            phase_ = PedPhase::kGo;
            done_ = true;
            o.speed_limit = p_.v_go;
            std::snprintf(buf, sizeof(buf), "통과: 출발 허가(초록불)가 와 있어 서지 않음 (%s), v=%.3f", where, v_);
            event_ = buf;
          };
        const auto g = tracker_.target(front - p_.pass_margin);
        o.speed_limit = p_.v_search;
        if (g.has) {
          const double r = g.pos - p_.stop_offset - front;
          const bool prior_ok = p_.stop_line_s > 0.0 &&
            std::abs((p_.stop_line_s - course_s_) - (g.pos - front)) <= p_.prior_gate;
          o.has_target = true;
          o.confirmed = g.confirmed || prior_ok;
          o.remaining = r;
          // 속도 응답이 tau_v 늦으므로 그동안 갈 거리를 빼고 판단한다 (τ 0.15 s, 0.2 m/s 면 3 cm)
          const double r_eff = r - std::max(0.0, v_) * p_.tau_v;
          if (o.confirmed && r_eff <= p_.stop_lead && pass) {
            pass_through("정지선");
          } else if (o.confirmed && r_eff <= p_.stop_lead) {
            phase_ = PedPhase::kHold;
            hold_pos_ = g.pos;
            o.speed_limit = 0.0;
            std::snprintf(buf, sizeof(buf), "정지 명령: 남은 %.3f m, 선 pos=%.3f (%s, %d회), v=%.3f", r, g.pos,
              g.confirmed ? "짝 선 확인" : "사전값 일치", g.hits, v_);
            event_ = buf;
          } else {
            // 확인 전에는 v_creep 아래로 내리지 않는다 (시작선 같은 홑선은 기어서 지나감)
            o.speed_limit = std::clamp(profile(r_eff), p_.v_creep, p_.v_search);
          }
        }
        // 11-18 사전 거리 정지: 정지선을 확인하지 못한 채 사전값(stop_line_s, 진행 거리) 자리에 오면 거기서 선다.
        //   선이 하나도 안 보이면 그 자리까지 같은 감속 계획으로 간다. 그 뒤(완전정지 → 출발 허가)는 평소와 같다
        if (phase_ == PedPhase::kApproach && p_.prior_stop && p_.stop_line_s > 0.0 && !(g.has && o.confirmed)) {
          const double r = p_.stop_line_s - (course_s_ + (s_ - s_state_)) - p_.stop_offset;
          const double r_eff = r - std::max(0.0, v_) * p_.tau_v;
          if (r_eff <= p_.stop_lead && pass) {
            pass_through("사전 거리");
          } else if (r_eff <= p_.stop_lead) {
            phase_ = PedPhase::kHold;
            hold_pos_ = front + r + p_.stop_offset;
            o.speed_limit = 0.0;
            std::snprintf(buf, sizeof(buf), "정지 명령 (사전 거리): 정지선을 못 봄, 진행 거리 %.2f m (사전값 %.2f), v=%.3f",
              course_s_ + (s_ - s_state_), p_.stop_line_s, v_);
            event_ = buf;
          } else if (!g.has) {
            o.speed_limit = std::clamp(profile(r_eff), p_.v_creep, p_.v_search);
          }
        }
        if (phase_ == PedPhase::kApproach && s_ - s_enter_ > p_.give_up_dist) {
          if (pass) {
            pass_through("정지선 확정 못 함");
            break;
          }
          if (p_.wait_for_go) {
            // 출발 허가를 기다리는 미션(M1 신호등)은 정지선을 못 찾았다고 지나가면 빨간불 통과가 된다.
            // 그 자리에 서서 허가를 기다린다
            phase_ = PedPhase::kHold;
            hold_pos_ = front + p_.stop_offset;
            o.speed_limit = 0.0;
            std::snprintf(buf, sizeof(buf), "정지선 확정 못 함: 진입 뒤 %.2f m → 그 자리에 정지, 출발 허가 대기",
              s_ - s_enter_);
          } else {
            phase_ = PedPhase::kGo;
            done_ = true;
            o.speed_limit = p_.v_go;
            std::snprintf(buf, sizeof(buf), "포기: 진입 뒤 %.2f m 동안 정지선 확정 못 함 → done", s_ - s_enter_);
          }
          event_ = buf;
        }
        break;
      }
    case PedPhase::kHold:
      o.speed_limit = 0.0;
      if (still_since_ >= 0.0 && t_ - still_since_ >= p_.stop_hold) {
        phase_ = PedPhase::kWait;
        t_wait0_ = t_;
        std::snprintf(buf, sizeof(buf), "완전정지: 앞바퀴 정지 위치까지 %.3f m (+ 넘어감)",
          hold_pos_ - p_.stop_offset - front);
        event_ = buf;
      }
      break;
    case PedPhase::kWait:
      o.speed_limit = 0.0;
      if (t_ - t_wait0_ >= p_.wait_time && (!p_.wait_for_go || go_)) {
        phase_ = PedPhase::kGo;
        done_ = true;
        o.speed_limit = p_.v_go;
        std::snprintf(buf, sizeof(buf), "출발: %.1f s 대기%s", t_ - t_wait0_, p_.wait_for_go ? " (출발 허가 받음)" : "");
        event_ = buf;
      }
      break;
    case PedPhase::kGo:
      o.speed_limit = p_.v_go;
      break;
  }
  if (phase_ == PedPhase::kHold || phase_ == PedPhase::kWait) {
    o.has_target = true;
    o.confirmed = true;
    o.remaining = hold_pos_ - p_.stop_offset - front;
  }
  o.phase = phase_;
  o.done = done_;
  return o;
}

}  // namespace ar_pedestrian
