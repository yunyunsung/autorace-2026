#include "ar_lane_follower/mission_handoff.hpp"

#include <algorithm>
#include <cmath>

namespace ar_lane_follower
{

bool MissionHandoff::is_direct(int id) const
{
  return std::find(cfg_.direct_missions.begin(), cfg_.direct_missions.end(), id) != cfg_.direct_missions.end();
}

void MissionHandoff::on_final_cmd(double t, double speed, double steer)
{
  if (std::abs(speed) > cfg_.moving_speed) {
    have_moving_ = true;
    moving_t_ = t;
    moving_steer_ = steer;
  }
}

bool MissionHandoff::on_mission(double t, int mission_id, bool driving, double v_goal)
{
  const int prev = last_mission_;
  last_mission_ = mission_id;
  if (!driving || is_direct(mission_id)) {   // 멈춤·직접 운전 미션: 그 쪽이 몬다
    active_ = false;
    return false;
  }
  if (prev == mission_id || prev < 0 || !is_direct(prev)) {
    return false;
  }
  start_.v = std::max(0.0, speed_);
  start_.steer = (have_moving_ && t - moving_t_ <= cfg_.cmd_max_age) ? moving_steer_ : 0.0;
  duration_ = std::clamp(std::abs(v_goal - start_.v) / cfg_.accel, cfg_.t_min, cfg_.t_max);
  t0_ = t;
  active_ = true;
  return true;
}

bool MissionHandoff::active(double t) const
{
  return active_ && t >= t0_ && (t - t0_ < duration_);
}

void MissionHandoff::apply(double t, double & speed, double & steer)
{
  if (!active_) {
    return;
  }
  const double el = std::max(0.0, t - t0_);
  const double v_ramp = start_.v + cfg_.accel * el;
  if (speed > v_ramp) {
    speed = v_ramp;   // 올릴 때만 천천히 (줄이는 건 차선 쪽을 바로 따른다)
  }
  const double a = std::clamp(el / duration_, 0.0, 1.0);
  steer = (1.0 - a) * start_.steer + a * steer;
  if (a >= 1.0 && speed <= v_ramp) {
    active_ = false;   // 조향 다 옮김 + 속도 상한 풀림
  }
}

}  // namespace ar_lane_follower
