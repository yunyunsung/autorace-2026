#include "ar_lane_follower/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ar_lane_follower
{

void PurePursuit::update_path(
  const std::vector<Point2> & path_base, double conf, const std::optional<Pose2D> & pose_img, double t)
{
  // 경로를 잃어도 돌기 구간 안에서는 신뢰도 기준을 올려 대체 경로를 버린다 → 직전 좋은 경로로 버티다 코너 회전
  //   11-18: 곡선 구간 안은 curve_conf_min (직선은 conf_min)
  const double base = curve_zone_ && zone_conf_min_ > 0.0 ? zone_conf_min_ :
    curve_zone_ && cfg_.curve_conf_min > 0.0 ? cfg_.curve_conf_min : cfg_.conf_min;
  const double conf_min = lost_turn_zone_ && lost_conf_min_ > 0.0 ? std::max(base, lost_conf_min_) : base;
  rejected_ = conf < conf_min;
  if (rejected_) {return;}
  path_.clear();
  for (const auto & p : path_base) {
    path_.push_back(pose_img ? pose_img->to_world(p) : p);
  }
  path_world_ = pose_img.has_value();
  path_t_ = t;
}

void PurePursuit::reset_motion()
{
  v_prev_ = 0.0;
  w_prev_ = 0.0;
}

void PurePursuit::seed_motion(double speed, double omega)
{
  v_prev_ = speed;
  w_prev_ = omega;
  k_prev_ = std::abs(speed) > 1e-6 ? omega / speed : 0.0;
}

void PurePursuit::reset_corner()
{
  latched_ = false;
  on_cnt_ = 0;
  off_cnt_ = 0;
  lost_turn_ = 0.0;
  k_last_ = 0.0;
  assist_on_ = false;
  assist_cnt_ = 0;
}

Command PurePursuit::step(
  double t, const std::optional<Pose2D> & pose_now, double dt, const std::optional<double> & yaw_rate)
{
  const FollowerConfig & p = cfg_;
  const double k_floor = 1.0 / p.latch_radius;
  fixed_turn_ = false;
  if (v_prev_ == 0.0 && w_prev_ == 0.0) {
    k_prev_ = 0.0;                          // 출발할 때
  }
  // odom 회전 (11-19): 카메라 경로·신뢰도·래치·끊김 처리를 모두 건너뛰고 노드가 준 곡률로 (경로가 없어도 선다고 보지 않음)
  if (odom_k_) {
    latched_ = false;
    on_cnt_ = off_cnt_ = 0;
    lost_turn_ = 0.0;
    fixed_turn_ = true;
    return out(target_speed(), *odom_k_, dt, Mode::kCorner);
  }
  if (!path_t_) {
    return out(0.0, 0.0, dt, Mode::kWait);
  }
  double age = t - *path_t_;
  std::vector<Point2> pb;                   // 지금 차 기준 경로, 차 앞 0.05m 이후만
  for (const auto & q : path_) {
    const Point2 b = (path_world_ && pose_now) ? pose_now->to_base(q) : q;
    if (b.x > 0.05) {pb.push_back(b);}
  }
  // 경로가 끊겨도 직진 구간: 마지막 경로(odom 고정)를 그 뒤쪽 절반의 방향으로 5 m 곧게 늘여 계속 따라간다.
  //   속도는 그대로 (정지선·신호등 노드의 속도 상한이 세운다). 새 경로가 오면 바로 그 경로로 돌아간다
  extending_ = lost_straight_zone_ && path_world_ && pose_now && path_.size() >= 4 && age > p.stale_time;
  if (extending_) {
    const Point2 & a = path_[path_.size() / 2];
    const Point2 & e = path_.back();
    const double len = std::hypot(e.x - a.x, e.y - a.y);
    if (len > 0.05) {
      const double ux = (e.x - a.x) / len, uy = (e.y - a.y) / len;
      for (double d = 0.1; d <= 5.0; d += 0.1) {
        const Point2 b = pose_now->to_base({e.x + ux * d, e.y + uy * d});
        if (b.x > 0.05) {pb.push_back(b);}
      }
      age = std::min(age, p.hold_time);   // 끊김 처리(코너 회전·정지)로 넘어가지 않는다
    } else {
      extending_ = false;
    }
  }

  // 코너 보조: armed 가 꺼지면 바로 풀고, force 면 바로 붙잡는다. 붙잡기 중 선을 놓치면 최소 반지름으로 계속 돈다
  if (!assist_armed_) {
    assist_on_ = false;
    assist_cnt_ = 0;
  } else if (assist_force_ && !assist_on_) {
    assist_on_ = true;
  }
  if (assist_on_ && (age > p.hold_time || pb.empty())) {
    Command c = out(target_speed(), -1.0 / assist_radius_, dt, Mode::kCorner);
    c.latched = true;
    return c;
  }

  // 11-18: 돌기 구간(곡선 1)에서는 신뢰도가 떨어지면(최근 경로를 버렸거나 경로가 stale_time 넘게 안 옴) 직전 경로로
  //   버티지 않고 바로 도면 반경(curve_lost_radius)으로 돈다. 속도는 그대로. hold_time 을 넘기면 아래 저속 회전으로 이어진다.
  //   arall_1118_125717: 놓친 0.4 s 동안 직선에 가까운 직전 경로(odom 고정)가 우회전 중인 차의 왼쪽에 놓여 조향이
  //   −0.26 → +0.40 으로 튀어 차선 밖으로 나갔다
  //   arall_1118_131158: 경로가 0.32 s 안 와(stale_time 0.35 미달) 같은 식으로 조향이 −0.29 → +0.19 로 풀렸다 → curve_lost_stale
  const double lost_age = p.curve_lost_stale > 0.0 ? p.curve_lost_stale : p.stale_time;
  if (lost_turn_zone_ && p.curve_lost_radius > 0.0 && (rejected_ || age > lost_age) && age <= p.hold_time) {
    fixed_turn_ = true;
    return out(target_speed(), -1.0 / p.curve_lost_radius, dt, Mode::kCorner);
  }
  if (age > p.hold_time && (latched_ || k_last_ <= -p.k_on || lost_turn_zone_)) {
    // 코너에서 인식이 끊김 → 정지하지 않고 최소 곡률로 저속 회전.
    //   lost_turn_zone_: 경로가 실제보다 완만하게 보여 래치가 안 걸린 채 끊긴 경우도 (11-17 19:02 첫 곡선 9.15 m 에서 정지)
    latched_ = true;
    if (lost_turn_ < p.lost_turn_max) {
      lost_turn_ += std::abs(w_prev_) * (180.0 / M_PI) * dt;
      // 11-18: 돌기 구간(곡선 1)에서는 도면 곡선 반경으로 (curve_lost_radius). 그 밖의 코너는 전처럼 latch_radius
      const double k_lost = lost_turn_zone_ && p.curve_lost_radius > 0.0 ? 1.0 / p.curve_lost_radius : k_floor;
      fixed_turn_ = lost_turn_zone_ && p.curve_lost_radius > 0.0;
      return out(p.v_max * p.v_min_ratio, -k_lost, dt, Mode::kCorner);
    }
    latched_ = false;
    on_cnt_ = 0;
    k_last_ = 0.0;
  } else {
    lost_turn_ = 0.0;
  }
  // 11-18: 직선(곡선 구간 밖)에서 끊기면 바로 서지 않고 straight_lost_dist 까지 직진을 유지한다
  if (age <= p.hold_time) {
    lost_straight_ = 0.0;
  } else if (!curve_zone_ && lost_straight_ < p.straight_lost_dist) {
    lost_straight_ += std::abs(v_prev_) * dt;
    return out(target_speed(), 0.0, dt, Mode::kHold);
  }
  if (age > p.hold_time || pb.empty()) {
    return out(0.0, 0.0, dt, Mode::kLost);
  }

  const Mode mode = age <= p.stale_time ? Mode::kTrack : Mode::kHold;
  // 속도 비례 전방주시 (Nav2 RPP use_velocity_scaled_lookahead_dist): 직전 명령 속도 × lookahead/v_max
  double ld = std::min(std::max(v_prev_ * (p.lookahead / p.v_max), p.Ld_min), p.Ld_max);
  if (curve_zone_ && p.curve_Ld > 0.0) {ld = p.curve_Ld;}   // 곡선 구간: 가까운(믿을 만한) 경로를 본다
  if (speed_cap_ > 0.0) {   // 속도 상한 중 (0.3·0.5 등): 고정값이 있으면 곡선 구간과 상관없이 그 값, 없으면 노드가 정한 가감
    ld = cap_ld_abs_ > 0.0 ? cap_ld_abs_ : std::max(0.3, ld + cap_ld_delta_);
  }
  Point2 target = pb.back();
  for (const auto & q : pb) {
    if (std::hypot(q.x, q.y) >= ld) {
      target = q;
      break;
    }
  }
  const double k_path = 2.0 * target.y / std::max(target.x * target.x + target.y * target.y, 1e-4);
  double k_cmd = (curve_zone_ && p.curve_k_gain > 0.0 ? p.curve_k_gain : p.k_gain) * k_path;
  if (yaw_rate && p.yaw_damp > 0.0) {
    // 실제로 도는 곡률(r/v)이 경로 곡률보다 크면 그만큼 덜 꺾는다 (오버슈트·흔들림 감쇠)
    const double v_ref = std::max(v_prev_, p.yaw_damp_v_min);
    k_cmd -= p.yaw_damp * (*yaw_rate / v_ref - k_path);
  }
  if (assist_armed_ && !assist_on_ && mode == Mode::kTrack) {
    assist_cnt_ = k_path <= -assist_k_on_ ? assist_cnt_ + 1 : 0;
    if (assist_cnt_ >= p.on_ticks) {assist_on_ = true;}
  }
  // 래치 판단은 이득을 곱하기 전 경로 곡률로. 코너 보조 중에는 래치 대신 최소 반지름
  const double k = assist_on_ ? std::min(k_cmd, -1.0 / assist_radius_) : latch(k_path, k_cmd);
  if (mode == Mode::kTrack) {
    k_last_ = k_path;
  }
  // 곡선 구간(미션 진행 거리): 조향(곡률·래치)은 그대로 두고 속도만 낮춘다
  const double v_target = target_speed();
  Command c = out(v_target, k, dt, mode);
  c.has_target = true;
  c.lookahead = ld;
  c.target_x = target.x;
  c.target_y = target.y;
  c.latched = c.latched || assist_on_;
  return c;
}

double PurePursuit::latch(double k_path, double k)
{
  const FollowerConfig & p = cfg_;
  const double k_floor = 1.0 / p.latch_radius;
  if (!latched_) {
    on_cnt_ = k_path <= -p.k_on ? on_cnt_ + 1 : 0;
    if (on_cnt_ >= p.on_ticks) {
      latched_ = true;
      off_cnt_ = 0;
    }
  } else {
    // 경로가 래치 최소 곡률보다 덜 꺾으라고 하면(인코스로 들어옴, 코너 끝) 바로 푼다
    const bool gentler = k > -k_floor || k_path > -p.k_straight;
    off_cnt_ = gentler ? off_cnt_ + 1 : 0;
    if (off_cnt_ >= p.off_ticks) {
      latched_ = false;
      on_cnt_ = 0;
    }
  }
  return latched_ ? std::min(k, -k_floor) : k;
}

Command PurePursuit::out(double v, double k, double dt, Mode mode)
{
  const FollowerConfig & p = cfg_;
  const double dv = (v > v_prev_ ? p.a_max : p.d_max) * dt;
  v = std::clamp(v, v_prev_ - dv, v_prev_ + dv);
  k = std::clamp(k, -p.k_max, p.k_max);
  const double dk = p.dk_max * dt;
  k = std::clamp(k, k_prev_ - dk, k_prev_ + dk);
  v_prev_ = v;
  k_prev_ = k;
  w_prev_ = v * k;
  Command c;
  c.speed = v;
  c.omega = v * k;
  c.mode = mode;
  c.latched = latched_;
  return c;
}

double steering_angle(double speed, double omega, const FollowerConfig & cfg)
{
  if (speed < 1e-3) {return 0.0;}
  const double d = std::atan(cfg.wheelbase * omega / speed) * cfg.steer_scale;
  return std::clamp(d, -cfg.steer_max, cfg.steer_max);
}

FollowerConfig apply_speed_model(FollowerConfig c, const LowSpeedModel & low)
{
  if (c.v_max <= low.v_upto) {
    c.lookahead = low.lookahead;
    c.Ld_min = low.lookahead;
    c.Ld_max = low.lookahead;
    c.k_gain = low.k_gain;
    c.steer_scale = low.steer_scale;
    // 곡선 주행 로직은 1.1 에서만: 코너 래치·끊김 회전 끔 (경로가 끊기면 선다), 요레이트 감쇠 끔
    c.k_on = std::numeric_limits<double>::infinity();
    c.lost_turn_max = 0.0;
    c.yaw_damp = 0.0;
  }
  return c;
}

}  // namespace ar_lane_follower
