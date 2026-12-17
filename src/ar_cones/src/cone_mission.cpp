#include "ar_cones/cone_mission.hpp"

#include <algorithm>
#include <cmath>

namespace ar_cones
{

using ar_path_tracker::PathOptions;
using ar_path_tracker::Point2;

namespace
{
constexpr double kStraightLen = 3.0;   // 직진 경로 길이 [m] (끝 너머는 연장되므로 길이는 의미 없음)
}  // namespace

ConeMission::ConeMission(uint8_t my_id, double speed, const MidlineConfig & mcfg, const TrackerConfig & tcfg)
: my_id_(my_id), speed_(speed), mcfg_(mcfg), tracker_(tcfg) {}

void ConeMission::set_config(double speed, const MidlineConfig & mcfg, const TrackerConfig & tcfg)
{
  speed_ = speed;
  mcfg_ = mcfg;
  tracker_.set_config(tcfg);
}

void ConeMission::reset()
{
  tracker_.clear();
  tracker_.reset_motion();
  phase_ = Phase::kIdle;
  entry_pose_.reset();
  coast_pose_.reset();
  seen_ = false;
  last_path_.clear();
  cmd_hist_.clear();
  width_ = 0.0;
}

void ConeMission::on_state(uint8_t mission_id, bool driving, double entry_speed)
{
  const bool now = mission_id == my_id_ && driving;
  if (now != active_) {
    reset();
    if (now) {
      phase_ = Phase::kApproach;
      // 11-16: 0 에서 다시 가속하면 갈림길에서 0.5 m/s 로 오던 차가 입구에서 0.09 까지 떨어졌다가 1.25 s 걸려 0.8 이 됐다
      //   (라바콘 시작이 늦어 보임). 지금 바퀴 속도에서 이어 간다
      tracker_.seed_motion(std::max(0.0, entry_speed), 0.0);
    }
  }
  active_ = now;
}

// from 포즈의 방향으로 직진 (world 고정). 포즈가 없으면 지금 차 방향 (차 기준)
void ConeMission::straight(const std::optional<Pose2D> & from, double t)
{
  PathOptions opt;
  opt.stop_at_end = false;
  opt.speed = speed_;
  if (from) {
    tracker_.set_world_path({from->to_world({0.0, 0.0}), from->to_world({kStraightLen, 0.0})}, t, opt);
  } else {
    tracker_.set_path({{0.0, 0.0}, {kStraightLen, 0.0}}, std::nullopt, t, opt);
  }
}

Midline ConeMission::on_scan(const std::vector<Pt> & raw, const std::optional<Pose2D> & pose, double t)
{
  Midline m = plan_midline(raw, mcfg_, last_path_, width_);
  if (m.width > 0.0) {width_ = width_ > 0.0 ? 0.7 * width_ + 0.3 * m.width : m.width;}
  last_path_ = m.path;   // 다음 스캔 평활화용 (base_link 기준 근사; 저속·고프레임이라 충분)
  if (!active_) {return m;}
  if (pose && !entry_pose_) {entry_pose_ = pose;}

  if (!m.path.empty()) {
    seen_ = true;
    coast_pose_.reset();
    std::vector<Point2> pb;
    pb.reserve(m.path.size());
    for (const auto & p : m.path) {pb.push_back({p.x, p.y});}
    PathOptions opt;
    opt.stop_at_end = false;
    opt.speed = speed_;
    tracker_.set_path(pb, pose, t, opt);
    phase_ = Phase::kTrack;
    return m;
  }
  if (seen_) {
    if (phase_ != Phase::kCoast) {coast_pose_ = pose;}   // 점이 없어진 순간의 방향
    phase_ = Phase::kCoast;
    straight(coast_pose_, t);
    return m;
  }
  phase_ = Phase::kApproach;
  straight(entry_pose_, t);
  return m;
}

MissionOutput ConeMission::step(double t, const std::optional<Pose2D> & pose_now, double dt)
{
  MissionOutput out;
  if (!active_) {return out;}
  out.active = true;
  out.phase = phase_;
  // 지연 보정: 아직 바퀴에 닿지 않은 최근 delay 초의 명령으로 차를 앞으로 굴린 포즈에서 목표점을 고른다.
  // 실제 조향 = 명령 / steer_scale 로 본다 (steer_scale 은 차가 덜 꺾이는 만큼의 배율). delay 0 이면 예전과 같다
  std::optional<Pose2D> pose = pose_now;
  if (pose && delay_ > 0.0) {
    const auto & tc = tracker_.config();
    const double scale = tc.steer_scale > 1e-6 ? tc.steer_scale : 1.0;
    for (const auto & c : cmd_hist_) {
      pose->x += c.first * std::cos(pose->yaw) * dt;
      pose->y += c.first * std::sin(pose->yaw) * dt;
      pose->yaw += c.first * std::tan(c.second / scale) / tc.wheelbase * dt;
    }
  }
  out.cmd = tracker_.step(t, pose, dt);
  const size_t n = static_cast<size_t>(std::lround(delay_ / std::max(dt, 1e-3)));
  cmd_hist_.push_back({out.cmd.speed, out.cmd.steering_angle});
  while (cmd_hist_.size() > n) {cmd_hist_.pop_front();}
  return out;
}

}  // namespace ar_cones
