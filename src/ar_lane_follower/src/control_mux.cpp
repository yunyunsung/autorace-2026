#include "ar_lane_follower/control_mux.hpp"

#include <algorithm>
#include <cmath>

namespace ar_lane_follower
{

namespace apt = ar_path_tracker;

namespace
{
apt::Pose2D to_apt(const Pose2D & p) {return apt::Pose2D{p.x, p.y, p.yaw};}

Mode mode_of(apt::TrackerState s)
{
  switch (s) {
    case apt::TrackerState::kIdle: return Mode::kWait;
    case apt::TrackerState::kTracking: return Mode::kTrack;
    case apt::TrackerState::kArriving: return Mode::kTrack;
    case apt::TrackerState::kReached: return Mode::kStop;
    case apt::TrackerState::kStale: return Mode::kLost;
  }
  return Mode::kWait;
}
}  // namespace

ControlMux::ControlMux(
  const FollowerConfig & lane_cfg, const std::map<std::string, apt::TrackerConfig> & profiles, const MuxConfig & cfg)
: lane_(lane_cfg), cfg_(cfg)
{
  for (const auto & kv : profiles) {trackers_.emplace(kv.first, apt::PathTracker(kv.second));}
}

void ControlMux::on_plan(const PlanInput & in, const std::optional<Pose2D> & pose_img, double t)
{
  if (in.profile != PlanInput::kMission) {
    if (mission_) {
      // 미션 → 차선: 직전 출력에서 이어받고 옛 래치를 지운다
      const FollowerConfig & c = lane_.config();
      const double omega = v_out_ * std::tan(steer_out_ / lane_.steer_scale()) / c.wheelbase;
      lane_.reset_corner();
      lane_.seed_motion(v_out_, omega);
      mission_ = false;
      active_.clear();
    }
    lane_.update_path(in.pts, in.conf, pose_img, t);
    return;
  }
  const auto it = trackers_.find(in.profile_name);
  if (it == trackers_.end()) {
    ++unknown_;   // 설정에 없는 프로파일: 따라가지 않는다
    return;
  }
  apt::PathTracker & tr = it->second;
  if (!mission_ || active_ != in.profile_name) {
    tr.seed_motion(v_out_, steer_out_);   // 차선(또는 다른 미션) → 이 미션: 직전 출력에서 이어받음
    mission_ = true;
    active_ = in.profile_name;
  }
  std::vector<apt::Point2> pts;
  pts.reserve(in.pts.size());
  for (const auto & p : in.pts) {pts.push_back({p.x, p.y});}
  const apt::PathOptions opt{false, in.stop_at_end, in.speed};
  if (in.world) {
    tr.set_world_path(pts, t, opt);
  } else {
    tr.set_path(pts, pose_img ? std::optional<apt::Pose2D>(to_apt(*pose_img)) : std::nullopt, t, opt);
  }
}

void ControlMux::set_stop(bool on, double t)
{
  stop_ = on;
  stop_t_ = t;
}

void ControlMux::set_slow(bool on, double t)
{
  slow_ = on;
  slow_t_ = t;
}

void ControlMux::on_mission(uint8_t id, double t)
{
  state_t_ = t;
  if (mission_id_ && *mission_id_ != id) {   // 앞 미션이 걸어 둔 정지·서행을 남기지 않는다
    stop_ = false;
    slow_ = false;
  }
  mission_id_ = id;
}

bool ControlMux::fresh(bool on, double t_set, double t) const
{
  return on && t - t_set <= cfg_.flag_timeout;
}

MuxOutput ControlMux::step(
  double t, const std::optional<Pose2D> & pose_now, double dt, const std::optional<double> & yaw_rate)
{
  MuxOutput o;
  // 미션 매니저 끊김: 출발·정지를 정하는 쪽이 없으니 매 틱 0. 다시 오면 0 부터 다시 가속하도록 출력도 지운다
  if (state_t_ && t - *state_t_ > cfg_.state_timeout) {
    reset_motion();
    o.cmd.mode = Mode::kStop;
    o.mission = mission_;
    o.state_lost = true;
    return o;
  }
  double d_max;
  if (mission_) {
    apt::PathTracker & tr = trackers_.at(active_);
    const apt::TrackerOutput r =
      tr.step(t, pose_now ? std::optional<apt::Pose2D>(to_apt(*pose_now)) : std::nullopt, dt);
    o.speed = r.speed;
    o.steering_angle = r.steering_angle;
    o.cmd.speed = r.speed;
    o.cmd.mode = mode_of(r.state);
    o.mission = true;
    d_max = tr.config().d_max;
  } else {
    o.cmd = lane_.step(t, pose_now, dt, yaw_rate);
    o.speed = o.cmd.speed;
    FollowerConfig sc = lane_.config();
    sc.steer_scale = lane_.steer_scale();   // 곡선 구간이면 곡선 배율
    o.steering_angle = steering_angle(o.cmd.speed, o.cmd.omega, sc);
    d_max = lane_.config().d_max;
  }
  // 출력단: stop·slow 상한. 걸려 있을 때만 줄이고, 줄이는 것은 d_max 안에서 (추종기 출력보다 크게는 안 냄).
  // 상한이 없으면 추종기 출력을 그대로 낸다 (풀리는 틱부터 예전 cmd_switch 상한이 사라질 때와 같은 차선 출력)
  o.stop = fresh(stop_, stop_t_, t);
  o.slow = fresh(slow_, slow_t_, t);
  if (o.stop || o.slow) {
    const double cap = o.stop ? 0.0 : cfg_.slow_speed;
    o.speed = std::min(o.speed, std::max(cap, v_out_ - d_max * dt));
  }
  v_out_ = o.speed;
  steer_out_ = o.steering_angle;
  return o;
}

const apt::TrackerConfig * ControlMux::profile_config(const std::string & name) const
{
  const auto it = trackers_.find(name);
  return it == trackers_.end() ? nullptr : &it->second.config();
}

bool ControlMux::set_profile_config(const std::string & name, const apt::TrackerConfig & cfg)
{
  const auto it = trackers_.find(name);
  if (it == trackers_.end()) {return false;}
  it->second.set_config(cfg);
  return true;
}

void ControlMux::reset_motion()
{
  lane_.reset_motion();
  for (auto & kv : trackers_) {kv.second.reset_motion();}
  v_out_ = 0.0;
  steer_out_ = 0.0;
}

}  // namespace ar_lane_follower
