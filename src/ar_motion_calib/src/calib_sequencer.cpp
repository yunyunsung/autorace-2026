#include "ar_motion_calib/calib_sequencer.hpp"

#include <cmath>
#include <stdexcept>

namespace ar_motion_calib
{
namespace
{
const double kPi = std::acos(-1.0);
double deg2rad(double d) {return d * kPi / 180.0;}
double rad2deg(double r) {return r * 180.0 / kPi;}
}  // namespace

TestKind parse_test(const std::string & s)
{
  if (s == "circle") {return TestKind::kCircle;}
  if (s == "stop") {return TestKind::kStop;}
  if (s == "straight") {return TestKind::kStraight;}
  if (s == "turn") {return TestKind::kTurn;}
  throw std::invalid_argument("unknown test '" + s + "' (circle | stop | straight | turn)");
}

std::string to_string(TestKind k)
{
  switch (k) {
    case TestKind::kCircle: return "circle";
    case TestKind::kStop: return "stop";
    case TestKind::kStraight: return "straight";
    case TestKind::kTurn: return "turn";
  }
  return "?";
}

std::string to_string(Phase p)
{
  switch (p) {
    case Phase::kSettle: return "settle";
    case Phase::kRun: return "run";
    case Phase::kTurn: return "turn";
    case Phase::kPost: return "post";
    case Phase::kStopping: return "stopping";
    case Phase::kDone: return "done";
    case Phase::kAborted: return "aborted";
  }
  return "?";
}

CalibSequencer::CalibSequencer(TestParams p, double front)
: p_(p), front_(front) {}

CalibCmd CalibSequencer::run_cmd() const
{
  // circle 은 처음부터 조향, 나머지는 직진
  return CalibCmd{p_.speed, p_.kind == TestKind::kCircle ? p_.steer : 0.0};
}

void CalibSequencer::abort(const std::string & why)
{
  res_.ok = false;
  res_.reason = why;
  res_.final_pose = odom_.pose();
  phase_ = Phase::kAborted;
}

void CalibSequencer::begin_stopping(double vx)
{
  res_.dist_at_stop_cmd = odom_.path_length();
  res_.speed_at_stop_cmd = vx;
  stop_t0_ = t_;
  still_t_ = 0.0;
  phase_ = Phase::kStopping;
}

void CalibSequencer::finish()
{
  const double s = odom_.path_length();
  if (std::isfinite(res_.dist_at_stop_cmd)) {
    res_.stop_distance = s - res_.dist_at_stop_cmd;
    res_.stop_time = (t_ - still_t_) - stop_t0_;   // 멈추기 시작한 순간까지
  }
  res_.total_distance = s;
  const Pose2D & q = odom_.pose();
  res_.final_pose = q;
  res_.final_yaw_deg = rad2deg(q.yaw);
  if (p_.kind == TestKind::kTurn) {
    res_.turn_deg = rad2deg(q.yaw - turn_yaw0_);
  }
  // 앞범퍼 중앙: 출발 때 앞범퍼 (front, 0) 기준
  res_.bumper_x = q.x + front_ * std::cos(q.yaw) - front_;
  res_.bumper_y = q.y + front_ * std::sin(q.yaw);
  res_.ok = true;
  phase_ = Phase::kDone;
}

CalibCmd CalibSequencer::update(double vx, double gz_raw, double dt, bool sensors_ok)
{
  if (finished()) {
    return CalibCmd{};
  }
  if (dt > 0.0 && dt < 1.0) {
    t_ += dt;
  }
  if (t_ > p_.timeout) {
    abort("timeout " + std::to_string(p_.timeout) + " s in phase " + to_string(phase_));
    return CalibCmd{};
  }

  // 시작 전: 센서가 오고 차가 멈춰 있는 동안 자이로 평균을 바이어스로
  if (phase_ == Phase::kSettle) {
    if (!sensors_ok || std::abs(vx) > p_.still_speed) {
      bias_sum_ = 0.0;
      bias_n_ = 0;
      settle_t_ = 0.0;
      return CalibCmd{};
    }
    bias_sum_ += gz_raw;
    ++bias_n_;
    settle_t_ += dt;
    if (settle_t_ >= p_.settle_time) {
      res_.gyro_bias = bias_sum_ / bias_n_;
      odom_.reset();
      phase_ = Phase::kRun;
    }
    return CalibCmd{};
  }

  if (!sensors_ok) {
    abort("sensor timeout (odom/imu) in phase " + to_string(phase_));
    return CalibCmd{};
  }
  odom_.update(vx, gz_raw - res_.gyro_bias, dt);
  const double s = odom_.path_length();
  const double yaw = odom_.yaw_change();

  switch (phase_) {
    case Phase::kRun:
      if (p_.kind == TestKind::kCircle) {
        if (!window_open_ && std::abs(yaw) >= deg2rad(p_.skip_deg)) {
          window_open_ = true;
          win_s0_ = s;
          win_yaw0_ = yaw;
          win_t0_ = t_;
        }
        if (window_open_ && std::abs(yaw - win_yaw0_) >= deg2rad(p_.angle_deg)) {
          const double ds = s - win_s0_;
          const double dyaw = yaw - win_yaw0_;
          const double dtw = t_ - win_t0_;
          res_.radius = ds / std::abs(dyaw);
          res_.l_eff = res_.radius * std::tan(std::abs(p_.steer));
          res_.mean_speed = ds / dtw;
          res_.yaw_rate = dyaw / dtw;
          res_.measured_deg = rad2deg(std::abs(dyaw));
          begin_stopping(vx);
          return CalibCmd{};
        }
      } else if (p_.kind == TestKind::kTurn) {
        if (s >= p_.distance) {
          phase_ = Phase::kTurn;
          turn_yaw0_ = yaw;
          return CalibCmd{p_.speed, p_.steer};
        }
      } else if (s >= p_.distance) {   // straight, stop
        begin_stopping(vx);
        return CalibCmd{};
      }
      return run_cmd();

    case Phase::kTurn:
      if (std::abs(yaw - turn_yaw0_) >= deg2rad(p_.angle_deg - p_.lead_deg)) {
        phase_ = Phase::kPost;
        post_s0_ = s;
        return CalibCmd{p_.speed, 0.0};
      }
      return CalibCmd{p_.speed, p_.steer};

    case Phase::kPost:
      if (s - post_s0_ >= p_.post_distance) {
        begin_stopping(vx);
        return CalibCmd{};
      }
      return CalibCmd{p_.speed, 0.0};

    case Phase::kStopping:
      still_t_ = std::abs(vx) < p_.still_speed ? still_t_ + dt : 0.0;
      if (still_t_ >= p_.still_time) {
        finish();
      }
      return CalibCmd{};

    default:
      return CalibCmd{};
  }
}

}  // namespace ar_motion_calib
