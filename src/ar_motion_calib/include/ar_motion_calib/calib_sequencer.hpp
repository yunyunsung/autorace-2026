#pragma once

#include <limits>
#include <string>

#include "ar_motion_calib/segment_odom.hpp"

namespace ar_motion_calib
{

// 시험 종류
//   kCircle   : 일정 속도·조향으로 원 주행 → 회전반경 R, 유효 축거
//   kStop     : 직진 후 정지 명령 → 정지거리·정지 시간
//   kStraight : 정해진 거리 직진 → odom 거리 (줄자 실측과 비교)
//   kTurn     : 주차용 회전 (직진 → 조향 → 자이로 목표각에서 조향 풂 → 직진) → 최종 위치 (줄자 실측과 비교)
enum class TestKind { kCircle, kStop, kStraight, kTurn };
TestKind parse_test(const std::string & s);  // "circle" "stop" "straight" "turn", 그 밖은 invalid_argument
std::string to_string(TestKind k);

struct TestParams
{
  TestKind kind = TestKind::kCircle;
  double speed = 0.2;          // [m/s], 음수 = 후진
  double steer = -0.5;         // [rad], + = 왼쪽 (circle, turn)
  double angle_deg = 360.0;    // circle: 측정할 회전량 / turn: 회전 목표
  double skip_deg = 30.0;      // circle: 앞부분 버리는 회전량 (조향·가속 과도 구간)
  double distance = 1.25;      // straight: 주행 거리 / stop: 정지 명령 전 거리 / turn: 회전 전 직진 [m]
  double post_distance = 0.10;  // turn: 회전 뒤 직진 [m]
  double lead_deg = 0.0;       // turn: 목표보다 이만큼 일찍 조향을 풂 (조향 지연 보상) [deg]
  double settle_time = 2.0;    // 시작 전 정지 시간 (자이로 바이어스) [s]
  double still_time = 0.5;     // 끝난 뒤 이 시간 동안 멈춰 있으면 정지로 봄 [s]
  double still_speed = 0.005;  // 정지 판정 속도 [m/s]
  double timeout = 40.0;       // 전체 시간 상한 [s]
};

enum class Phase { kSettle, kRun, kTurn, kPost, kStopping, kDone, kAborted };
std::string to_string(Phase p);

struct CalibCmd
{
  double speed = 0.0;
  double steer = 0.0;
};

struct CalibResult
{
  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  bool ok = false;
  std::string reason;          // 실패 이유 (ok 이면 비어 있음)
  double gyro_bias = 0.0;      // [rad/s]
  // circle (측정 구간 = skip_deg 이후 angle_deg)
  double radius = kNaN;        // 뒷축 중앙 회전반경 = 거리 / 회전각 [m]
  double l_eff = kNaN;         // 유효 축거 = R · tan|steer| [m]
  double mean_speed = kNaN;    // [m/s]
  double yaw_rate = kNaN;      // 부호 있음, 왼쪽 + [rad/s]
  double measured_deg = kNaN;  // 실제 측정한 회전량 [deg]
  // stop / straight / turn
  double dist_at_stop_cmd = kNaN;  // 정지 명령 순간까지 거리 [m]
  double speed_at_stop_cmd = kNaN;  // 정지 명령 순간 속도 [m/s]
  double stop_distance = kNaN;     // 정지 명령 → 완전 정지 거리 [m]
  double stop_time = kNaN;         // 정지 명령 → 완전 정지 시간 [s]
  double total_distance = kNaN;    // 출발 → 완전 정지 거리 [m]
  // turn
  double turn_deg = kNaN;          // 조향 구간 동안 회전 [deg]
  Pose2D final_pose;               // 출발 위치 기준 최종 뒷축 자세 (x 처음 진행 방향, y 왼쪽)
  double final_yaw_deg = kNaN;     // 최종 방향 [deg]
  double bumper_x = kNaN;          // 최종 앞범퍼 중앙 (출발 때 앞범퍼 중앙 기준) [m]
  double bumper_y = kNaN;
};

// 시험 하나를 진행하는 상태 기계 (ROS 없음). 매 주기 센서값을 넣으면 낼 명령을 돌려준다.
// 안전: 센서가 끊기거나 시간이 넘으면 즉시 {0,0} + kAborted.
class CalibSequencer
{
public:
  // front: 뒷축 → 앞범퍼 거리 (최종 앞범퍼 위치 계산용) [m]
  explicit CalibSequencer(TestParams p, double front = 0.26);

  // vx: 바퀴 속도, gz: 자이로 z (바이어스 안 뺀 값), dt [s], sensors_ok: odom·imu 가 최근에 옴
  CalibCmd update(double vx, double gz, double dt, bool sensors_ok);

  Phase phase() const {return phase_;}
  bool finished() const {return phase_ == Phase::kDone || phase_ == Phase::kAborted;}
  const CalibResult & result() const {return res_;}
  const SegmentOdom & odom() const {return odom_;}

private:
  CalibCmd run_cmd() const;
  void abort(const std::string & why);
  void begin_stopping(double vx);
  void finish();

  TestParams p_;
  double front_;
  Phase phase_ = Phase::kSettle;
  SegmentOdom odom_;
  CalibResult res_;
  double t_ = 0.0;            // 시험 시작 후 시간
  double settle_t_ = 0.0;     // 연속 정지(시작 전) 시간
  double bias_sum_ = 0.0;
  int bias_n_ = 0;
  double still_t_ = 0.0;      // 연속 정지 시간
  // circle 측정 창
  bool window_open_ = false;
  double win_s0_ = 0.0, win_yaw0_ = 0.0, win_t0_ = 0.0;
  // turn
  double turn_yaw0_ = 0.0;
  double post_s0_ = 0.0;
  // stop
  double stop_t0_ = 0.0;
};

}  // namespace ar_motion_calib
