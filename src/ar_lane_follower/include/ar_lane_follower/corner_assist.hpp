// 코너 보조 (11-16): 갈림길 합류 뒤 우코너·라바콘 뒤 우코너. ROS 를 모른다.
//
// 두 코너는 반지름(중심선 약 0.54 m)이 차 최소 회전 반지름과 거의 같아 늦게 꺾으면 따라잡지 못한다. 코너 안에서는
//   카메라가 매트 끝을 봐 차선 경로가 직진으로 나오고(03:02 bag), 1.1 코너 래치 기준(k_on)에도 못 미쳤다.
// 그래서 "어디서부터"는 거리, "언제 시작"은 경로, "언제 끝"은 IMU 방향으로 정한다.
//   1. 시작(start): 기준 거리와 목표 방향을 기억한다.
//   2. 기준 거리에서 open 만큼 가기 전: 아무것도 안 함 (A 길 합류 사선의 우회전에 걸리지 않게).
//   3. open 이후: armed. 차선 추종기가 약한 우회전 요구(assist_k_on)에도 붙잡기를 시작한다.
//   4. late 이후: force. 요구가 없어도 바로 붙잡기 시작 (allow_force 일 때만).
//   5. 붙잡기 중에는 최소 회전 반지름 이하로 돌고, 선을 놓쳐도 계속 돈다 (PurePursuit).
//   6. 목표 방향에 닿거나(남은 회전 ≤ 0) late + give_up 을 지나면 끝. 한 번 끝나면 다시 start 할 때까지 안 켠다.
#pragma once

#include <string>

#include "ar_lane_follower/pose.hpp"

namespace ar_lane_follower
{

struct CornerAssistConfig
{
  double open = 0.0;     // 기준 뒤 이 거리부터 경로 요구로 시작 [m]
  double late = 0.0;     // 기준 뒤 이 거리까지 요구가 없으면 바로 시작 [m]
  double give_up = 2.0;  // late 뒤 이만큼 더 가도 목표 방향에 못 닿으면 그만 [m]
};

class CornerAssist
{
public:
  struct Out
  {
    bool armed = false;  // 경로 요구로 붙잡기 시작해도 됨
    bool force = false;  // 지금 바로 붙잡기 시작
  };

  explicit CornerAssist(const CornerAssistConfig & cfg = {}) : cfg_(cfg) {}

  // dist0: 기준 시점 누적 주행 거리 [m], target_yaw: 끝낼 방향 [rad], allow_force: late 강제 시작 허용
  void start(double dist0, double target_yaw, bool allow_force)
  {
    active_ = true;
    d0_ = dist0;
    target_ = target_yaw;
    allow_force_ = allow_force;
    why_.clear();
  }
  void stop(const std::string & why)
  {
    if (active_) {why_ = why;}
    active_ = false;
  }
  bool active() const {return active_;}
  // 마지막으로 끝난 이유 (로그용)
  const std::string & why() const {return why_;}
  double traveled(double dist) const {return dist - d0_;}
  // 남은 우회전 [rad] (+ 면 아직 더 돌아야)
  double remaining(double yaw) const {return wrap(yaw - target_);}

  Out update(double dist, double yaw)
  {
    Out o;
    if (!active_) {return o;}
    const double d = dist - d0_;
    if (d >= cfg_.open && remaining(yaw) <= 0.0) {
      stop("목표 방향");
      return o;
    }
    if (d >= cfg_.late + cfg_.give_up) {
      stop("거리 초과");
      return o;
    }
    o.armed = d >= cfg_.open;
    o.force = allow_force_ && d >= cfg_.late;
    return o;
  }

private:
  CornerAssistConfig cfg_;
  bool active_ = false, allow_force_ = false;
  double d0_ = 0.0, target_ = 0.0;
  std::string why_;
};

}  // namespace ar_lane_follower
