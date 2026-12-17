#pragma once

#include <vector>

namespace ar_lane_follower
{

// 직접 운전 미션(미션 노드가 /limo/ack_cmd 를 직접 정하는 M4 주차·M7 3차선·M8 라바콘) → 차선 주행 전환 (ROS 없음).
//
// 미션 중에도 차선 추종기는 뒤에서 혼자 계산해, 미션이 끝나는 순간 엉뚱한 속도·조향이 넘어갔다 (11-15 22:12·22:17 bag:
// 조향 +0.5 → −0.4, 0.3 → 0.81 m/s, 또는 거의 섰다가 재출발). 미션 매니저가 그 미션을 끝낸 순간부터 '전환 구간':
// - 출발점: 속도 = 실제 바퀴 속도(미션 노드가 끝날 때 보내는 정지 0 이 아니라), 조향 = 최근 cmd_max_age 안에서
//   차가 움직이던(|속도| > moving_speed) 마지막 최종 명령. 후진이면 속도 0, 오래됐으면 조향 0
// - 속도: 출발 속도에서 accel 로만 올린다 (차선 출력보다 크게는 안 냄). 차선 쪽이 줄이면(정지·차선 잃음) 바로 따른다
// - 조향: duration 동안 출발 조향 → 차선 조향으로 선형으로 섞는다
// - duration = clamp(|v_goal − 출발 속도| / accel, t_min, t_max)
// - 다시 직접 운전 미션에 들어가거나 주행이 멈추면 취소
struct HandoffConfig
{
  std::vector<int> direct_missions{4, 7, 8};
  double accel = 0.4;           // 전환 가속도 [m/s²]
  double t_min = 0.5, t_max = 2.0;   // 조향 섞는 시간 범위 [s]
  double cmd_max_age = 0.5;     // 출발 조향으로 쓸 최종 명령의 최대 나이 [s]
  double moving_speed = 0.05;   // 이 속도 이상인 명령만 '움직이던 명령' [m/s]
};

struct HandoffStart
{
  double v = 0.0;      // [m/s]
  double steer = 0.0;  // [rad]
};

class MissionHandoff
{
public:
  explicit MissionHandoff(const HandoffConfig & cfg) : cfg_(cfg) {}
  // 차에 들어간 최종 명령 (/limo/ack_cmd)
  void on_final_cmd(double t, double speed, double steer);
  // 실제 바퀴 속도 (odom)
  void on_speed(double v) {speed_ = v;}
  // 미션 상태 (20 Hz). 직접 운전 미션에서 나와 주행 중인 미션으로 바뀌면 전환을 시작하고 true
  // (그때 차선 추종기를 start() 로 다시 맞춘다). v_goal = 차선 추종기 목표 속도 (전환 시간 계산)
  bool on_mission(double t, int mission_id, bool driving, double v_goal);
  bool active(double t) const;
  HandoffStart start() const {return start_;}
  // 차선 출력(speed, steer)을 전환 구간이면 고친다
  void apply(double t, double & speed, double & steer);
  void cancel() {active_ = false;}
  double duration() const {return duration_;}

private:
  bool is_direct(int id) const;

  HandoffConfig cfg_;
  HandoffStart start_;
  double duration_ = 0.0;
  double t0_ = 0.0;
  bool active_ = false;
  int last_mission_ = -1;
  double speed_ = 0.0;
  bool have_moving_ = false;
  double moving_t_ = 0.0, moving_steer_ = 0.0;   // 마지막으로 움직이던 최종 명령
};

}  // namespace ar_lane_follower
