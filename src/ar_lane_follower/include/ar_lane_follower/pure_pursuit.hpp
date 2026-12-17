// 경로 → 주행 명령. Pure Pursuit (속도 비례 전방주시) + 코너 래치. ROS 를 모른다.
//
// 경로 → 전방주시점 (Ld = 직전 속도 × lookahead/v_max, Ld_min~Ld_max) → 곡률 κ = k_gain·2y/Ld² → ω = v·κ
// 속도: 인식되는 동안 v_max 그대로 (곡률·신뢰도 감속 없음).
// 코너 래치: 저피치 카메라는 R0.6 코너에서 차로가 시야 밖으로 빠져 경로 곡률이 작게 나온다.
//   - 경로 우회전 곡률이 on_ticks 연속 k_on 이상이면 래치: 곡률을 1/latch_radius 이상(우회전)으로 유지.
//   - 명령이 그보다 완만하거나 경로가 거의 직선·왼쪽(k_straight)이면 off_ticks 연속 뒤 풀림.
//   - 코너에서(래치 중이거나 직전이 우회전) 인식이 hold_time 넘게 끊기면 정지하지 않고 최소 곡률로
//     v_max × v_min_ratio 로 lost_turn_max 까지 돈다.
// 인식 끊김(직선): hold_time 동안 직전 경로(odom 고정)를 따라가고, 그 뒤 정지.
// 요레이트 감쇠: κ 명령에서 yaw_damp·(r/v − κ_path) 를 뺀다. r 은 IMU 로 잰 회전 속도.
//   직선에서 차가 돌고 있으면(흔들림) 반대로 덜어 내고, 곡선을 경로 곡률대로 돌면 0 이라 곡선 조향은 그대로.
// 출력 제한: 가속 a_max, 감속 d_max, |κ| ≤ k_max, 곡률 변화율 dk_max. ω = v·κ 라 가감속 중에도 곡률이 유지된다.
#pragma once

#include <algorithm>

#include <cstdint>
#include <optional>
#include <vector>

#include "ar_lane_follower/pose.hpp"

namespace ar_lane_follower
{

struct FollowerConfig
{
  double v_max, k_gain, steer_scale, lookahead, Ld_min, Ld_max;
  double conf_min, stale_time, hold_time;
  double k_on;
  int on_ticks;
  double latch_radius, k_straight;
  int off_ticks;
  double lost_turn_max, v_min_ratio;
  double a_max, d_max, k_max, dk_max;
  double wheelbase, steer_max;
  double yaw_damp, yaw_damp_v_min;   // 요레이트 감쇠 이득 (0 이면 끔), r/v 를 구할 때 속도 하한 [m/s]
  // 곡선 감속 (11-15): 노드가 미션 진행 거리 s 로 곡선 구간 안이라고 알려 주면 curve_speed 로 (set_curve_zone)
  double curve_speed = 1e9;          // [m/s] (기본: 끔)
  // 곡선 구간 조향 (11-15 19:17 주행: 첫 커브에서 덜 꺾어 바깥으로 이탈). 0 이하면 평소 값
  double curve_Ld = 0.0;             // 전방주시 [m] (고정)
  double curve_k_gain = 0.0;
  double curve_steer_scale = 0.0;
  // 속도 상한(다음 미션 속도로 미리 맞춤) 중 전방주시 가감 [m]. 예 -0.15 (0.3 m/s 로 갈 때 더 가까이)
  double speed_cap_Ld_delta = 0.0;
  // 11-18: 구간별 인식 끊김 처리 (0 이면 끔 = 예전과 같음)
  double curve_conf_min = 0.0;       // 곡선 구간 안에서 받는 경로의 신뢰도 기준 (0 이면 conf_min)
  double curve_lost_radius = 0.0;    // 경로를 잃어도 돌기 구간에서 도는 반경 [m] = 도면 곡선 반경 (0 이면 latch_radius)
  double curve_lost_stale = 0.0;     // 그 구간에서 경로가 이 시간 [s] 넘게 안 오면 바로 그 반경으로 (0 이면 stale_time)
  double straight_lost_dist = 0.0;   // 직선(곡선 구간 밖)에서 경로가 hold_time 넘게 끊기면 이 거리 [m] 까지 직진 유지, 그 뒤 정지
};

// 값은 ar_msgs/LaneFollowerStatus 의 MODE_* 상수와 같다
enum class Mode : uint8_t { kStop = 0, kWait = 1, kTrack = 2, kHold = 3, kLost = 4, kCorner = 5 };

struct Command
{
  double speed = 0.0;       // [m/s]
  double omega = 0.0;       // [rad/s], 왼쪽 +
  Mode mode = Mode::kWait;
  bool has_target = false;  // TRACK·HOLD 일 때만 아래 세 값이 의미 있다
  double lookahead = 0.0;
  double target_x = 0.0, target_y = 0.0;
  bool latched = false;
};

class PurePursuit
{
public:
  explicit PurePursuit(const FollowerConfig & cfg) : cfg_(cfg) {}

  void set_config(const FollowerConfig & cfg) {cfg_ = cfg;}
  const FollowerConfig & config() const {return cfg_;}

  // 새 경로. path_base: 영상 시각 base_link 점. pose_img 가 있으면 world 로 옮겨 고정한다 (지연 보상).
  // conf < conf_min 이면 경로는 버리고 신뢰도만 기억한다. t: 받은 시각 [s]
  void update_path(const std::vector<Point2> & path_base, double conf, const std::optional<Pose2D> & pose_img,
    double t);
  // 제어 한 틱. pose_now: 지금 포즈 (world 고정 경로를 지금 차 기준으로 옮김)
  // yaw_rate: IMU 로 잰 회전 속도 [rad/s], 왼쪽 + (바이어스 보정 뒤). 없으면 감쇠 안 함
  Command step(double t, const std::optional<Pose2D> & pose_now, double dt,
    const std::optional<double> & yaw_rate = std::nullopt);
  // 출발할 때: 속도·곡률 출력을 0 에서 다시 시작
  void reset_motion();
  // 다른 추종기에서 넘겨받을 때: 속도·회전 출력을 이 값에서 이어 간다 (0 부터 다시 가속하지 않음)
  void seed_motion(double speed, double omega);
  // 코너 래치·인식 끊김 회전 상태를 지운다 (미션 경로를 따라가다 차선으로 돌아올 때 옛 래치가 남지 않게)
  void reset_corner();

  bool latched() const {return latched_;}
  // 곡선 구간 안 (미션 진행 거리로 노드가 정함). 조향은 그대로 두고 속도만 curve_speed 로.
  //   speed > 0 이면 그 구간 속도 (11-18 curve_zone_speeds: 구간마다 다르게), 0 이면 curve_speed.
  //   steer_scale > 0 이면 그 구간 조향 배율 (11-18 curve_zone_steer_scales), 0 이면 curve_steer_scale
  //   conf_min > 0 이면 그 구간 신뢰도 기준 (11-18 curve_zone_conf_mins), 0 이면 curve_conf_min
  void set_curve_zone(bool on, double speed = 0.0, double steer_scale = 0.0, double conf_min = 0.0)
  {
    curve_zone_ = on;
    zone_speed_ = speed;
    zone_steer_scale_ = steer_scale;
    zone_conf_min_ = conf_min;
  }
  // 경로를 잃어도 돌기 구간 (11-17, 노드가 curve_lost_turn 으로 정함): 이 안에서 인식이 hold_time 넘게 끊기면
  //   래치·직전 곡률과 상관없이 정지하지 않고 코너 회전(1/latch_radius, v_max × v_min_ratio, lost_turn_max 까지)
  void set_lost_turn_zone(bool on) {lost_turn_zone_ = on;}
  // 11-18 경로가 끊겨도 직진 구간 (lost_straight_zone): 마지막으로 받은 경로를 그 끝 방향으로 곧게 늘여 계속 따라간다.
  //   대회장 bag 4개: 라바콘 뒤 신호등 진입부에서 인지 DA 가 통째로 0 이 돼 경로가 끝까지 안 왔고 차가 섰다
  void set_lost_straight_zone(bool on) {lost_straight_zone_ = on;}
  bool lost_straight_zone() const {return lost_straight_zone_;}
  bool extending() const {return extending_;}
  // 그 구간 안에서 받는 경로의 신뢰도 기준 (11-17, curve_lost_conf_min). 대체 경로(고리 폴백, 0.35)를 '잃음'으로 친다. 0 이면 conf_min 그대로
  void set_lost_conf_min(double c) {lost_conf_min_ = c;}
  bool lost_turn_zone() const {return lost_turn_zone_;}
  // 속도 상한 (다음 미션 속도로 미리 맞춤 등, 노드가 정함). 0 이하면 끔
  void set_speed_cap(double v) {speed_cap_ = v;}
  // 속도 상한 중 전방주시·조향 배율 가감 (노드가 상한 종류마다 정한다. 기본: 전방주시 speed_cap_Ld_delta, 배율 0)
  void set_cap_tuning(double ld_delta, double steer_delta) {cap_ld_delta_ = ld_delta; cap_steer_delta_ = steer_delta;}
  // 상한 중 전방주시 고정값 (0 이면 끔: 위 가감). 곡선 구간 경계에서 전방주시가 튀지 않게 (11-16 갈림길 0.5 m/s)
  void set_cap_ld(double ld) {cap_ld_abs_ = ld;}
  double speed_cap() const {return speed_cap_;}
  // 코너 보조 (11-16, corner_assist.hpp). armed: 경로 우회전 곡률이 on_ticks 연속 k_on 이상이면 붙잡기 시작,
  //   force: 바로 시작. 붙잡기 중에는 1/radius 보다 완만하게 돌지 않고(경로가 더 꺾으면 경로), 선을 놓쳐도 그 곡률로 돈다.
  //   armed 가 꺼지면(노드: 목표 방향 도달) 바로 풀고 평소 추종 (코너 래치는 이때 쓰지 않음)
  void set_assist(bool armed, bool force) {assist_armed_ = armed; assist_force_ = force;}
  void set_assist_params(double k_on, double radius) {assist_k_on_ = k_on; assist_radius_ = radius;}
  bool assist_on() const {return assist_on_;}
  // odom 회전 (11-19, odom_turn.hpp): 값이 있으면 경로·신뢰도·래치를 보지 않고 이 곡률 [1/m] (왼쪽 +) 로 돈다.
  //   속도는 target_speed(), 조향 배율 없이 그 곡률 그대로 (fixed_turn_), 가속·곡률 변화율 제한은 그대로. 노드가 매 틱 준다
  void set_odom_turn(std::optional<double> k) {odom_k_ = k;}
  bool odom_turn() const {return odom_k_.has_value();}
  // 지금 목표 속도 (v_max, 곡선 구간이면 curve_speed, 속도 상한 중 작은 값)
  double target_speed() const
  {
    double v = curve_zone_ ? std::min(cfg_.v_max, zone_speed_ > 0.0 ? zone_speed_ : cfg_.curve_speed) : cfg_.v_max;
    if (speed_cap_ > 0.0) {v = std::min(v, speed_cap_);}
    return v;
  }
  bool curve_zone() const {return curve_zone_;}
  // 지금 쓰는 조향 배율 (곡선 구간이면 curve_steer_scale)
  double steer_scale() const
  {
    if (fixed_turn_) {return 1.0;}   // 정해진 반경으로 도는 중: 배율 없이 그 곡률 그대로 (11-18)
    double base = curve_zone_ && cfg_.curve_steer_scale > 0.0 ? cfg_.curve_steer_scale : cfg_.steer_scale;
    if (curve_zone_ && zone_steer_scale_ > 0.0) {base = zone_steer_scale_;}
    return speed_cap_ > 0.0 ? base + cap_steer_delta_ : base;
  }

private:
  double latch(double k_path, double k);
  Command out(double v, double k, double dt, Mode mode);

  FollowerConfig cfg_;
  std::vector<Point2> path_;      // 마지막 경로 (world 고정이면 world 좌표)
  bool path_world_ = false;
  std::optional<double> path_t_;
  double v_prev_ = 0.0, k_prev_ = 0.0, w_prev_ = 0.0;
  double k_last_ = 0.0;           // 마지막으로 경로가 최신일 때의 경로 곡률
  int on_cnt_ = 0, off_cnt_ = 0;
  bool latched_ = false;
  double lost_turn_ = 0.0;        // 코너에서 인식이 끊긴 뒤 돈 각도 [deg]
  double lost_straight_ = 0.0;    // 직선에서 인식이 끊긴 뒤 직진한 거리 [m]
  bool rejected_ = false;         // 가장 최근에 온 경로를 신뢰도 미달로 버렸다
  bool fixed_turn_ = false;       // 이번 틱 출력이 정해진 반경 회전 (curve_lost_radius): 조향 배율을 곱하지 않는다
  bool curve_zone_ = false;        // 곡선 구간 안
  double zone_speed_ = 0.0;        // 그 구간 속도 [m/s] (0 이면 curve_speed)
  double zone_steer_scale_ = 0.0;  // 그 구간 조향 배율 (0 이면 curve_steer_scale)
  double zone_conf_min_ = 0.0;     // 그 구간 신뢰도 기준 (0 이면 curve_conf_min)
  bool lost_turn_zone_ = false;    // 경로를 잃어도 돌기 구간 안 (curve_lost_turn)
  bool lost_straight_zone_ = false;   // 경로가 끊겨도 직진 구간 안
  bool extending_ = false;            // 지금 늘인 경로로 가는 중 (로그용)
  double lost_conf_min_ = 0.0;     // 그 구간 안 신뢰도 기준 (0 이면 conf_min)
  double speed_cap_ = 0.0;        // 속도 상한 [m/s] (0 이하면 끔)
  double cap_ld_delta_ = 0.0, cap_steer_delta_ = 0.0;   // 상한 중 전방주시·조향 배율 가감
  double cap_ld_abs_ = 0.0;                             // 상한 중 전방주시 고정값 (0 = 끔)
  // 코너 보조 (corner_assist.hpp): 노드가 매 틱 armed·force 를 알려 준다
  bool assist_armed_ = false, assist_force_ = false, assist_on_ = false;
  int assist_cnt_ = 0;
  double assist_k_on_ = 0.3, assist_radius_ = 0.56;
  std::optional<double> odom_k_;   // odom 회전 곡률 (없으면 평소 추종)
};

// (v, ω) → 차로 보내는 조향각 [rad], 왼쪽 +. atan(wheelbase·ω/v) × steer_scale 를 ±steer_max 로 자름. 정지 중 0
double steering_angle(double speed, double omega, const FollowerConfig & cfg);

// 속도별 조향 모델 (#28). 노드를 시작할 때 설정 속도(v_max)로 값 묶음을 고른다.
// - v_max ≤ v_upto (0.2·0.3·0.8): 라바콘(ar_cones) 실차 값. 전방주시 고정, 이득, 배율을 바꾸고
//   곡선 주행 로직(코너 래치·끊김 회전·요레이트 감쇠)은 끈다. 곡선은 1.1 에서만 달리고, 저속 곡선 미션
//   (M8 라바콘·M7 3차선)은 이 로직 없이 ar_path_tracker 로 실차 통과했다. 경로가 끊기면 선다.
// - 그보다 빠르면 (평소 주행 1.1): FollowerConfig 그대로 (lane-driving 실차 값).
struct LowSpeedModel
{
  double v_upto = 0.8;        // 이 속도 이하면 저속 값 [m/s]
  double lookahead = 0.4;     // 전방주시 [m] (고정: Ld_min = Ld_max = 이 값)
  double k_gain = 1.0;
  double steer_scale = 1.6;
};
FollowerConfig apply_speed_model(FollowerConfig c, const LowSpeedModel & low);

}  // namespace ar_lane_follower
