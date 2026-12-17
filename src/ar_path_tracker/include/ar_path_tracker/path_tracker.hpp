// 미션 공통 조향: 경로(점 목록) → 속도·조향각. 3차선 회피, 라바콘, 주차가 같이 쓴다. ROS 를 모른다.
//
// 쓰는 법 (미션 노드 안에서)
//   PathTracker tr(cfg);
//   tr.set_path(점들, 점들을 만든 순간의 odom 포즈, 지금 시각, {reverse, stop_at_end, speed});   // 경로가 새로 나올 때마다
//   TrackerOutput o = tr.step(지금 시각, 지금 odom 포즈, dt);    // 제어 주기마다
//   AckermannDrive.speed = o.speed, steering_angle = o.steering_angle  →  /ar/cmd/<미션 이름>
//
// 동작
// - Pure Pursuit (뒷바퀴 축 기준). 경로 위 내 위치(투영점)부터 경로를 따라가며 거리 lookahead 인 점을 목표로,
//   곡률 κ = k_gain·2y/(x²+y²), 조향각 δ = atan(wheelbase·κ) × steer_scale. 후진도 같은 식 (목표점이 차 뒤에 있음).
//   기본값은 차선 추종 0.4m/s 실차 튜닝값 (ar_lane_follower YAML: Ld 0.80, k_gain 2.9, steer_scale 1.4).
// - 경로 끝 너머는 마지막 선분을 연장해 목표점을 잡는다 → 끝에서 경로 방향으로 차가 정렬된다 (주차).
// - 속도: 기본 speed (0.4). stop_at_end 면 남은 거리 d 에서 √(2·goal_decel·d) 이하로 줄이고 goal_tol 안에서 정지.
// - 경로를 odom 포즈와 함께 주면 world(odom) 에 고정해, 인식이 느려도 차가 움직인 만큼 옮겨서 쓴다.
//   포즈 없이 주면 차 기준 경로로 그대로 쓴다 (매 틱 새 경로를 주는 라바콘처럼).
// - 경로가 path_timeout 넘게 갱신되지 않으면 정지 (stop_at_end 경로는 끝까지 한 번 주면 되므로 예외).
// - 출력 제한: 가속 a_max, 감속 d_max, 조향각 ±steer_max, 조향각 변화율 steer_rate. 전진↔후진 전환은 0 을 거친다.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace ar_path_tracker
{

struct Point2
{
  double x = 0.0, y = 0.0;
};

// base_link: x 전방, y 왼쪽, yaw CCW +. world: /odom 프레임
struct Pose2D
{
  double x = 0.0, y = 0.0, yaw = 0.0;

  Point2 to_world(const Point2 & p) const;   // base → world
  Point2 to_base(const Point2 & p) const;    // world → base
};

struct TrackerConfig
{
  double speed = 0.4;         // 기본 주행 속도 [m/s] (경로마다 PathOptions::speed 로 바꿀 수 있음)
  double lookahead = 0.80;    // 전방주시 거리 [m] (차선 추종 v 0.4 실차값 Ld_min 0.80)
  double k_gain = 2.9;        // 조향 이득: κ = k_gain·2y/Ld² (차선 추종 v 0.4 실차값). 덜 꺾으면 ↑, 흔들리면 ↓
  double wheelbase = 0.20;    // [m] limo_base 드라이버 값
  double steer_scale = 1.4;   // 차로 보내는 조향각 배율 (차선 추종 실차값)
  double steer_max = 0.50;    // 조향각 한계 [rad] (드라이버 0.42×1.215 = 0.51 바로 안쪽)
  double steer_rate = 1.6;    // 조향각 변화율 한계 [rad/s] (차선 추종 dk_max 8.0 × wheelbase 와 같은 크기)
  double a_max = 0.6;         // 가속 [m/s²]
  double d_max = 1.5;         // 감속 [m/s²] (정지 경로·정지 명령)
  double goal_decel = 0.5;    // 경로 끝 정지용 감속 [m/s²]. 작을수록 일찍 줄여 정밀하게 선다
  double goal_tol = 0.03;     // 경로 끝 도착 판정 [m]
  double path_timeout = 0.5;  // 이 시간 [s] 넘게 새 경로가 없으면 정지 (stop_at_end 경로는 제외)
};

struct PathOptions
{
  bool reverse = false;       // true: 후진으로 따라감 (경로는 차 뒤쪽으로 이어진다)
  bool stop_at_end = true;    // true: 끝에서 정지·완료. false: 계속 갱신되는 경로 (라바콘), 끝 너머는 연장선
  double speed = 0.0;         // 이 경로의 속도 [m/s], 0 이면 config.speed
};

enum class TrackerState : uint8_t
{
  kIdle = 0,       // 경로 없음 → 정지
  kTracking = 1,   // 따라가는 중
  kArriving = 2,   // 경로 끝 앞에서 감속 중
  kReached = 3,    // 경로 끝 도착 → 정지 (새 경로를 줄 때까지 유지)
  kStale = 4,      // 경로가 끊김 → 정지
};

struct TrackerOutput
{
  double speed = 0.0;            // [m/s], 후진은 음수. AckermannDrive.speed 에 그대로
  double steering_angle = 0.0;   // [rad], 왼쪽 +. AckermannDrive.steering_angle 에 그대로
  TrackerState state = TrackerState::kIdle;
  double curvature = 0.0;        // 명령 곡률 [1/m] = k_gain × 목표점 원 곡률, 왼쪽 + (배율·제한 전)
  double remaining = 0.0;        // 투영점부터 경로 끝까지 경로 길이 [m]
  double cross_track = 0.0;      // 경로에서 차(뒷바퀴 축)까지 횡오차 [m], 경로 왼쪽에 있으면 +
  double heading_error = 0.0;    // 진행 방향 − 경로 방향 [rad], 왼쪽으로 틀어져 있으면 +
  Point2 target;                 // 목표점 (지금 차 기준) [m]
};

// ── 가장 단순한 공통 함수 (경로 없이 점 하나만 있을 때) ──
// 차 기준 점 (x, y) 를 지나는 원의 곡률 [1/m] (이득 없는 기하값). 왼쪽 +
double curvature_to_point(const Point2 & p);
// 곡률 → 차로 보내는 조향각 [rad]. atan(wheelbase·κ) × steer_scale 을 ±steer_max 로 자름
double steering_from_curvature(double curvature, const TrackerConfig & cfg);
// 점 하나를 향하는 조향각 [rad]: steering_from_curvature(k_gain × curvature_to_point(p))
double steer_to_point(const Point2 & p, const TrackerConfig & cfg);

class PathTracker
{
public:
  explicit PathTracker(const TrackerConfig & cfg = TrackerConfig()) : cfg_(cfg) {}

  void set_config(const TrackerConfig & cfg) {cfg_ = cfg;}
  const TrackerConfig & config() const {return cfg_;}

  // 새 경로 (점 2개 이상, 진행 순서대로). path_base: 차 기준 좌표.
  // pose_at_path: 이 경로를 만든 순간(카메라·라이다 시각)의 odom 포즈. 있으면 world 에 고정한다. t: 지금 시각 [s]
  // 진행 정도는 새 경로마다 처음부터 다시 잡는다. 점이 2개 미만이면 경로를 지운다
  void set_path(const std::vector<Point2> & path_base, const std::optional<Pose2D> & pose_at_path, double t,
    const PathOptions & opt = PathOptions());
  // world(odom) 좌표 경로를 바로 줄 때 (주차처럼 미리 계획한 경로)
  void set_world_path(const std::vector<Point2> & path_world, double t, const PathOptions & opt = PathOptions());
  // 경로를 지운다 → 감속 정지
  void clear();
  // 제어 한 틱. pose_now: 지금 odom 포즈 (world 경로면 꼭 필요, 없으면 정지)
  TrackerOutput step(double t, const std::optional<Pose2D> & pose_now, double dt);
  // 출력 속도·조향을 0 에서 다시 시작 (미션 시작할 때, 사람이 차를 옮긴 뒤)
  void reset_motion();
  // 출력 속도·조향을 이 값에서 이어 간다 (다른 추종기에서 넘겨받을 때. 급정지·급조향 없이 변화율 제한 안에서 바뀜)
  void seed_motion(double speed, double steering_angle);

  bool has_path() const {return path_.size() >= 2;}
  bool reached() const {return reached_;}

private:
  TrackerOutput finish(TrackerOutput o, double v_target, double steer_target, double dt);

  TrackerConfig cfg_;
  std::vector<Point2> path_;     // world 고정이면 world, 아니면 차 기준
  bool path_world_ = false;
  PathOptions opt_;
  double path_t_ = 0.0;
  size_t seg_ = 0;               // 지난 틱 투영 선분 (뒤로 가지 않음)
  bool reached_ = false;
  double v_prev_ = 0.0, steer_prev_ = 0.0;
};

}  // namespace ar_path_tracker
