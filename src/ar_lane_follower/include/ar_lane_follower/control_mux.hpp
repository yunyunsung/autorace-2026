// control: plan_switch 가 고른 경로를 따라가는 한 곳. ROS 를 모른다.
//
// - 차선 경로(PROFILE_LANE)는 실차 튜닝된 PurePursuit 그대로 (코너 래치·인식 끊김 처리 포함).
// - 미션 경로(PROFILE_MISSION)는 ar_path_tracker::PathTracker 로, 프로파일 이름(profiles.<이름>)의 실차 값으로 따라간다.
//   미션 경로(라이다·odom 으로 만든 실제 기하)에 차선용 이득·래치를 쓰면 너무 일찍·세게 꺾기 때문이다.
// - 매 틱 지금 출처의 추종기 하나만 돈다. 출처가 바뀌면 직전 출력에서 이어받고(급정지·급조향 없음),
//   차선으로 돌아오면 코너 래치를 지운다.
// - /ar/control/stop, /ar/control/slow (경로로 못 하는 동작) 는 출력단에서 건다. 미션 판단은 하지 않는다:
//   마지막으로 받은 값을 쓰되 flag_timeout 넘게 안 오면 꺼진 것으로 보고, 미션 번호가 바뀌면 지운다.
// - MissionState 가 state_timeout 넘게 끊기면(미션 매니저가 죽음) 매 틱 0 을 낸다. cmd_switch 가 하던 감시를
//   여기로 옮긴 것이라 cmd_switch 를 은퇴시켜도 남는다. 다시 오면 0 부터 다시 가속한다.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ar_lane_follower/pose.hpp"
#include "ar_lane_follower/pure_pursuit.hpp"
#include "ar_path_tracker/path_tracker.hpp"

namespace ar_lane_follower
{

// ar_msgs/PlanPath 의 ROS 없는 모양
struct PlanInput
{
  static constexpr uint8_t kLane = 0;      // PlanPath.PROFILE_LANE
  static constexpr uint8_t kMission = 1;   // PlanPath.PROFILE_MISSION
  std::vector<Point2> pts;    // 경로 점 (world=false 면 경로 시각의 차 기준, true 면 odom)
  uint8_t profile = kLane;
  std::string profile_name;   // kMission 일 때 프로파일 이름
  uint8_t mission_id = 0;
  double speed = 0.0;         // 0 이면 프로파일 기본
  bool stop_at_end = false;
  double conf = 1.0;
  bool world = false;         // header.frame_id == "odom"
};

struct MuxConfig
{
  double flag_timeout = 0.3;  // stop·slow 가 이 시간 [s] 넘게 안 오면 꺼진 것으로 본다
  double slow_speed = 0.2;    // slow 상한 [m/s] (규정: 서행 구간 0.2 m/s 이하)
  // MissionState 가 이 시간 [s] 넘게 안 오면 매 틱 0 (미션 매니저가 죽음). flag_timeout 보다 길면
  // slow_zone 의 서행이 먼저 풀려 그 사이 0.2 m/s 를 넘을 수 있다 → 같은 값
  double state_timeout = 0.3;
};

struct MuxOutput
{
  double speed = 0.0;           // [m/s]
  double steering_angle = 0.0;  // [rad]
  Command cmd;                  // 상태 표시용 (미션 경로면 추종기 상태를 Mode 로 옮김)
  bool mission = false;         // 지금 미션 경로를 따라가는 중
  bool stop = false, slow = false;
  bool state_lost = false;      // MissionState 가 state_timeout 넘게 안 와서 0 을 내는 중
};

class ControlMux
{
public:
  ControlMux(const FollowerConfig & lane_cfg, const std::map<std::string, ar_path_tracker::TrackerConfig> & profiles,
    const MuxConfig & cfg);

  // 새 경로. pose_img: 경로 시각의 odom 포즈 (지연 보상). t: 지금 시각 [s]
  void on_plan(const PlanInput & in, const std::optional<Pose2D> & pose_img, double t);
  void set_stop(bool on, double t);
  void set_slow(bool on, double t);
  // MissionState 를 받음 (20 Hz). t: 받은 시각 [s] (step 과 같은 시계).
  // mission_id 가 바뀌면 stop·slow 를 지운다. 한 번 받은 뒤로는 끊김을 감시한다 (state_timeout)
  void on_mission(uint8_t id, double t);
  MuxOutput step(double t, const std::optional<Pose2D> & pose_now, double dt, const std::optional<double> & yaw_rate);
  // 출발할 때: 모든 추종기와 출력을 0 에서 다시 시작
  void reset_motion();

  PurePursuit & lane() {return lane_;}
  const PurePursuit & lane() const {return lane_;}
  size_t unknown_profiles() const {return unknown_;}
  // 지금 출처가 미션 경로인지 (마지막으로 받은 경로 기준, 정지 중에도). 상태 표시용
  bool mission() const {return mission_;}

  // 실행 중 설정 변경 (ros2 param set). 다음 틱부터 쓴다
  const MuxConfig & config() const {return cfg_;}
  void set_config(const MuxConfig & cfg) {cfg_ = cfg;}
  // 프로파일 값. 설정에 없는 이름이면 nullptr / false
  const ar_path_tracker::TrackerConfig * profile_config(const std::string & name) const;
  bool set_profile_config(const std::string & name, const ar_path_tracker::TrackerConfig & cfg);

private:
  bool fresh(bool on, double t_set, double t) const;

  PurePursuit lane_;
  std::map<std::string, ar_path_tracker::PathTracker> trackers_;
  MuxConfig cfg_;
  bool mission_ = false;        // 지금 출처가 미션 경로
  std::string active_;          // 지금 미션 프로파일
  double v_out_ = 0.0, steer_out_ = 0.0;
  bool stop_ = false, slow_ = false;
  double stop_t_ = -1e9, slow_t_ = -1e9;
  std::optional<uint8_t> mission_id_;
  std::optional<double> state_t_;   // 마지막 MissionState 시각 (받은 적 없으면 감시 안 함)
  size_t unknown_ = 0;
};

}  // namespace ar_lane_follower
