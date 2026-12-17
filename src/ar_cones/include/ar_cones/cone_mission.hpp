// 라바콘 미션(8) 판단. ROS 를 모른다. 노드는 토픽만 잇는다.
//
// - 동작 조건: MissionState.mission_id == my_id 이고 RUN_DRIVING (ar_mission_template 과 같은 약속).
//   미션 시작·끝은 미션 매니저가 정한다 (cones 는 exit: distance). 이 노드는 done 을 내지 않는다.
// - 스캔마다 (on_scan): plan_midline 으로 중심선을 만든다 (midline.hpp).
//     앞이 좁아 막힘          → 정지 (다음 스캔에서 다시 본다)
//     중심선 있음             → 스캔 시각 odom 에 고정해 PathTracker(Pure Pursuit)로 따라간다
//     중심선을 본 뒤 없어짐   → 그 순간 차 방향으로 직진 (출구)
//     아직 중심선을 못 봤음   → 진입할 때 방향으로 직진
//   스캔이 끊기면 경로가 갱신되지 않아 PathTracker 의 path_timeout 으로 정지한다.
// - 출력 속도·조향각은 AckermannDrive 로 /ar/cmd/cones (ar_cmd_switch MISSION 모드) 에 그대로.
#pragma once

#include <cstdint>
#include <deque>
#include <algorithm>
#include <optional>
#include <utility>
#include <vector>

#include "ar_cones/midline.hpp"
#include "ar_path_tracker/path_tracker.hpp"

namespace ar_cones
{

using ar_path_tracker::Pose2D;
using ar_path_tracker::TrackerConfig;
using ar_path_tracker::TrackerOutput;

enum class Phase : uint8_t
{
  kIdle = 0,       // 내 미션이 아님
  kApproach = 1,   // 아직 중심선을 못 봄: 진입 방향 직진
  kTrack = 2,      // 중심선 추종
  kCoast = 4,      // 중심선이 없어짐: 직진 (3 은 예전 blocked, 뺐음)
};

struct MissionOutput
{
  bool active = false;
  TrackerOutput cmd;
  Phase phase = Phase::kIdle;
};

class ConeMission
{
public:
  // speed: 주행 속도 [m/s]
  ConeMission(uint8_t my_id, double speed, const MidlineConfig & mcfg, const TrackerConfig & tcfg);

  void set_config(double speed, const MidlineConfig & mcfg, const TrackerConfig & tcfg);
  // MissionState 를 받을 때마다. 내 미션이 새로 시작되면 처음부터 (출력 0, 진입 포즈 기억)
  // entry_speed: 켜지는 순간 실제 바퀴 속도 [m/s]. 그 속도에서 이어 간다 (0 이면 정지에서 출발)
  void on_state(uint8_t mission_id, bool driving, double entry_speed = 0.0);
  // 스캔마다. raw: base_link 라이다 점, pose: 스캔 시각 odom (없으면 차 기준으로만 씀).
  // 동작 중이 아니어도 중심선은 만들어 돌려준다 (확인 화면용)
  Midline on_scan(const std::vector<Pt> & raw, const std::optional<Pose2D> & pose, double t);
  // 제어 주기마다
  MissionOutput step(double t, const std::optional<Pose2D> & pose_now, double dt);

  // 명령 지연 [s] (명령 → 바퀴). 0 이면 보정 없음
  void set_delay(double s) {delay_ = std::max(s, 0.0);}

  bool active() const {return active_;}
  Phase phase() const {return phase_;}

private:
  void reset();
  void straight(const std::optional<Pose2D> & from, double t);

  uint8_t my_id_;
  double speed_;
  MidlineConfig mcfg_;
  ar_path_tracker::PathTracker tracker_;
  bool active_ = false;
  Phase phase_ = Phase::kIdle;
  std::optional<Pose2D> entry_pose_, coast_pose_;
  bool seen_ = false;
  double delay_ = 0.0;
  std::deque<std::pair<double, double>> cmd_hist_;   // 최근 delay 초의 명령 (속도, 조향)
  std::vector<Pt> last_path_;   // 직전 스캔 경로 (게이트 방식 시간적 평활화용)
  double width_ = 0.0;          // 최근에 잰 협로 폭 [m] (한 줄만 보일 때 반 폭으로)
};

}  // namespace ar_cones
