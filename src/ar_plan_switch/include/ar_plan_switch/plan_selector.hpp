// plan switch 판단 (ROS 없음): 지금 미션 번호의 출처(차선 또는 미션 경로 이름)만 control 로 넘긴다.
//
// - 출처 표: 미션 번호 0~8 마다 "lane" 또는 미션 경로 이름 (그 미션 노드가 /ar/plan/<이름> 으로 낸다).
// - 경로가 올 때마다 넘길지 정한다 (넘기면 control 이 그대로 따라감). 출처가 끊기면 아무것도 안 넘기므로
//   control 은 경로 끊김으로 정지한다.
// - 진입 유예: 미션 경로가 출처인 미션에 들어간 직후 그 미션 경로가 아직 없으면 grace 동안 차선 경로를 계속 넘긴다
//   (미션 노드가 첫 경로를 낼 때까지 차가 서지 않게. ar_cmd_switch 의 handoff 유예와 같은 생각).
// - 미션을 정하지 않는다: 미션 번호는 /ar/mission_state 에서 받기만 한다.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ar_plan_switch
{

struct SelectorConfig
{
  std::vector<std::string> sources;   // 9개, 인덱스 = 미션 번호 (0 = 미션 구간 밖)
  double grace = 0.3;                 // 진입 유예 [s]
};

class PlanSelector
{
public:
  explicit PlanSelector(const SelectorConfig & cfg);   // 표가 9개가 아니거나 빈 이름이 있으면 std::invalid_argument

  // MissionState.mission_id (20 Hz 로 계속 와도 됨). t: 받은 시각 [s]
  void on_mission(uint8_t id, double t);
  // 차선 경로가 왔을 때 넘길지
  bool forward_lane(double t) const;
  // 미션 경로(/ar/plan/<name>)가 왔을 때 넘길지. 넘기면 그 뒤로 유예 중에도 차선 경로는 안 넘긴다
  bool forward_mission(const std::string & name, double t);

  const std::string & selected() const {return selected_;}
  // 표에 나오는 미션 경로 이름 (중복 없이, 처음 나온 순서)
  std::vector<std::string> mission_sources() const;

  static constexpr const char * kLane = "lane";

private:
  SelectorConfig cfg_;
  bool have_id_ = false;
  uint8_t id_ = 0;
  std::string selected_ = kLane;
  double t_enter_ = -1e9;
  bool mission_seen_ = false;   // 이번 진입 뒤 고른 미션 경로가 한 번이라도 왔나
};

}  // namespace ar_plan_switch
