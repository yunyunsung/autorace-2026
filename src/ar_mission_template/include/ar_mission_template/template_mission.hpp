#pragma once

#include <cstdint>

namespace ar_mission_template
{

struct TemplateOutput
{
  bool active = false;       // 지금 미션이 내 것일 때만 true
  double speed_limit = 0.0;  // /ar/speed_limit/<이름>에 보낼 값 (LANE_MISSION_SPEED 모드)
  bool done = false;         // 처음 true가 될 때 /ar/mission/<이름>/done 전송
};

// 미션 로직 (ROS 없음). 새 미션은 이 클래스에 판단 로직을 넣는다.
// 데모 동작: 동작 중에는 speed_limit을 보내고, done_after초 뒤 done.
class TemplateMission
{
public:
  TemplateMission(uint8_t my_id, double speed_limit, double done_after);  // done_after 0 = done 안 냄
  // driving: MissionState.run_state == RUN_DRIVING. 주행 중이 아니면(재출발 대기 등) 쉰다
  TemplateOutput update(uint8_t current_mission_id, bool driving, double dt);

private:
  uint8_t my_id_;
  double speed_limit_;
  double done_after_;
  double t_active_ = 0.0;
};

}  // namespace ar_mission_template
