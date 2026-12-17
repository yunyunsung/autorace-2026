#include "ar_mission_template/template_mission.hpp"

namespace ar_mission_template
{

TemplateMission::TemplateMission(uint8_t my_id, double speed_limit, double done_after)
: my_id_(my_id), speed_limit_(speed_limit), done_after_(done_after) {}

TemplateOutput TemplateMission::update(uint8_t current_mission_id, bool driving, double dt)
{
  TemplateOutput out;
  if (current_mission_id != my_id_ || !driving) {
    t_active_ = 0.0;  // 구간을 벗어났거나 정지(재출발): 처음부터
    return out;
  }
  t_active_ += dt;
  out.active = true;
  out.speed_limit = speed_limit_;
  out.done = done_after_ > 0.0 && t_active_ >= done_after_;
  return out;
}

}  // namespace ar_mission_template
