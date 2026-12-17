#include "ar_plan_switch/plan_selector.hpp"

#include <algorithm>
#include <stdexcept>

namespace ar_plan_switch
{

PlanSelector::PlanSelector(const SelectorConfig & cfg)
: cfg_(cfg)
{
  if (cfg_.sources.size() != 9) {
    throw std::invalid_argument("sources 는 9개 (미션 번호 0~8): " + std::to_string(cfg_.sources.size()) + "개");
  }
  for (const auto & s : cfg_.sources) {
    if (s.empty()) {throw std::invalid_argument("sources 에 빈 이름");}
  }
  if (cfg_.grace < 0.0) {throw std::invalid_argument("grace 는 0 이상");}
}

void PlanSelector::on_mission(uint8_t id, double t)
{
  if (have_id_ && id == id_) {return;}
  have_id_ = true;
  id_ = id;
  selected_ = id < cfg_.sources.size() ? cfg_.sources[id] : std::string(kLane);
  t_enter_ = t;
  mission_seen_ = false;
}

bool PlanSelector::forward_lane(double t) const
{
  if (selected_ == kLane) {return true;}
  return !mission_seen_ && t - t_enter_ <= cfg_.grace;
}

bool PlanSelector::forward_mission(const std::string & name, double /*t*/)
{
  if (selected_ == kLane || name != selected_) {return false;}
  mission_seen_ = true;
  return true;
}

std::vector<std::string> PlanSelector::mission_sources() const
{
  std::vector<std::string> out;
  for (const auto & s : cfg_.sources) {
    if (s != kLane && std::find(out.begin(), out.end(), s) == out.end()) {out.push_back(s);}
  }
  return out;
}

}  // namespace ar_plan_switch
