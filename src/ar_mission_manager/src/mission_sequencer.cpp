#include "ar_mission_manager/mission_sequencer.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

namespace ar_mission_manager
{
namespace
{
void validate(const std::vector<MissionSpec> & table)
{
  if (table.empty()) {
    throw std::invalid_argument("mission table is empty");
  }
  std::set<uint8_t> seen;
  for (const auto & m : table) {
    const std::string who = "mission " + std::to_string(m.id) + " (" + m.name + "): ";
    if (m.id < 1 || m.id > 8) {
      throw std::invalid_argument(who + "id must be 1..8");
    }
    if (!seen.insert(m.id).second) {
      throw std::invalid_argument(who + "duplicate id");
    }
    if (m.exit == ExitType::kDone && m.max_duration <= 0.0) {
      throw std::invalid_argument(who + "exit 'done' needs max_duration > 0");
    }
    if (m.exit == ExitType::kDistance && m.length <= 0.0) {
      throw std::invalid_argument(who + "exit 'distance' needs length > 0");
    }
    if (m.window_before < 0.0 || m.window_after < 0.0 || m.force_entry_after < 0.0 ||
      m.max_duration < 0.0)
    {
      throw std::invalid_argument(who + "window/force/max_duration must be >= 0");
    }
  }
}
}  // namespace

MissionSequencer::MissionSequencer(std::vector<MissionSpec> table)
: table_(std::move(table))
{
  validate(table_);
  refresh();
}

void MissionSequencer::refresh()
{
  const bool finished = index_ >= table_.size();
  state_.seq_index = static_cast<uint8_t>(index_);
  if (finished) {
    state_.mission_id = 0;
    state_.next_mission_id = 0;
    state_.mission_name = "none";
    return;
  }
  if (inside_) {
    state_.mission_id = current().id;
    state_.mission_name = current().name;
    state_.next_mission_id = index_ + 1 < table_.size() ? table_[index_ + 1].id : 0;
  } else {
    state_.mission_id = 0;
    state_.mission_name = "none";
    state_.next_mission_id = current().id;
  }
}

void MissionSequencer::enter(const char * why)
{
  reliable_exit_ = false;
  inside_ = true;
  state_.s_in_mission = 0.0;
  state_.t_in_mission = 0.0;
  state_.last_transition = why;
  refresh();
}

// 앞 미션이 선·done 으로(위치가 확실하게) 끝났을 때만 첫 선 규칙. 거리로 끝났으면 다음 선이 그 끝 선일 수 있다
bool MissionSequencer::first_line_mode(const MissionSpec & m) const
{
  return m.enter_on_first_line && reliable_exit_;
}

void MissionSequencer::mark_reliable_exit()
{
  reliable_exit_ = true;
  exit_s_ = state_.s;
}

void MissionSequencer::exit(const char * why)
{
  reliable_exit_ = false;
  if (current().s_on_exit) {
    state_.s = *current().s_on_exit;
  }
  inside_ = false;
  ++index_;
  state_.s_in_mission = 0.0;
  state_.t_in_mission = 0.0;
  state_.last_transition = why;
  if (index_ >= table_.size()) {
    state_.run = RunState::kFinished;
  } else if (current().enter_on_prev_exit) {
    enter("prev_exit");   // 흰 선·거리 안 보고 바로 다음 미션
    return;
  }
  refresh();
}

bool MissionSequencer::start()
{
  if (state_.run != RunState::kWaiting) {
    return false;
  }
  state_.run = RunState::kDriving;
  state_.last_transition = "start";
  refresh();
  return true;
}

bool MissionSequencer::add_distance(double ds)
{
  if (!driving()) {
    return false;
  }
  const double d = std::fabs(ds);
  state_.s += d;
  if (inside()) {
    state_.s_in_mission += d;
    if (current().exit == ExitType::kDistance && state_.s_in_mission >= current().length) {
      exit("distance");
      return true;
    }
    return false;
  }
  const MissionSpec & cm = current();
  const double force = (first_line_mode(cm) && cm.first_line_force_after >= 0.0) ? cm.first_line_force_after :
    cm.force_entry_after;
  if (state_.s > cm.s_start + force - lead_of(cm)) {   // 미리 시작 거리만큼 앞당김
    enter("distance");
    return true;
  }
  return false;
}

bool MissionSequencer::tick(double dt)
{
  if (!driving() || !inside()) {
    return false;
  }
  state_.t_in_mission += dt;
  if (current().max_duration > 0.0 && state_.t_in_mission >= current().max_duration) {
    exit("timeout");
    return true;
  }
  return false;
}

// 구간 안(exit_on_next_line)에서 다음 미션 시작선: 지금 미션을 끝내고 다음 미션에 들어간다. d = 앞바퀴 → 선 (닿았으면 0)
bool MissionSequencer::switch_on_line(double d, const char * why)
{
  if (!driving() || !inside() || !current().exit_on_next_line || index_ + 1 >= table_.size()) {
    return false;
  }
  const MissionSpec next = table_[index_ + 1];
  exit("next_line");
  if (!inside()) {
    enter(why);
  }
  state_.s = next.s_start - d;
  state_.s_in_mission = -d;
  state_.last_transition = why;
  return true;
}

bool MissionSequencer::on_start_line()
{
  if (switch_on_line(0.0, "start_line")) {
    return true;
  }
  // 구간 안 끝 선 (진입 직후 시작선은 exit_line_min 으로 거른다): 끝내고 s 를 s_on_exit 로
  if (driving() && inside() && current().exit_on_line && state_.s_in_mission >= current().exit_line_min) {
    exit("line");
    mark_reliable_exit();
    return true;
  }
  if (!driving() || inside()) {
    return false;
  }
  const MissionSpec & m = current();
  if (first_line_mode(m)) {
    if (state_.s - exit_s_ < m.first_line_gap) {return false;}   // 앞 미션 끝 근처의 선 (맞은편 선 등)
  } else if (state_.s < m.s_start - m.window_before || state_.s > m.s_start + m.window_after) {
    return false;
  }
  state_.s = m.s_start;
  enter("start_line");
  return true;
}

bool MissionSequencer::snap_to_line(double & before, double & after)
{
  if (!driving() || lines_.s.empty()) {
    return false;
  }
  double best = 0.0, best_d = 1e9;
  for (const double l : lines_.s) {
    const double d = std::abs(l - state_.s);
    if (d < best_d) {best_d = d; best = l;}
  }
  if (best_d > lines_.gate) {
    return false;
  }
  before = state_.s;
  state_.s = best;
  after = best;
  return true;
}

double MissionSequencer::lead_of(const MissionSpec & m) const
{
  if (m.approach_speed < 0.0) {
    return 0.0;
  }
  const double v = speed_;
  const double brake = std::max(0.0, v * v - m.approach_speed * m.approach_speed) / (2.0 * m.approach_decel);
  return m.approach_bias + v * m.approach_react + brake + m.approach_extra;
}

bool MissionSequencer::on_line_ahead(double d)
{
  if (driving() && inside() && current().exit_on_next_line && index_ + 1 < table_.size()) {
    const double lead = lead_of(table_[index_ + 1]);
    return lead > 0.0 && d <= lead && switch_on_line(d, "line_ahead");
  }
  if (!driving() || inside() || index_ >= table_.size()) {
    return false;
  }
  const MissionSpec & m = current();
  const double lead = lead_of(m);
  if (lead <= 0.0 || d > lead) {
    return false;
  }
  const double line = state_.s + d;
  if (first_line_mode(m)) {
    if (line - exit_s_ < m.first_line_gap) {return false;}
  } else if (line < m.s_start - m.window_before || line > m.s_start + m.window_after) {
    return false;
  }
  state_.s = m.s_start - d;
  enter("line_ahead");
  // 구간 안 거리는 선부터 센다 (선까지 남은 d 는 음수로): 거리 종료(length)·미션 노드의 '시작선부터' 기준이 그대로
  state_.s_in_mission = -d;
  return true;
}

bool MissionSequencer::on_done(uint8_t id)
{
  if (!driving() || !inside() || id != current().id) {
    return false;
  }
  exit("done");
  if (!inside()) {mark_reliable_exit();}
  return true;
}

bool MissionSequencer::on_manual_next()
{
  if (!driving()) {
    return false;
  }
  if (inside()) {
    exit("manual");
  } else {
    enter("manual");
  }
  return true;
}

bool MissionSequencer::set_mission(uint8_t id)
{
  for (size_t i = 0; i < table_.size(); ++i) {
    if (table_[i].id != id) {
      continue;
    }
    index_ = i;
    state_.run = RunState::kWaiting;
    if (table_[i].set_waits_line) {   // 흰 선 앞에서 대기: 출발 뒤 선을 넘으면 진입
      inside_ = false;
      state_.s = table_[i].s_start - table_[i].window_before;
      state_.s_in_mission = 0.0;
      state_.t_in_mission = 0.0;
      state_.last_transition = "set";
      refresh();
      return true;
    }
    state_.s = table_[i].s_start;
    enter("set");
    return true;
  }
  return false;
}

}  // namespace ar_mission_manager
