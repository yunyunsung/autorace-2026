#include "ar_mission_manager/mission_table.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <map>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace ar_mission_manager
{
namespace
{

[[noreturn]] void fail(size_t index, const std::string & key, const std::string & why)
{
  throw std::runtime_error(
          "missions[" + std::to_string(index) + "]." + key + ": " + why);
}

YAML::Node require(const YAML::Node & m, size_t index, const std::string & key)
{
  const YAML::Node v = m[key];
  if (!v) {
    fail(index, key, "missing");
  }
  return v;
}

template<typename T>
T as(const YAML::Node & v, size_t index, const std::string & key)
{
  try {
    return v.as<T>();
  } catch (const YAML::Exception &) {
    fail(index, key, "bad value");
  }
}

}  // namespace

std::vector<MissionSpec> parse_mission_table(const std::string & yaml_text)
{
  YAML::Node root;
  try {
    root = YAML::Load(yaml_text);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(std::string("missions yaml: ") + e.what());
  }
  const YAML::Node list = root["missions"];
  if (!list || !list.IsSequence()) {
    throw std::runtime_error("missions yaml: top-level 'missions' list missing");
  }

  // 미리 시작 모델 (approach: bias, react_time, decel)
  double ap_bias = 0.08, ap_react = 0.10, ap_decel = 2.4;
  if (const YAML::Node ap = root["approach"]) {
    if (ap["bias"]) {ap_bias = ap["bias"].as<double>();}
    if (ap["react_time"]) {ap_react = ap["react_time"].as<double>();}
    if (ap["decel"]) {ap_decel = ap["decel"].as<double>();}
  }
  if (ap_decel <= 0.0 || ap_react < 0.0) {
    throw std::runtime_error("missions yaml: approach.decel > 0, react_time >= 0");
  }

  std::vector<MissionSpec> table;
  for (size_t i = 0; i < list.size(); ++i) {
    const YAML::Node m = list[i];
    MissionSpec s{};
    s.id = static_cast<uint8_t>(as<int>(require(m, i, "id"), i, "id"));
    s.name = as<std::string>(require(m, i, "name"), i, "name");
    s.s_start = as<double>(require(m, i, "s_start"), i, "s_start");

    const YAML::Node win = require(m, i, "entry_window");
    if (!win.IsSequence() || win.size() != 2) {
      fail(i, "entry_window", "need [before, after]");
    }
    s.window_before = as<double>(win[0], i, "entry_window");
    s.window_after = as<double>(win[1], i, "entry_window");
    s.force_entry_after = as<double>(require(m, i, "force_entry_after"), i, "force_entry_after");

    const std::string exit = as<std::string>(require(m, i, "exit"), i, "exit");
    if (exit == "done") {
      s.exit = ExitType::kDone;
    } else if (exit == "distance") {
      s.exit = ExitType::kDistance;
    } else {
      fail(i, "exit", "must be 'done' or 'distance', got '" + exit + "'");
    }
    s.length = m["length"] ? as<double>(m["length"], i, "length") : 0.0;
    s.max_duration = m["max_duration"] ? as<double>(m["max_duration"], i, "max_duration") : 0.0;
    if (m["s_on_exit"]) {
      s.s_on_exit = as<double>(m["s_on_exit"], i, "s_on_exit");
    }
    s.enter_on_prev_exit = m["enter_on_prev_exit"] ?
      as<bool>(m["enter_on_prev_exit"], i, "enter_on_prev_exit") : false;
    s.set_waits_line = m["set_waits_line"] ? as<bool>(m["set_waits_line"], i, "set_waits_line") : false;
    s.exit_on_next_line = m["exit_on_next_line"] ? as<bool>(m["exit_on_next_line"], i, "exit_on_next_line") : false;
    s.exit_on_line = m["exit_on_line"] ? as<bool>(m["exit_on_line"], i, "exit_on_line") : false;
    if (m["exit_line_min"]) {s.exit_line_min = as<double>(m["exit_line_min"], i, "exit_line_min");}
    s.enter_on_first_line = m["enter_on_first_line"] ? as<bool>(m["enter_on_first_line"], i, "enter_on_first_line") : false;
    if (m["first_line_gap"]) {s.first_line_gap = as<double>(m["first_line_gap"], i, "first_line_gap");}
    if (m["first_line_force_after"]) {
      s.first_line_force_after = as<double>(m["first_line_force_after"], i, "first_line_force_after");
    }
    s.approach_bias = ap_bias;
    s.approach_react = ap_react;
    s.approach_decel = ap_decel;
    if (m["approach_speed"]) {
      s.approach_speed = as<double>(m["approach_speed"], i, "approach_speed");
    }
    if (m["approach_extra"]) {
      s.approach_extra = as<double>(m["approach_extra"], i, "approach_extra");
    }
    table.push_back(s);
  }
  return table;
}

LineTable parse_line_table(const std::string & yaml_text)
{
  LineTable t;
  YAML::Node root;
  try {
    root = YAML::Load(yaml_text);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(std::string("missions yaml: ") + e.what());
  }
  if (root["line_snap_gate"]) {
    t.gate = root["line_snap_gate"].as<double>();
  }
  const YAML::Node list = root["lines"];
  if (!list) {
    return t;
  }
  if (!list.IsSequence()) {
    throw std::runtime_error("missions yaml: 'lines' must be a list");
  }
  for (size_t i = 0; i < list.size(); ++i) {
    const YAML::Node v = list[i].IsMap() ? list[i]["s"] : list[i];
    if (!v) {
      throw std::runtime_error("missions yaml: lines[" + std::to_string(i) + "].s missing");
    }
    t.s.push_back(v.as<double>());
  }
  std::sort(t.s.begin(), t.s.end());
  return t;
}

LineTable load_line_table(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("cannot open missions file: " + path);
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_line_table(ss.str());
}

std::vector<MissionSpec> load_mission_table(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("cannot open missions file: " + path);
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_mission_table(ss.str());
}

}  // namespace ar_mission_manager
