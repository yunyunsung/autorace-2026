#include "ar_cmd_switch/cmd_selector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ar_cmd_switch
{

Mode parse_mode(const std::string & s)
{
  if (s == "LANE") {return Mode::kLane;}
  if (s == "LANE_SPEED_CAP") {return Mode::kLaneSpeedCap;}
  if (s == "LANE_MISSION_SPEED") {return Mode::kLaneMissionSpeed;}
  if (s == "MISSION") {return Mode::kMission;}
  throw std::invalid_argument("unknown mode '" + s + "'");
}

OnStale parse_on_stale(const std::string & s)
{
  if (s == "stop") {return OnStale::kStop;}
  if (s == "lane") {return OnStale::kLane;}
  throw std::invalid_argument("unknown on_stale '" + s + "'");
}

CmdSelector::CmdSelector(SelectorParams p, std::array<ModeConfig, 9> modes)
: p_(p), modes_(modes) {}

Cmd CmdSelector::stop()
{
  key_ = SourceKey{};  // stop
  last_out_ = Cmd{};
  return last_out_;
}

namespace
{
bool finite(const Cmd & c) {return std::isfinite(c.speed) && std::isfinite(c.steer);}
}  // namespace

Cmd CmdSelector::select(const SelectorInputs & in, double now)
{
  auto stale = [&](double stamp) {return now - stamp > p_.stale_timeout;};
  if (in.mission_id != prev_mission_id_) {
    prev_mission_id_ = in.mission_id;
    entry_t_ = now;
  }
  // 구간 진입 직후에는 미션 노드가 아직 안 보냈을 수 있다 (미션 상태를 본 뒤에야 보내기 시작하므로)
  const bool entry_grace = now - entry_t_ <= p_.stale_timeout;

  if (in.run_state != 1 || in.estop || now - in.state_stamp > p_.state_timeout ||
    in.mission_id >= modes_.size())
  {
    return stop();
  }

  const ModeConfig & cfg = modes_[in.mission_id];
  const Cmd & lane = in.lane;
  // 차선 명령은 이 모드가 쓸 때만 끊기면 안 된다 (MISSION 모드는 안 씀)
  const bool lane_ok = !stale(in.lane_stamp) && finite(lane);
  if (cfg.mode != Mode::kMission && !lane_ok) {
    return stop();
  }
  Cmd target = lane;
  bool fallback = false;
  switch (cfg.mode) {
    case Mode::kLane:
      break;
    case Mode::kLaneSpeedCap:
      target.speed = std::min(lane.speed, cfg.speed_cap);
      break;
    case Mode::kLaneMissionSpeed:
      if (stale(in.speed_limit_stamp)) {
        fallback = !entry_grace;  // 유예 중: 차선 속도로 (target = lane)
      } else if (std::isnan(in.speed_limit)) {
        return stop();
      } else {
        target.speed = std::min(lane.speed, std::max(in.speed_limit, 0.0));
      }
      break;
    case Mode::kMission:
      if (!stale(in.mission_stamp)) {
        if (!finite(in.mission)) {
          return stop();
        }
        target = in.mission;
      } else if (entry_grace) {
        if (!lane_ok) {
          return stop();
        }
        target = lane;  // 미션 노드가 보내기 시작할 때까지 차선 명령 유지
      } else {
        fallback = true;
      }
      break;
  }
  if (fallback) {
    if (cfg.on_stale == OnStale::kStop || !lane_ok) {
      return stop();
    }
    target = Cmd{std::min(lane.speed, cfg.speed_cap), lane.steer};
  }

  const SourceKey key{false, in.mission_id, fallback};
  if (key != key_) {
    key_ = key;
    from_ = last_out_;
    t0_ = now;
  }
  const double a = p_.handoff_time > 0.0 ?
    std::clamp((now - t0_) / p_.handoff_time, 0.0, 1.0) : 1.0;
  Cmd out;
  out.steer = from_.steer + (target.steer - from_.steer) * a;
  const double blend = from_.speed + (target.speed - from_.speed) * a;
  // 감속(크기가 작아짐)은 즉시, 가속만 섞어서.
  // 방향이 바뀌면(전진 <-> 후진) 먼저 0으로 멈추고, 섞은 값이 0을 지난 뒤 반대 방향으로 가속
  if (target.speed * blend < 0.0) {
    out.speed = 0.0;
  } else {
    out.speed = std::fabs(target.speed) <= std::fabs(blend) ? target.speed : blend;
  }
  last_out_ = out;
  return out;
}

}  // namespace ar_cmd_switch
