#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace ar_cmd_switch
{

// 미션별 모드 (설계 문서 7절)
//   kLane             조향 = 차선, 속도 = 차선
//   kLaneSpeedCap     조향 = 차선, 속도 = min(차선, 고정 상한)
//   kLaneMissionSpeed 조향 = 차선, 속도 = min(차선, 미션 노드 속도 제한)
//   kMission          조향·속도 모두 미션 노드
enum class Mode { kLane, kLaneSpeedCap, kLaneMissionSpeed, kMission };
// 모드가 쓰는 미션 입력이 끊겼을 때 할 일
enum class OnStale { kStop, kLane };

Mode parse_mode(const std::string & s);         // "LANE" "LANE_SPEED_CAP" "LANE_MISSION_SPEED" "MISSION"
OnStale parse_on_stale(const std::string & s);  // "stop" "lane"

struct ModeConfig
{
  Mode mode = Mode::kLane;
  double speed_cap = 0.0;  // kLaneSpeedCap 상한, on_stale=lane 대체 시 상한
  OnStale on_stale = OnStale::kStop;
};

struct Cmd
{
  double speed = 0.0;  // [m/s], 음수 = 후진
  double steer = 0.0;  // [rad], + = 왼쪽
};

// 시각은 모두 초. 한 번도 안 받은 입력은 stamp가 -1e9 (= 끊김).
struct SelectorInputs
{
  uint8_t run_state = 0;  // MissionState RUN_*
  uint8_t mission_id = 0;
  double state_stamp = -1e9;
  bool estop = false;
  Cmd lane;
  double lane_stamp = -1e9;
  Cmd mission;            // /ar/cmd/<지금 미션>
  double mission_stamp = -1e9;
  double speed_limit = 0.0;  // /ar/speed_limit/<지금 미션>
  double speed_limit_stamp = -1e9;
};

struct SelectorParams
{
  double state_timeout = 0.5;
  double stale_timeout = 0.3;
  double handoff_time = 0.3;
};

// 지금 내보낼 명령 하나를 고른다 (ROS 없음).
// - 안전 정지({0,0})는 섞지 않고 즉시 나간다. NaN/inf 입력도 정지
// - 구간 진입 직후(stale_timeout 안)에 미션 노드가 아직 안 보냈으면 차선 명령을 유지한다 (진입 유예)
// - 출처가 바뀌면 handoff_time 동안 조향과 속도 *증가*만 섞어서 바꾼다
//   (감속은 언제나 즉시 나가므로 ±5cm 정지 정밀도에 영향 없음)
class CmdSelector
{
public:
  CmdSelector(SelectorParams p, std::array<ModeConfig, 9> modes);  // 인덱스 = 미션 번호 0~8
  Cmd select(const SelectorInputs & in, double now);

private:
  // 출력 출처. 바뀌면 handoff 시작
  struct SourceKey
  {
    bool stop = true;
    uint8_t mission_id = 0;
    bool fallback = false;
    bool operator!=(const SourceKey & o) const
    {
      return stop != o.stop || mission_id != o.mission_id || fallback != o.fallback;
    }
  };

  Cmd stop();

  SelectorParams p_;
  std::array<ModeConfig, 9> modes_;
  Cmd last_out_;          // 직전 출력 (처음 {0,0})
  SourceKey key_;         // 지금 출처 (처음은 정지)
  Cmd from_;              // handoff 시작 순간의 출력
  double t0_ = -1e9;      // handoff 시작 시각
  uint8_t prev_mission_id_ = 255;  // 미션 구간이 바뀌었는지 보려고
  double entry_t_ = -1e9;          // 지금 mission_id에 들어온 시각
};

}  // namespace ar_cmd_switch
