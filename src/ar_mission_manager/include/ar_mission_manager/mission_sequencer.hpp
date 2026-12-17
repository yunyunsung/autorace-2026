#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "ar_mission_manager/mission_table.hpp"

namespace ar_mission_manager
{

// ar_msgs/MissionState 의 RUN_* 와 같은 값
enum class RunState : uint8_t { kWaiting = 0, kDriving = 1, kFinished = 2 };

struct SequencerState
{
  RunState run = RunState::kWaiting;
  uint8_t mission_id = 0;        // 구간 안이면 그 미션, 밖이면 0
  uint8_t next_mission_id = 0;   // 밖: 다가올 미션 / 안: 그다음 미션 (없으면 0)
  std::string mission_name = "none";
  uint8_t seq_index = 0;         // 안: 지금 미션 순번 / 밖: 다음 미션 순번 / 끝: 표 크기
  double s = 0.0;                // 출발선부터 진행 거리 [m]
  double s_in_mission = 0.0;
  double t_in_mission = 0.0;
  std::string last_transition;   // 전환 이유: start start_line distance manual done timeout set
};

// 미션 순서 진행 로직 (ROS 없음). on_*/add_distance/tick 는 상태가 바뀌었을 때만 true.
//
// 규칙 요약 (설계 문서 6절)
// - 진입은 구간 밖에서만: 흰 선(창 안) / 거리 강제 / 수동
// - 종료는 구간 안에서만: done(지금 미션) / 거리 / 시간 초과 / 수동
// - 구간 안에서는 흰 선과 거리 강제 진입을 무시한다
class MissionSequencer
{
public:
  explicit MissionSequencer(std::vector<MissionSpec> table);  // 잘못된 표면 std::invalid_argument

  bool start();
  bool add_distance(double ds);
  bool tick(double dt);
  bool on_start_line();
  // 앞에 확인된 선까지 남은 거리 d [m] (앞바퀴 → 선). 다음 미션에 lead 가 있고 d ≤ lead 이며 선 위치(s + d)가
  // 진입 창 안이면 선에 닿기 전에 진입하고 s 를 s_start - d, s_in_mission 을 -d 로 맞춘다 (구간 거리는 선부터)
  bool on_line_ahead(double d);
  bool on_done(uint8_t id);
  bool on_manual_next();
  // 재출발: 어떤 상태에서든 받는다. 그 미션 구간 안에서 정지(kWaiting)하고 start()를 기다린다.
  bool set_mission(uint8_t id);

  // 지금 바퀴 속도 [m/s] (odom). 미리 시작 거리 계산에 쓴다
  void set_speed(double v) {speed_ = std::abs(v);}
  // 다음 미션의 미리 시작 거리 [m] (지금 속도 기준). approach_speed 가 없으면 0
  double lead_of(const MissionSpec & m) const;
  // 밖에 있을 때 다음 미션의 미리 시작 거리 (로그용). 없으면 0
  double lead_of_next() const {return inside_ || index_ >= table_.size() ? 0.0 : lead_of(table_[index_]);}
  double speed() const {return speed_;}

  // 흰 선 위치표 (빈 표면 보정 안 함)
  void set_lines(const LineTable & lines) {lines_ = lines;}
  // 흰 선 알림 때 on_start_line() 이 진입하지 않았으면 부른다: s 를 가장 가까운 선 위치로 맞춘다.
  // 주행 중이고 gate 안에 선이 있을 때만 true (before·after 에 보정 전후 s). 미션 상태는 안 바꾼다
  bool snap_to_line(double & before, double & after);

  const SequencerState & state() const {return state_;}

private:
  bool driving() const {return state_.run == RunState::kDriving;}
  bool inside() const {return inside_;}
  const MissionSpec & current() const {return table_[index_];}
  void enter(const char * why);
  void exit(const char * why);
  void refresh();  // index_/inside_ 로부터 표시용 필드를 다시 채움
  bool switch_on_line(double d, const char * why);   // exit_on_next_line: 다음 미션 시작선에서 전환
  bool first_line_mode(const MissionSpec & m) const;   // enter_on_first_line 이고 앞 미션이 선·done 으로 끝났나
  void mark_reliable_exit();
  bool reliable_exit_ = false;
  double exit_s_ = 0.0;   // 그때의 s

  std::vector<MissionSpec> table_;
  size_t index_ = 0;     // 안: 지금 미션 / 밖: 다음 미션
  bool inside_ = false;
  SequencerState state_;
  LineTable lines_;
  double speed_ = 0.0;
};

}  // namespace ar_mission_manager
