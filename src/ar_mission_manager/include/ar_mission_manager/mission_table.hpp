#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ar_mission_manager
{

// 미션 구간을 끝내는 방식
enum class ExitType { kDone, kDistance };

// 순서표(missions.yaml)의 한 줄. 표 순서 = 주행 순서
struct MissionSpec
{
  uint8_t id;                   // 규정집 미션 번호 1~8
  std::string name;             // 토픽 이름에 쓰임 (/ar/mission/<name>/done)
  double s_start;               // 출발선부터 이 미션 시작선까지 거리 [m]
  double window_before;         // 흰 선을 진입으로 인정하는 창: s_start - window_before
  double window_after;          //                              ~ s_start + window_after
  double force_entry_after;     // s > s_start + 이 값이면 흰 선 없이 진입 [m]
  ExitType exit;
  double length;                // exit == kDistance 일 때 구간 길이 [m]
  double max_duration;          // 구간 최대 시간 [s], 0이면 끔
  std::optional<double> s_on_exit;  // 종료 시 s를 이 값으로 다시 맞춤
  bool enter_on_prev_exit = false;
  // 구간 안에서 다음 미션의 시작선(흰 선)을 만나면 끝내고 바로 다음 미션에 들어간다 (M2 갈림길 → M8 라바콘).
  // 거리 위치표와 상관없이 구간 중 처음 만나는 흰 선이 다음 미션 시작선. length 는 선을 끝내 못 봤을 때만 쓰는 대비 거리
  bool exit_on_next_line = false;
  // 구간 안에서 s_in_mission ≥ exit_line_min 뒤 처음 닿는 흰 선에서 끝낸다 (M8 라바콘 끝 선). s 는 s_on_exit 로
  bool exit_on_line = false;
  double exit_line_min = 1.0;
  // 앞 미션이 끝난 뒤 처음 만나는 흰 선으로 진입 (거리 창을 안 본다: M1 신호등 시작선 = M8 끝 선 다음 첫 선)
  bool enter_on_first_line = false;
  double first_line_gap = 0.0;
  // 첫 선 규칙일 때(앞 미션이 선·done 으로 끝남) 거리 강제 진입 여유 [m] (음수면 force_entry_after). 카메라가 본 첫 선이
  // odom 거리보다 먼저 진입시키게 크게 둔다 (11-15 23:25: M1 이 거리로 0.5 m 일찍 들어가 ① 시작선에서 섰다)
  double first_line_force_after = -1.0;   // 앞 미션이 끝난 곳에서 이 거리 [m] 안의 선은 건너뛴다 (M4: 신호등 맞은편 선 0.51 m 를 넘기고 주차 구간선)  // 앞 미션이 끝나는 즉시 진입 (흰 선·거리 안 봄). M7 done → M2
  // 미리 시작: 선에 닿을 때 이 속도 [m/s] 가 되도록 진입 거리를 지금 속도로 계산한다 (missions.yaml approach_speed).
  // 음수 = 끔. 계산식 = bias + v·react_time + max(0, v² − approach_speed²) / (2·decel)  (approach 표)
  double approach_speed = -1.0;
  double approach_extra = 0.0;       // 미션 준비 거리 [m]: 계산 거리에 더한다 (3차선: 선 앞에서 차로 추적을 끝내려고)
  double approach_bias = 0.08;       // 카메라 선 위치 치우침 [m] (알림이 실제보다 늦은 만큼)
  double approach_react = 0.10;      // 진입 → 바퀴 감속 시작 [s]
  double approach_decel = 2.4;       // 감속 [m/s²]
  bool set_waits_line = false;  // set(up1~8·stop) 때 구간에 바로 들어가지 않고 흰 선 앞(s_start - window_before)에서
                                //   기다린다. 출발 뒤 흰 선을 넘을 때(또는 force_entry_after) 진입
};

// YAML 문자열을 읽는다. 형식 오류면 std::runtime_error (키 이름과 항목 순번 포함).
// 값 범위 검사는 MissionSequencer 생성자가 한다.
std::vector<MissionSpec> parse_mission_table(const std::string & yaml_text);

// 파일을 읽어 parse_mission_table. 파일을 못 읽으면 std::runtime_error.
std::vector<MissionSpec> load_mission_table(const std::string & path);

// 흰 선 위치표 (missions.yaml 의 'lines', 없으면 빈 표). 흰 선 알림이 오면 진행 거리 s 를
// 가장 가까운 선 위치로 다시 맞춘다 (차이가 gate 이하일 때만). 미션 진입 창과는 따로 동작
struct LineTable
{
  std::vector<double> s;   // 선 위치 [m], 출발선부터 앞바퀴 기준
  double gate = 0.25;      // 이만큼 안에 있는 선에만 맞춘다 [m]
};
LineTable parse_line_table(const std::string & yaml_text);
LineTable load_line_table(const std::string & path);

}  // namespace ar_mission_manager
