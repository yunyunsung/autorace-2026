#pragma once
// M1 신호등 판정 (ROS 없음): 검출 목록 → 한 프레임 색 → 최근 창으로 GO 확정.
//
// 한 프레임: 신호등 몸체를 고르고(직전에 고른 몸체와 겹치는 것 우선, 없으면 점수 최고),
//           그 박스 안에 중심이 있는 불빛 중 점수 최고의 색.
// 여러 프레임 (창 = 최근 window 초, 검출 header.stamp 기준, 분모 = 창 안 모든 프레임):
//   초록 비율 ≥ go_ratio            → GO
//   빨강+노랑 비율 ≥ stop_ratio     → GO 해제 (초록으로 난 GO 만)
//   그 밖, 또는 프레임 < min_frames → 직전 상태 유지
// 비상 출발 (0 = 끔): 몸체를 한 번도 못 보고 blind_timeout, 봤는데 GO 가 아니고 cap_timeout 이 지나면 GO.
//   비상 GO 는 해제하지 않는다 (빨강이 계속 보여 무한 대기하는 것을 막으려는 것이므로).

#include <deque>
#include <optional>
#include <vector>

namespace ar_traffic_light
{

enum class Color { UNKNOWN, RED, YELLOW, GREEN };
const char * to_string(Color c);

enum class GoReason { NONE, GREEN, BLIND, CAP };
const char * to_string(GoReason r);

// 검출 하나 (ar_msgs/Detection 과 같은 뜻. 박스는 인지 입력 영상 좌표 [px])
struct Det
{
  int class_id = -1;
  float score = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float x2 = 0.0F;
  float y2 = 0.0F;
};

// 검출 클래스 번호 (ar_msgs/Detection 상수)
struct ClassIds
{
  int body = -1;    // 신호등 몸체
  int red = -1;
  int yellow = -1;
  int green = -1;
};

// 값은 모두 YAML 에서 (config/traffic_light.yaml)
struct JudgeParams
{
  ClassIds ids;
  double body_score = 0.0;     // 몸체 점수 하한 (이상이면 인정)
  double lamp_score = 0.0;     // 불빛 점수 하한
  double window = 0.0;         // 확정 창 [s]
  double go_ratio = 0.0;       // 창 안 초록 비율이 이 값 이상이면 GO
  double stop_ratio = 0.0;     // 색이 보인 프레임 중 빨강+노랑 비율이 이 값 이상이면 GO 해제 (모름은 빼고 셈)
  int min_frames = 0;          // 창 안 프레임이 이보다 적으면 GO 확정 안 함
  int release_frames = 0;      // GO 해제에 필요한 창 안 빨강+노랑 최소 장수 (몸체가 반쯤 가려져도 해제되게 적게)
  double blind_timeout = 0.0;  // [s] 0 = 끔
  double cap_timeout = 0.0;    // [s] 0 = 끔
};

// 값이 틀리면 std::invalid_argument
void validate(const JudgeParams & p);

struct FrameResult
{
  Color color = Color::UNKNOWN;
  bool body_found = false;
  Det body;                    // body_found 일 때 고른 몸체
  float lamp_score = 0.0F;     // color 가 UNKNOWN 이 아닐 때 그 불빛 점수
};

// 한 프레임 판정. prev_body: 직전에 고른 몸체 (없으면 nullptr)
FrameResult judge_frame(const std::vector<Det> & dets, const JudgeParams & p, const Det * prev_body);

struct JudgeStatus
{
  Color color = Color::UNKNOWN;    // 창으로 확정한 색
  bool go = false;
  GoReason reason = GoReason::NONE;
  int n = 0;                       // 창 안 프레임 수
  double green_ratio = 0.0;
  double stop_ratio = 0.0;         // 빨강+노랑 / 색이 보인 프레임
  FrameResult last;                // 마지막 프레임 판정
  bool seen = false;               // 초기화 뒤 몸체를 한 번이라도 봤나
  double elapsed = 0.0;            // 초기화 뒤 첫 프레임부터 [s]
};

class TrafficLightJudge
{
public:
  explicit TrafficLightJudge(const JudgeParams & p);   // validate()
  // M1 진입·RUN_WAITING·M1 이탈 때: GO·창·고른 몸체·타이머 전부 처음부터
  void reset();
  // 검출 한 장. stamp = DetectionArray.header.stamp [s]
  const JudgeStatus & on_frame(double stamp, const std::vector<Det> & dets);
  // 검출이 끊김: 창을 비워 색은 모름. GO 는 그대로
  void on_input_lost();
  const JudgeStatus & status() const {return st_;}

private:
  struct Sample
  {
    double t;
    Color c;
  };

  JudgeParams p_;
  JudgeStatus st_;
  std::deque<Sample> win_;
  std::optional<Det> prev_body_;
  std::optional<double> t0_;       // 초기화 뒤 첫 프레임 시각
  std::optional<double> last_t_;   // 직전 프레임 시각 (시간 역행 감지)
};

}  // namespace ar_traffic_light
