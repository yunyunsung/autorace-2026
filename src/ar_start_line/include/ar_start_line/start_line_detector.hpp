#pragma once

#include <deque>
#include <utility>
#include <vector>

#include "ar_ground_vision/stopline_tracker.hpp"

namespace ar_start_line
{

// 흰 시작선 알림 (ROS 없음).
//
// 흰 가로선 마스크(sl)에서 찾은 띠를 odom 경로 길이 위 위치로 묶고(ar_ground_vision::StopLineTracker),
// 기준점(앞바퀴)이 그 선에 닿는 순간 한 번 알린다. 미션 매니저는 이 알림이 다음 미션 s_start 의 거리 창 안이면
// 그 미션에 들어가고 진행 거리 s 를 도면 값으로 다시 맞춘다 (창 밖이면 무시).
// 카메라는 뒷축 앞 약 0.58 m 부터 보므로, 선이 화면 아래로 사라진 뒤 마지막 구간은 odom 으로 센다.
struct DetectorParams
{
  double ref_x = 0.20;         // 뒷축 → 기준점 [m]. missions.yaml 의 s 는 앞바퀴 기준 (앞바퀴를 체커기 선에 놓고 출발)
  double odom_scale = 1.0;     // 실제 거리 / odom 거리
  ar_ground_vision::TrackerParams tracker;
};

struct LineEvent
{
  double pos = 0.0;   // 선 위치 (odom 경로 길이) [m]
  int hits = 0;       // 그 선을 본 횟수
  double lag = 0.0;   // 기준점이 선을 지난 거리 (알림이 늦은 만큼) [m]
};

class StartLineDetector
{
public:
  explicit StartLineDetector(const DetectorParams & p);

  // 주행 중이 아니면 선을 모으지 않는다. 주행이 (다시) 시작되면 처음부터
  void set_driving(bool driving);
  void on_odom(double t, double x, double y);
  // t_img: 마스크 header 시각. odom 버퍼로 그 시각의 경로 길이를 구해 추적기에 넣는다
  void on_bands(double t_img, const std::vector<ar_ground_vision::Band> & bands);
  // 기준점이 새로 닿은 선이 있으면 true (한 번에 하나, 가까운 것부터)
  bool step(LineEvent & ev);

  // 아직 알리지 않은 확인된 선(min_hits 이상) 중 기준점(앞바퀴) 앞에서 가장 가까운 선까지 거리 [m].
  // 미션 매니저가 미션별 '미리 시작 거리' 와 비교해 선에 닿기 전에 진입한다. 없으면 false
  bool nearest_ahead(double & dist) const;

  double s() const {return s_;}
  const ar_ground_vision::StopLineTracker & tracker() const {return tracker_;}

private:
  bool s_at(double t, double & s) const;
  bool already_fired(double pos) const;
  void reset();

  DetectorParams p_;
  ar_ground_vision::StopLineTracker tracker_;
  bool driving_ = false;
  bool have_odom_ = false;
  double t_ = 0.0, x_ = 0.0, y_ = 0.0, s_ = 0.0, v_ = 0.0;
  std::deque<std::pair<double, double>> hist_;   // (t, s) 최근 몇 초
  std::vector<double> fired_;                    // 이미 알린 선 위치
};

}  // namespace ar_start_line
