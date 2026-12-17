// 방지턱 통과 판단 (11-16). ROS 를 모른다. IMU 기울기(자세 피치) [deg] 만 본다.
//
// 기울기가 직전 기준(base_window 중 마지막 0.3 s 를 뺀 구간의 중앙값)에서 front_sign 쪽으로 tilt 이상 바뀌면 방지턱에
//   앞바퀴가 올라탄 것으로 보고, hold 초 뒤 통과로 본다. 올라감·내려감을 나눠 보지 않는다.
// 한쪽(front_sign)만 보는 이유: 서행 시작 감속(1.1 → 0.2 m/s) 때 IMU 기울기는 늘 + 쪽으로 약 2.4° 올라간 채 머문다
//   (1.1 m/s 에서 −2.6°, 0.2 에서 −0.2° 로 읽힘). 양쪽을 보면 서행 시작하자마자 걸린다.
// 실차 11-16 앞바퀴 기울기 (기준 대비): 15:07 −3.2°, 15:23 −3.3°, 15:30 −1.8° (같은 방지턱인데 크기가 달라
//   앞·뒷바퀴 순서로 보던 판단은 15:30 에 뒷바퀴 +0.9° 를 놓쳤다). 뒷바퀴까지 다 넘는 데 앞바퀴 신호 뒤 약 1.3~1.4 s.
// 15:30 bag: 기준 1.0° 로 방지턱 미션 중 실제 방지턱에서만 한 번 걸림 (다른 곳 걸림은 0.1 m/s 안팎으로 서거나 출발할 때뿐)
#pragma once

#include <algorithm>
#include <deque>
#include <utility>
#include <vector>

namespace ar_slow_zone
{

struct BumpConfig
{
  double tilt_deg = 1.0;      // 판단 기울기 변화 [deg]
  double base_window = 1.0;   // 기준을 잡는 직전 구간 [s] (마지막 0.3 s 는 뺀다)
  double hold = 3.0;          // 감지 뒤 통과까지 [s]
  int front_sign = -1;        // 앞바퀴가 올라탈 때 기울기 부호 (이 차 −1)
};

class BumpDetector
{
public:
  explicit BumpDetector(const BumpConfig & cfg = {}) : cfg_(cfg) {}

  void start()
  {
    active_ = true;
    passed_ = false;
    seen_ = false;
    hist_.clear();
  }
  void stop() {active_ = false;}
  bool active() const {return active_;}

  // t [s], pitch [deg]. 통과로 판단한 순간 한 번 true
  bool on_pitch(double t, double pitch)
  {
    if (!active_ || passed_) {return false;}
    if (seen_) {
      if (t - t_seen_ >= cfg_.hold) {
        passed_ = true;
        return true;
      }
      return false;
    }
    hist_.emplace_back(t, pitch);
    while (!hist_.empty() && hist_.front().first < t - cfg_.base_window - 0.1) {hist_.pop_front();}
    std::vector<double> v;
    for (const auto & h : hist_) {
      if (h.first >= t - cfg_.base_window && h.first <= t - 0.3) {v.push_back(h.second);}
    }
    if (v.size() < 10) {return false;}
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    const double d = pitch - v[v.size() / 2];
    if ((cfg_.front_sign < 0 ? -d : d) >= cfg_.tilt_deg) {
      seen_ = true;
      t_seen_ = t;
      change_ = d;
    }
    return false;
  }

  bool seen() const {return seen_;}
  double change() const {return change_;}   // 감지한 기울기 변화 (기준 대비) [deg]

private:
  BumpConfig cfg_;
  bool active_ = false, passed_ = false, seen_ = false;
  std::deque<std::pair<double, double>> hist_;
  double t_seen_ = 0.0, change_ = 0.0;
};

}  // namespace ar_slow_zone
