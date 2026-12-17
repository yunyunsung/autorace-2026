#include "ar_start_line/start_line_detector.hpp"

#include <algorithm>
#include <cmath>

namespace ar_start_line
{

StartLineDetector::StartLineDetector(const DetectorParams & p)
: p_(p), tracker_(p.tracker) {}

void StartLineDetector::reset()
{
  tracker_.reset();
  fired_.clear();
}

void StartLineDetector::set_driving(bool driving)
{
  if (driving && !driving_) {reset();}   // 출발·재출발: 앞서 본 선과 알림 기록을 버린다
  driving_ = driving;
}

void StartLineDetector::on_odom(double t, double x, double y)
{
  if (have_odom_) {
    const double dt = t - t_;
    const double ds = std::hypot(x - x_, y - y_);
    if (ds < 0.5) {   // 위치가 튀면(odom 재시작) 버림
      s_ += ds * p_.odom_scale;
      if (dt > 1e-4) {v_ = ds * p_.odom_scale / dt;}
    }
  }
  have_odom_ = true;
  t_ = t;
  x_ = x;
  y_ = y;
  hist_.emplace_back(t, s_);
  while (!hist_.empty() && hist_.front().first < t - 5.0) {hist_.pop_front();}
}

bool StartLineDetector::s_at(double t, double & s) const
{
  if (hist_.empty() || t < hist_.front().first) {return false;}
  if (t >= hist_.back().first) {   // 영상이 마지막 odom 보다 늦으면 속도로 조금만 연장
    s = hist_.back().second + v_ * std::min(t - hist_.back().first, 0.2);
    return true;
  }
  const auto it = std::upper_bound(hist_.begin(), hist_.end(), t,
    [](double tt, const std::pair<double, double> & h) {return tt < h.first;});
  const auto & b = *it;
  const auto & a = *(it - 1);
  const double f = b.first > a.first ? (t - a.first) / (b.first - a.first) : 1.0;
  s = a.second + f * (b.second - a.second);
  return true;
}

void StartLineDetector::on_bands(double t_img, const std::vector<ar_ground_vision::Band> & bands)
{
  if (!driving_) {return;}
  double s_img;
  if (!s_at(t_img, s_img)) {return;}
  tracker_.add(s_img, bands);
}

bool StartLineDetector::already_fired(double pos) const
{
  for (const double f : fired_) {
    if (std::abs(f - pos) <= p_.tracker.assoc_gate) {return true;}
  }
  return false;
}

bool StartLineDetector::nearest_ahead(double & dist) const
{
  if (!driving_) {return false;}
  const double ref = s_ + p_.ref_x;
  for (const auto & c : tracker_.clusters()) {   // pos 오름차순
    if (c.hits < p_.tracker.min_hits || c.pos <= ref || already_fired(c.pos)) {continue;}
    dist = c.pos - ref;
    return true;
  }
  return false;
}

bool StartLineDetector::step(LineEvent & ev)
{
  if (!driving_) {return false;}
  // 뒤로 멀리 간 알림 기록은 지운다 (추적기도 같은 거리에서 선을 지움)
  const double behind = s_ - p_.tracker.forget_behind - 0.5;
  fired_.erase(std::remove_if(fired_.begin(), fired_.end(), [behind](double f) {return f < behind;}),
    fired_.end());
  const double ref = s_ + p_.ref_x;
  for (const auto & c : tracker_.clusters()) {   // pos 오름차순: 가까운 것부터
    if (c.hits < p_.tracker.min_hits || c.pos > ref || already_fired(c.pos)) {continue;}
    fired_.push_back(c.pos);
    ev.pos = c.pos;
    ev.hits = c.hits;
    ev.lag = ref - c.pos;
    return true;
  }
  return false;
}

}  // namespace ar_start_line
