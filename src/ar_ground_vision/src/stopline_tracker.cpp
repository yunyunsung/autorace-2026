#include "ar_ground_vision/stopline_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace ar_ground_vision
{

StopLineTracker::StopLineTracker(const TrackerParams & p)
: p_(p) {}

void StopLineTracker::add(double s_img, const std::vector<Band> & bands)
{
  for (const Band & b : bands) {
    if (b.clipped || b.x_near > p_.meas_x_max || b.x_near <= 0.0) {continue;}
    const double pos = s_img + b.x_near;
    LineCluster * best = nullptr;
    for (auto & c : clusters_) {
      if (std::abs(c.pos - pos) <= p_.assoc_gate &&
        (best == nullptr || std::abs(c.pos - pos) < std::abs(best->pos - pos)))
      {
        best = &c;
      }
    }
    if (best == nullptr) {
      clusters_.emplace_back();
      best = &clusters_.back();
    }
    LineCluster m;
    m.hits = 1;
    m.w_all = 1.0 / (b.x_near * b.x_near);
    m.sum_all = m.w_all * pos;
    if (b.x_near <= p_.pos_x_max) {
      m.near_hits = 1;
      m.w_near = m.w_all;
      m.sum_near = m.sum_all;
    }
    merge_into(*best, m);
  }
  clusters_.erase(std::remove_if(clusters_.begin(), clusters_.end(),
    [&](const LineCluster & c) {return c.pos < s_img - p_.forget_behind;}), clusters_.end());
  std::sort(clusters_.begin(), clusters_.end(),
    [](const LineCluster & a, const LineCluster & b) {return a.pos < b.pos;});
  // 가까운 측정이 들어와 위치가 옮겨지면 이웃 묶음과 가까워질 수 있다 → 합친다
  for (size_t i = 1; i < clusters_.size(); ) {
    if (clusters_[i].pos - clusters_[i - 1].pos <= p_.assoc_gate) {
      merge_into(clusters_[i - 1], clusters_[i]);
      clusters_.erase(clusters_.begin() + static_cast<std::ptrdiff_t>(i));
    } else {
      ++i;
    }
  }
}

void StopLineTracker::merge_into(LineCluster & a, const LineCluster & b)
{
  a.hits += b.hits;
  a.near_hits += b.near_hits;
  a.w_all += b.w_all;
  a.sum_all += b.sum_all;
  a.w_near += b.w_near;
  a.sum_near += b.sum_near;
  a.pos = a.w_near > 0.0 ? a.sum_near / a.w_near : a.sum_all / a.w_all;
}

bool StopLineTracker::has_partner(const LineCluster & c) const
{
  for (const auto & o : clusters_) {
    const double gap = o.pos - c.pos;
    if (o.hits >= p_.partner_min_hits && gap >= p_.pair_gap_min && gap <= p_.pair_gap_max) {
      return true;
    }
  }
  return false;
}

StopTarget StopLineTracker::target(double s_min) const
{
  StopTarget t;
  for (const auto & c : clusters_) {   // pos 오름차순
    if (c.hits < p_.min_hits || c.pos < s_min) {continue;}
    t.has = true;
    t.confirmed = has_partner(c);
    t.pos = c.pos;
    t.hits = c.hits;
    break;
  }
  return t;
}

}  // namespace ar_ground_vision
