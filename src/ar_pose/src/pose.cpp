#include "ar_pose/pose.hpp"

#include <cmath>

namespace ar_pose
{

double wrap(double a)
{
  const double two_pi = 2.0 * M_PI;
  return a + M_PI - two_pi * std::floor((a + M_PI) / two_pi) - M_PI;
}

Point2 Pose2D::to_world(const Point2 & p) const
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};
}

Point2 Pose2D::to_base(const Point2 & p) const
{
  const double dx = p.x - x, dy = p.y - y;
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * dx + s * dy, -s * dx + c * dy};
}

void OdomBuffer::push(double t, const Pose2D & pose)
{
  buf_.push_back({t, pose});
  while (!buf_.empty() && t - buf_.front().t > horizon_) {
    buf_.pop_front();
  }
}

std::optional<Pose2D> OdomBuffer::latest() const
{
  if (buf_.empty()) {return std::nullopt;}
  return buf_.back().pose;
}

std::optional<Pose2D> OdomBuffer::at(double t) const
{
  if (buf_.empty()) {return std::nullopt;}
  if (t <= buf_.front().t) {return buf_.front().pose;}
  if (t >= buf_.back().t) {return buf_.back().pose;}
  for (size_t i = 1; i < buf_.size(); ++i) {
    if (buf_[i].t >= t) {
      const Entry & e0 = buf_[i - 1];
      const Entry & e1 = buf_[i];
      const double a = (t - e0.t) / std::max(e1.t - e0.t, 1e-6);
      return Pose2D{e0.pose.x + a * (e1.pose.x - e0.pose.x), e0.pose.y + a * (e1.pose.y - e0.pose.y),
        e0.pose.yaw + a * wrap(e1.pose.yaw - e0.pose.yaw)};
    }
  }
  return buf_.back().pose;
}

}  // namespace ar_pose
