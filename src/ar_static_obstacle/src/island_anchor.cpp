#include "ar_static_obstacle/island_anchor.hpp"

#include <algorithm>
#include <cmath>

namespace ar_static_obstacle
{

void IslandAnchor::reset()
{
  have_ = cam_ok_ = anchored_ = false;
  scans_ = 0;
  ray_.reset();
}

bool IslandAnchor::on_ray(double s, double d) const
{
  if (!ray_) {return false;}
  const double ang = std::atan2(d - ray_->from.y, s - ray_->from.x) - ray_->dir;
  return std::abs(std::atan2(std::sin(ang), std::cos(ang))) <= cfg_.cam_tol;
}

void IslandAnchor::on_camera(const Point2 & cam_sd, double dir)
{
  ray_ = Ray{cam_sd, dir};
  if (have_ && on_ray(cs_, cd_)) {cam_ok_ = true;}
}

std::optional<double> IslandAnchor::update(const std::vector<Obstacle> & clusters, const Line & center, double island_ref)
{
  // 조건 1·2 를 채우는 덩어리. 카메라가 본 반직선 위에 있는 것이 있으면 그중 가장 앞의 것
  // (표지판이 두 개 서 있으면 섬 끝은 앞의 것 바로 앞이다. bag 183725: 0.24 m 간격 두 덩어리 중 뒤의 것을 잡아 섬을 0.2 m 뒤로 놓았다),
  // 없으면 도면 위치에 가장 가까운 것 (반직선 밖의 것은 장애물 모서리 조각일 수 있어 앞의 것을 고르지 않는다)
  const Obstacle * best = nullptr;
  double best_key = 1e9;
  bool best_on_ray = false;
  for (const auto & c : clusters) {
    const double len = c.x_max - c.x_min, wid = c.y_max - c.y_min;
    if (len > cfg_.max_size || wid > cfg_.max_size) {continue;}
    const double s = 0.5 * (c.x_min + c.x_max), d = 0.5 * (c.y_min + c.y_max);
    if (std::abs(c.x_min - island_ref) > cfg_.window) {continue;}
    if (std::abs(d - (center.slope * s + center.offset)) > cfg_.lane_width) {continue;}
    const bool ray = on_ray(s, d);
    const double key = ray ? c.x_min : std::abs(c.x_min - island_ref);
    if ((ray && !best_on_ray) || (ray == best_on_ray && key < best_key)) {best_key = key; best = &c; best_on_ray = ray;}
  }
  if (!best) {
    if (!anchored_) {have_ = false; scans_ = 0; cam_ok_ = false;}   // 연속이 끊겼다 (확정 뒤에는 안 보여도 유지)
    return std::nullopt;
  }
  const double s = 0.5 * (best->x_min + best->x_max), d = 0.5 * (best->y_min + best->y_max);
  const bool same = have_ && std::hypot(s - cs_, d - cd_) <= cfg_.track_tol;
  // 확정한 표지판과 다른 자리의 덩어리: 카메라 반직선 위에 있고 더 앞에 나타난 것만 새 후보로 본다 (조건을 다시 채우면 그쪽으로 옮긴다)
  if (!same && anchored_ && !(best_on_ray && best->x_min < sign_s_ - sign_r_ - cfg_.track_tol)) {return std::nullopt;}
  if (!same) {scans_ = 0; cam_ok_ = false;}
  have_ = true;
  ++scans_;
  cs_ = s;
  cd_ = d;
  // 앞면·반지름은 지금까지 본 것 중 가장 앞·가장 큰 값 (멀리서는 받침 일부만 찍힌다)
  front_ = same ? std::min(front_, best->x_min) : best->x_min;
  radius_ = 0.5 * std::max(best->x_max - best->x_min, best->y_max - best->y_min);
  if (best_on_ray) {cam_ok_ = true;}
  if (scans_ < cfg_.min_scans || !cam_ok_) {return std::nullopt;}
  const double tip = front_ - (std::sqrt(2.0) - 1.0) * radius_;
  if (std::abs(tip - island_ref) > cfg_.window) {return std::nullopt;}   // 조건 5
  // 여기부터 이 후보가 확정한 표지판이다 (자리·반지름을 기억: 차로 중심선 보정·상자 거르기에 쓴다)
  sign_s_ = cs_;
  sign_d_ = cd_;
  sign_r_ = radius_;
  if (anchored_ && std::abs(tip - island_s_) < 0.02) {return std::nullopt;}   // 2 cm 안 바뀌면 그대로 (경로가 흔들리지 않게)
  anchored_ = true;
  island_s_ = tip;
  return tip;
}

std::vector<Obstacle> IslandAnchor::filter(const std::vector<Obstacle> & clusters) const
{
  if (!anchored_) {return clusters;}
  std::vector<Obstacle> out;
  for (const auto & c : clusters) {
    const double s = 0.5 * (c.x_min + c.x_max), d = 0.5 * (c.y_min + c.y_max);
    const bool small = c.x_max - c.x_min <= cfg_.max_size && c.y_max - c.y_min <= cfg_.max_size;
    if (small && std::hypot(s - sign_s_, d - sign_d_) <= cfg_.track_tol + sign_r_) {continue;}
    out.push_back(c);
  }
  return out;
}

}  // namespace ar_static_obstacle
