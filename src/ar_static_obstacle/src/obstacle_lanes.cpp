#include "ar_static_obstacle/obstacle_lanes.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ar_static_obstacle
{

double center_at(const std::vector<Point2> & c, double x)
{
  if (c.empty()) {
    return 0.0;
  }
  if (c.size() == 1) {
    return c[0].y;
  }
  // 끝 구간 기울기로 연장하거나, 들어 있는 구간에서 보간
  size_t i = 1;
  while (i + 1 < c.size() && c[i].x < x) {
    ++i;
  }
  const Point2 & a = c[i - 1];
  const Point2 & b = c[i];
  const double dx = b.x - a.x;
  if (std::abs(dx) < 1e-9) {
    return b.y;
  }
  return a.y + (b.y - a.y) * (x - a.x) / dx;
}

double lane_center(const std::vector<Point2> & center, double x, int lane, int current_lane, double lane_width)
{
  return center_at(center, x) + (current_lane - lane) * lane_width;
}

double band_left(const std::vector<Point2> & center, double x, int current_lane, const PerceptionConfig & cfg)
{
  return lane_center(center, x, 0, current_lane, cfg.lane_width) + cfg.lane_width / 2.0 + cfg.edge_margin;
}

double band_right(const std::vector<Point2> & center, double x, int current_lane, const PerceptionConfig & cfg)
{
  return lane_center(center, x, cfg.lane_count - 1, current_lane, cfg.lane_width) - cfg.lane_width / 2.0 -
         cfg.edge_margin;
}

std::vector<Point2> roi_filter(
  const std::vector<Point2> & pts, const std::vector<Point2> & center, int current_lane,
  const PerceptionConfig & cfg)
{
  std::vector<Point2> out;
  out.reserve(pts.size());
  for (const auto & p : pts) {
    if (p.x >= 0.0 && p.x <= cfg.x_max && p.y <= band_left(center, p.x, current_lane, cfg) &&
      p.y >= band_right(center, p.x, current_lane, cfg))
    {
      out.push_back(p);
    }
  }
  return out;
}

std::vector<Obstacle> cluster_points(const std::vector<Point2> & pts, const PerceptionConfig & cfg)
{
  // 점이 수백 개라 O(n²) single linkage 로 충분하다
  const double d2 = cfg.cluster_dist * cfg.cluster_dist;
  std::vector<int> label(pts.size(), -1);
  std::vector<Obstacle> out;
  std::vector<size_t> stack;
  int next = 0;
  for (size_t s = 0; s < pts.size(); ++s) {
    if (label[s] >= 0) {
      continue;
    }
    Obstacle o{pts[s].x, pts[s].x, pts[s].y, pts[s].y, 0, {}};
    label[s] = next;
    stack.assign(1, s);
    while (!stack.empty()) {
      const size_t i = stack.back();
      stack.pop_back();
      ++o.n;
      o.x_min = std::min(o.x_min, pts[i].x);
      o.x_max = std::max(o.x_max, pts[i].x);
      o.y_min = std::min(o.y_min, pts[i].y);
      o.y_max = std::max(o.y_max, pts[i].y);
      for (size_t j = 0; j < pts.size(); ++j) {
        if (label[j] < 0) {
          const double dx = pts[i].x - pts[j].x, dy = pts[i].y - pts[j].y;
          if (dx * dx + dy * dy <= d2) {
            label[j] = next;
            stack.push_back(j);
          }
        }
      }
    }
    ++next;
    if (o.n >= cfg.min_pts) {
      out.push_back(o);
    }
  }
  std::sort(out.begin(), out.end(), [](const Obstacle & a, const Obstacle & b) {return a.x_min < b.x_min;});
  return out;
}

void assign_lanes(
  std::vector<Obstacle> & obstacles, const std::vector<Point2> & center, int current_lane,
  const PerceptionConfig & cfg)
{
  const double half = cfg.ego_half_width + cfg.side_clearance;   // 차선 중앙을 달릴 때의 통로 반폭
  for (auto & o : obstacles) {
    o.lanes.clear();
    for (int k = 0; k < cfg.lane_count; ++k) {
      const double c = lane_center(center, o.x_min, k, current_lane, cfg.lane_width);
      if (o.y_max > c - half && o.y_min < c + half) {
        o.lanes.push_back(k);
      }
    }
  }
}

std::vector<double> free_distance(const std::vector<Obstacle> & obstacles, const PerceptionConfig & cfg)
{
  std::vector<double> free(static_cast<size_t>(std::max(cfg.lane_count, 0)), cfg.x_max);
  for (const auto & o : obstacles) {
    if (o.x_max < cfg.free_x_min) {
      continue;
    }
    for (int k : o.lanes) {
      free[static_cast<size_t>(k)] = std::min(free[static_cast<size_t>(k)], o.x_min);
    }
  }
  return free;
}

LaneScene analyze(
  const std::vector<Point2> & lidar, const std::vector<Point2> & center, int current_lane,
  const PerceptionConfig & cfg)
{
  LaneScene s;
  s.obstacles = cluster_points(roi_filter(lidar, center, current_lane, cfg), cfg);
  assign_lanes(s.obstacles, center, current_lane, cfg);
  s.free_dist = free_distance(s.obstacles, cfg);
  return s;
}

std::vector<Point2> line_to_center(const Line & line, double x_end)
{
  return {{0.0, line.offset}, {x_end, line.slope * x_end + line.offset}};
}

}  // namespace ar_static_obstacle
