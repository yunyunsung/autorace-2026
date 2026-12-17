#include "ar_parking/cell_occupancy.hpp"

#include <algorithm>
#include <cmath>

namespace ar_parking
{

CellOccupancy::CellOccupancy(const ParkingMapConfig & m, const CellScanParams & p)
: p_(p)
{
  // 주차 좌표 P: x = 도면 X − 시작선, y = 회랑 중심 − 도면 Y (남쪽이 음수). parking_map.cpp 와 같은 식
  const double y_top = m.lane_center_y - m.cell_top_y - m.line_half_width;
  const double y_bot = m.lane_center_y - m.cell_mid_y + m.line_half_width;
  for (int k = 0; k < 3; ++k) {
    const double xl = m.cell_col_x[k] - m.start_line_x, xr = m.cell_col_x[k + 1] - m.start_line_x;
    region_[k] = Box{xl + p.cell_inset, xr - p.cell_inset, y_bot, y_top};
    center_[k] = Point2{0.5 * (xl + xr), 0.5 * (y_bot + y_top)};
  }
}

void CellOccupancy::reset()
{
  for (int k = 0; k < 3; ++k) {
    stats_[k] = CellStats{};
    has_box_[k] = false;
  }
  scans_ = 0;
}

void CellOccupancy::add_scan(
  const Pose2D & pose, const std::vector<float> & ranges, double angle_min, double angle_increment)
{
  ++scans_;
  const double yaw = p_.lidar_yaw_deg * std::acos(-1.0) / 180.0;
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double ox = pose.x + c * p_.lidar_x - s * p_.lidar_y;
  const double oy = pose.y + s * p_.lidar_x + c * p_.lidar_y;
  for (int k = 0; k < 3; ++k) {
    if (std::hypot(center_[k].x - ox, center_[k].y - oy) > p_.judge_range) {continue;}
    const Box & rg = region_[k];
    bool seen = false;
    int through = 0;
    std::vector<Point2> hits;   // 칸 안에서 멈춘 빔 끝점 (각도 순)
    for (size_t i = 0; i < ranges.size(); ++i) {
      const double th = pose.yaw + yaw + angle_min + static_cast<double>(i) * angle_increment;
      const double d[2] = {std::cos(th), std::sin(th)}, o[2] = {ox, oy};
      const double lo[2] = {rg.x_min, rg.y_min}, hi[2] = {rg.x_max, rg.y_max};
      double t0 = 0.0, t1 = 1e9;
      bool cross = true;
      for (int a = 0; a < 2 && cross; ++a) {
        if (std::abs(d[a]) < 1e-12) {
          if (o[a] < lo[a] || o[a] > hi[a]) {cross = false;}
        } else {
          double u = (lo[a] - o[a]) / d[a], v = (hi[a] - o[a]) / d[a];
          if (u > v) {std::swap(u, v);}
          t0 = std::max(t0, u);
          t1 = std::min(t1, v);
          if (t0 > t1) {cross = false;}
        }
      }
      if (!cross) {continue;}
      const double r = ranges[i];
      const bool returned = std::isfinite(r) && r > p_.range_min;
      if (returned && r < t0) {continue;}   // 칸에 닿기 전에 다른 물체에 막힌 빔: 이 칸을 못 봄
      seen = true;
      if (returned && r <= t1) {
        hits.push_back({ox + r * d[0], oy + r * d[1]});
      } else if (t1 - t0 >= p_.through_len) {
        ++through;
      }
    }
    if (!seen) {continue;}
    CellStats & st = stats_[k];
    ++st.seen_scans;
    st.through_beams += through;
    // 이웃한 끝점끼리 cluster_dist 안이면 한 덩어리. min_pts 이상인 덩어리가 있으면 hit 스캔
    bool hit_scan = false;
    size_t i0 = 0;
    for (size_t i = 1; i <= hits.size(); ++i) {
      const bool brk = i == hits.size() ||
        std::hypot(hits[i].x - hits[i - 1].x, hits[i].y - hits[i - 1].y) > p_.cluster_dist;
      if (!brk) {continue;}
      if (static_cast<int>(i - i0) >= p_.min_pts) {
        hit_scan = true;
        for (size_t j = i0; j < i; ++j) {
          if (!has_box_[k]) {
            box_[k] = Box{hits[j].x, hits[j].x, hits[j].y, hits[j].y};
            has_box_[k] = true;
          } else {
            box_[k].x_min = std::min(box_[k].x_min, hits[j].x);
            box_[k].x_max = std::max(box_[k].x_max, hits[j].x);
            box_[k].y_min = std::min(box_[k].y_min, hits[j].y);
            box_[k].y_max = std::max(box_[k].y_max, hits[j].y);
          }
        }
      }
      i0 = i;
    }
    if (hit_scan) {
      ++st.hit_scans;
      ++st.consec_hits;
      st.max_consec = std::max(st.max_consec, st.consec_hits);
    } else {
      st.consec_hits = 0;
    }
  }
}

CellState CellOccupancy::state(int col) const
{
  const CellStats & st = stats_[col - 1];
  if (st.seen_scans == 0) {return CellState::kUnsure;}
  if (st.hit_ratio() >= p_.blocked_ratio && st.max_consec >= p_.blocked_consec) {return CellState::kBlocked;}
  if (st.hit_ratio() <= p_.free_ratio && st.seen_scans >= p_.free_min_scans && st.through_beams > 0) {
    return CellState::kFree;
  }
  return CellState::kUnsure;
}

const CellStats & CellOccupancy::stats(int col) const {return stats_[col - 1];}

bool CellOccupancy::box(int col, Box & out) const
{
  if (!has_box_[col - 1]) {return false;}
  out = box_[col - 1];
  return true;
}

}  // namespace ar_parking
