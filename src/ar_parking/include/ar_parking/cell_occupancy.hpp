#pragma once

#include <vector>

#include "ar_parking/parking_map.hpp"

namespace ar_parking
{

// 라이다로 1행 칸마다 막힘/빔/애매를 판정한다 (ROS 없음).
// 설계: docs/superpowers/specs/2026-11-17-parking-free-cell-design.md 7절. 문턱은 모두 초안 (bag 으로 보정)
struct CellScanParams
{
  double lidar_x = 0.198;       // 뒷축 중앙 → 라이다 회전축 [m]
  double lidar_y = 0.0;         // 왼쪽 + [m]
  double lidar_yaw_deg = -2.0;
  double range_min = 0.05;      // 이보다 가깝거나 유한하지 않은 값은 "안 돌아온 빔"
  double cell_inset = 0.08;     // 칸 세로선에서 안으로 줄이는 폭 [m] (위치 오차로 옆 칸 LIMO 가 넘어오지 않게)
  double judge_range = 1.5;     // 라이다 → 칸 중심이 이 안일 때만 그 칸을 판정 [m]
  double through_len = 0.20;    // 칸 안을 이만큼 지나고 안 멈춘 빔 = 관통 빔 [m]
  double cluster_dist = 0.08;   // 같은 덩어리로 묶는 점 간격 [m] (3차선 미션과 같음)
  int min_pts = 3;              // 덩어리 최소 점 수
  double blocked_ratio = 0.5;   // 막힘: 본 스캔 중 덩어리가 찍힌 비율이 이 이상
  int blocked_consec = 2;       //        + 연속 이만큼 스캔
  double free_ratio = 0.1;      // 빔: 비율이 이 이하
  int free_min_scans = 10;      //      + 본 스캔이 이만큼 이상 + 관통 빔 있음
};

enum class CellState { kUnsure, kFree, kBlocked };

struct CellStats
{
  int seen_scans = 0;      // 빔이 칸 영역을 하나라도 지난 스캔 수
  int hit_scans = 0;       // 그중 칸 안에 덩어리가 찍힌 스캔 수
  int consec_hits = 0;     // 지금 연속 hit 스캔 수
  int max_consec = 0;      // 연속 hit 스캔 최대
  int through_beams = 0;   // 관통 빔 누적
  double hit_ratio() const {return seen_scans > 0 ? static_cast<double>(hit_scans) / seen_scans : 0.0;}
};

struct Box
{
  double x_min, x_max, y_min, y_max;
};

class CellOccupancy
{
public:
  CellOccupancy(const ParkingMapConfig & map, const CellScanParams & p);
  void reset();
  // rear_axle: 스캔 시각의 뒷축 자세 (P). ranges·각도는 LaserScan 그대로
  void add_scan(const Pose2D & rear_axle, const std::vector<float> & ranges, double angle_min,
    double angle_increment);
  CellState state(int col) const;          // col 1~3
  const CellStats & stats(int col) const;
  bool box(int col, Box & out) const;      // 덩어리 점들의 범위 (P). 없으면 false
  int scans() const {return scans_;}       // reset 뒤 add_scan 횟수
  const CellScanParams & params() const {return p_;}

private:
  CellScanParams p_;
  Box region_[3];      // 열마다 판정 영역 (세로선에서 cell_inset 줄임)
  Point2 center_[3];
  CellStats stats_[3];
  Box box_[3];
  bool has_box_[3] = {false, false, false};
  int scans_ = 0;
};

}  // namespace ar_parking
