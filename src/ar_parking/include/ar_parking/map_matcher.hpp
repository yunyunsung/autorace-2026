#pragma once

#include <vector>

#include "ar_parking/parking_map.hpp"

namespace ar_parking
{

struct MatchParams
{
  double gate = 0.08;        // 점 ↔ 도면 선 거리 이보다 멀면 무시 [m]
  double reg = 20.0;         // 보이지 않는 방향은 고치지 않게 하는 정규화 (점 수 단위)
  int iters = 3;
  int min_inliers = 40;
  double search_range = 0.25;  // 위치를 모를 때 x 방향 탐색 범위 ± [m] (칸 세로선 간격 0.52 의 절반 안: 넘으면 다른 선에 맞을 수 있음)
  double search_step = 0.02;
};

struct MatchResult
{
  bool ok = false;
  Pose2D delta;          // P 좌표계 보정 (위치 이동 + 차 위치 기준 회전)
  int inliers = 0;
  double rms = 0.0;      // 보정 뒤 잔차 [m]
  double info[3] = {0, 0, 0};   // x, y, yaw 방향 정보량 (클수록 그 방향이 잘 보임)
};

// 영상 흰 점을 도면 흰 선에 맞추는 점-선 ICP (2D, 작은 보정). 칸 선이 보이면 위치·방향을 고친다.
class MapMatcher
{
public:
  MapMatcher(std::vector<Segment> lines, MatchParams p);

  // pose: 지금 추정한 뒷축 자세 (P), pts: 흰 점 (base_link)
  MatchResult match(const Pose2D & pose, const std::vector<Point2> & pts) const;
  // 위치를 모를 때: x 를 ±search_range 에서 훑어 흰 점이 가장 많이 맞는 곳을 찾은 뒤 match
  MatchResult search_x(const Pose2D & pose, const std::vector<Point2> & pts) const;

private:
  int count_inliers(const Pose2D & pose, const std::vector<Point2> & pts) const;
  // 점 p 와 가장 가까운 선: 거리 반환, n(법선)·r(부호 있는 거리)
  bool nearest(const Point2 & p, double & nx, double & ny, double & r) const;

  std::vector<Segment> lines_;
  MatchParams p_;
};

}  // namespace ar_parking
