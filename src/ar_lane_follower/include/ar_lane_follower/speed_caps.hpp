#pragma once

#include <vector>

namespace ar_lane_follower
{
// 미션별 차선 주행 속도 상한 [m/s] (0 = 없음). 표는 [미션 번호, 속도, ...] 쌍
double mission_speed_cap(const std::vector<double> & next_tbl, const std::vector<double> & cur_tbl,
  int mission_id, int next_id, bool driving);
}  // namespace ar_lane_follower
