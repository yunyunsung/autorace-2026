#include "ar_lane_follower/speed_caps.hpp"

#include <algorithm>

namespace ar_lane_follower
{
// 다음 미션 표: 다음 미션이 그 번호이고 지금은 그 미션이 아닐 때 (앞 미션·미션 사이에서 미리 맞춤).
// 지금 미션 표: 지금 미션이 그 번호일 때. 둘 다 걸리면 작은 값
double mission_speed_cap(const std::vector<double> & next_tbl, const std::vector<double> & cur_tbl,
  int mission_id, int next_id, bool driving)
{
  if (!driving) {return 0.0;}
  double cap = 0.0;
  auto take = [&cap](double v) {cap = cap > 0.0 ? std::min(cap, v) : v;};
  for (size_t i = 0; i + 1 < next_tbl.size(); i += 2) {
    const int id = static_cast<int>(next_tbl[i]);
    if (next_id == id && mission_id != id) {take(next_tbl[i + 1]);}
  }
  for (size_t i = 0; i + 1 < cur_tbl.size(); i += 2) {
    if (mission_id == static_cast<int>(cur_tbl[i])) {take(cur_tbl[i + 1]);}
  }
  return cap;
}
}  // namespace ar_lane_follower
