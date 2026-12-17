// 서행 구간 판단 (ROS 없음, 헤더만). 미션 노드가 없는 서행 미션(5 방지턱, 6 서행 유도선)에서
// 주행 중이면 /ar/control/slow 를 보내게 한다. 규칙: 경로로 못 하는 동작(서행)만 Bool 로 control 에 직접.
#pragma once

#include <algorithm>
#include <cstdint>
#include <vector>

namespace ar_slow_zone
{

struct Decision
{
  bool publish = false;   // 이번에 보낼지
  bool slow = false;      // 보낼 값
};

class SlowZone
{
public:
  explicit SlowZone(std::vector<uint8_t> missions) : missions_(std::move(missions)) {}

  // MissionState 한 번 (mission_id, run_state). 서행 미션 + RUN_DRIVING(1) 이면 계속 true,
  // 벗어나는 순간 false 를 한 번 보내고 그 뒤엔 보내지 않는다 (control 은 0.3 s 안 오면 어차피 끔)
  Decision update(uint8_t mission_id, uint8_t run_state)
  {
    constexpr uint8_t kRunDriving = 1;
    const bool want = run_state == kRunDriving &&
      std::find(missions_.begin(), missions_.end(), mission_id) != missions_.end();
    Decision d;
    d.slow = want;
    d.publish = want || was_;
    was_ = want;
    return d;
  }

private:
  std::vector<uint8_t> missions_;
  bool was_ = false;
};

}  // namespace ar_slow_zone
