#pragma once

namespace ar_mission_manager
{

// odom 위치 샘플에서 이동 거리를 뽑는다 (ROS 없음).
// 한 번에 max_jump 보다 크게 변하면 (드라이버 재시작, 순간 튐) 거리로 치지 않고 기준점만 옮긴다.
// NaN/inf 샘플은 무시한다.
class OdomDistance
{
public:
  explicit OdomDistance(double max_jump = 1.0);
  double update(double x, double y);  // 첫 샘플은 0
  void reset();                       // 다음 샘플을 첫 샘플로

private:
  double max_jump_;
  bool has_prev_ = false;
  double px_ = 0.0;
  double py_ = 0.0;
};

}  // namespace ar_mission_manager
