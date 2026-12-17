#pragma once

#include <cstdint>

namespace ar_ground_vision
{

// HybridNets 차선(ll)·흰 가로선(sl) 마스크 짝짓기 (ROS 없음, 메시지 포인터 형 M 은 아무거나).
// 차선 노드는 같은 영상에서 둘을 잇달아 내고 header 시각이 같다 → 시각이 같은 둘을 한 번만 내보낸다.
// sl 이 sl_timeout [s] 넘게 안 오면(흰 가로선 출력이 없는 옛 엔진, 노드 문제) ll 만 내보낸다:
// 칸 선 정합은 되지만 시작선은 못 잡으니 부르는 쪽에서 경고한다.
template<class M>
class MaskPairer
{
public:
  struct Pair
  {
    M ll, sl;              // ll 이 비어 있으면 처리할 것 없음. sl 은 비어 있을 수 있음
    int64_t stamp_ns = 0;  // 영상 header 시각
  };

  explicit MaskPairer(double sl_timeout)
  : sl_timeout_(sl_timeout) {}

  // now: 받은 시각 [s] (단조 증가면 아무 시계나)
  Pair on_ll(M ll, int64_t stamp_ns, double now)
  {
    ll_ = ll;
    ll_stamp_ = stamp_ns;
    if (sl_ && sl_stamp_ == stamp_ns) {return take();}
    if (sl_missing(now)) {
      Pair p{ll_, M{}, ll_stamp_};
      ll_ = M{};
      return p;
    }
    return {};
  }

  Pair on_sl(M sl, int64_t stamp_ns, double now)
  {
    sl_ = sl;
    sl_stamp_ = stamp_ns;
    seen_sl_ = true;
    last_sl_t_ = now;
    if (ll_ && ll_stamp_ == stamp_ns) {return take();}
    return {};
  }

  bool sl_missing(double now) const {return !seen_sl_ || now - last_sl_t_ > sl_timeout_;}

private:
  Pair take()
  {
    Pair p{ll_, sl_, ll_stamp_};
    ll_ = M{};
    sl_ = M{};
    return p;
  }

  double sl_timeout_;
  M ll_{}, sl_{};
  int64_t ll_stamp_ = 0, sl_stamp_ = 0;
  bool seen_sl_ = false;
  double last_sl_t_ = 0.0;
};

}  // namespace ar_ground_vision
