#pragma once

#include <cmath>

namespace ar_parking
{

// 멈춰 있는 동안(출발 대기, 신호등 정지 등) 자이로 z 평균을 바이어스로 잡는다 (ROS 없음)
class GyroBias
{
public:
  explicit GyroBias(double still_speed = 0.005, double min_time = 1.0)
  : still_speed_(still_speed), min_time_(min_time) {}

  void add(double gz, double vx, double dt)
  {
    if (!(dt > 0.0) || dt > 0.2 || !std::isfinite(gz) || std::abs(vx) > still_speed_) {
      return;
    }
    sum_ += gz * dt;
    time_ += dt;
    if (time_ >= min_time_) {
      bias_ = sum_ / time_;
      ready_ = true;
    }
  }
  bool ready() const {return ready_;}
  double bias() const {return ready_ ? bias_ : 0.0;}

private:
  double still_speed_, min_time_;
  double sum_ = 0.0, time_ = 0.0, bias_ = 0.0;
  bool ready_ = false;
};

}  // namespace ar_parking
