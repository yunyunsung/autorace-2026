#pragma once
// 시험용 기구학 차 (미끄러짐 없음): 속도·조향은 1차 지연으로 따라가고, 자이로에는 바이어스를 더한다.
#include <cmath>

#include "ar_motion_calib/calib_sequencer.hpp"

namespace ar_motion_calib_test
{

struct SimCar
{
  double wheelbase = 0.20;
  double tau_v = 0.15;      // 속도 1차 지연 [s]
  double tau_s = 0.05;      // 조향 1차 지연 [s]
  double gyro_bias = 0.0;   // [rad/s]
  double x = 0.0, y = 0.0, yaw = 0.0, v = 0.0, steer = 0.0, w = 0.0;

  void step(const ar_motion_calib::CalibCmd & c, double dt)
  {
    v += (c.speed - v) * dt / tau_v;
    steer += (c.steer - steer) * dt / tau_s;
    w = v * std::tan(steer) / wheelbase;
    x += v * std::cos(yaw + 0.5 * w * dt) * dt;
    y += v * std::sin(yaw + 0.5 * w * dt) * dt;
    yaw += w * dt;
  }
  double vx() const {return std::abs(v) < 1e-4 ? 0.0 : v;}
  double gz() const {return w + gyro_bias;}
};

// 시퀀서를 sim 차와 함께 끝날 때까지 돌린다. 마지막 명령을 돌려줌
inline ar_motion_calib::CalibCmd run_to_end(
  ar_motion_calib::CalibSequencer & seq, SimCar & car, double dt = 0.02, double max_t = 120.0)
{
  ar_motion_calib::CalibCmd c;
  for (double t = 0.0; t < max_t && !seq.finished(); t += dt) {
    c = seq.update(car.vx(), car.gz(), dt, true);
    car.step(c, dt);
  }
  return c;
}

}  // namespace ar_motion_calib_test
