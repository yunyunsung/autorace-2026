// 보행자 정지선 → 3차선 진입 코너를 카메라 없이 odom 거리·IMU 방향만으로 돈다 (11-19). ROS 를 모른다.
//
// 왜: 이 코너 안에서 카메라는 정면의 매트 끝(벽)을 보고 차로는 화면 오른쪽 밖으로 빠진다. 13시 bag 9개에서 띠가 3~4개만 남아
//   경로가 꺾인 모양과 직선 연장을 프레임마다 오가고(차 움직임을 빼고도 1.1 m 앞 15~36 cm), 132229 는 고리 폴백(정면,
//   신뢰도 0.35)이 곡선 2 기준 0.2 를 넘어 조향이 −0.46 → −0.07 로 왼쪽으로 튀었다. 초반에 덜 꺾은 주행일수록 더 튀었다
//   (1.4 m 에서 돈 각 ↔ 튐 상관 −0.82): 덜 꺾음 → 차로가 화면 밖 → 경로 직선 → 더 덜 꺾음.
//   보행자 정지 위치는 ±5 mm 로 일정하므로, 거기서부터는 경로 대신 거리로 정한 방향을 따라간다.
//
// 동작 (기준 = 보행자 정지 중 IMU 요 평균, 거리 = 출발 뒤 odom 누적 거리 d):
//   목표 회전각 ψref(d) = pre·(d/start)²                (진입: 곡률이 0 에서 2·pre/start 까지 서서히 커진다)
//                        = pre + (d − start) / radius   (원호, turn 까지)
//                        = turn                         (다 돈 뒤: 그 방향 유지)
//   명령 곡률 k = −κref(d + v·kPreviewTime) − kHeadingGain·(ψref(d) − ψ)   (오른쪽 −, ψ = 실제로 오른쪽으로 돈 각,
//     κref = ψref 의 기울기). 곡률은 조향 지연·곡률 변화율 제한만큼 앞 거리 값을 미리 낸다
//     (앞당기지 않으면 시험에서 1.62 m 에 37~64° 로 늦었다)
//   카메라 경로·신뢰도·래치는 쓰지 않는다. 3차선 미션이 켜지면(노드) 또는 원호 끝 + give_up 을 지나면 끝.
// 값 (bag 12개 = 11-19 13시 9개 + 11-18 18시 3개, 도면): radius 0.49 m (도면 차로 중심선 원 맞춤) 를 고정하고
//   12개 평균 회전각 곡선에 맞추면 start 1.225 m, pre 18.5°, turn 90° (방향 RMS 0.57°). 실제 주행도 꺾기 전 직선에서
//   이미 서서히 돌았다 (0.5/0.8/1.03 m 에서 2.8/8.3/12.5°, 옆 −0.9/−3.8/−7.9 cm, 12개 편차 ±0.6 cm).
//   기준대로 달리면 0.5~1.62 m 의 돈 각·옆 이동이 실제와 2°·0.1 cm 안: 3차선 미션이 켜지는 1.62 m 에서 63~65°, 옆 −39 cm 로
//   지금 3차선이 넘겨받는 상태와 같다. (직진 1.08 m + 원호면 각도는 같아도 옆이 12 cm 바깥이었다)
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

#include "ar_lane_follower/pose.hpp"

namespace ar_lane_follower
{

struct OdomTurnConfig
{
  double start = 1.225;   // 출발 뒤 이 거리에서 원호 시작 [m]
  double radius = 0.49;   // 원호 반지름 [m]
  double turn = M_PI / 2.0;   // 다 돌 각 [rad] (오른쪽, 진입 + 원호)
  double give_up = 2.0;   // 원호 끝 뒤 이만큼 더 가도 3차선이 안 켜지면 그만 [m] (차선 추종으로 돌아감)
  double pre = 18.5 * M_PI / 180.0;   // 원호 전 진입으로 돌 각 [rad] (곡률이 0 에서 서서히 커짐)
};

class OdomTurn
{
public:
  // 방향 오차 1 rad 당 더하는 곡률 [1/m]. 오차를 약 1/6 m 동안 지운다 (0.6 m/s·지연 0.2 s 의 12 cm 보다 길게)
  static constexpr double kHeadingGain = 6.0;
  // 원호 곡률을 이 시간만큼 앞 거리에서 미리 낸다 [s] = 조향 지연 + 곡률이 0 → 1/radius 로 올라가는 시간의 절반쯤.
  //   지연: 13시 bag 9개 이 구간에서 명령 → 실제 회전 0.07~0.17 s (평균 0.13, 흔들린 주행 빼면 0.12~0.17) → 0.15.
  //   상승: dk_max 8 /m/s 로 0 → 2.04 /m 에 약 0.25 s → 0.10. 지연 0.15 s 에서 훑어 보니 0.20~0.25 s 가 원호 중 방향 오차
  //   RMS 2° 로 가장 작았다 (0 이면 12°, 0.15 면 3.4°, 0.35 면 4.2°)
  static constexpr double kSteerDelay = 0.15;
  static constexpr double kPreviewTime = kSteerDelay + 0.10;

  explicit OdomTurn(const OdomTurnConfig & cfg = {}) : cfg_(cfg) {}

  // d0: 출발 순간 누적 거리 [m], yaw0: 보행자 정지 방향 [rad]
  void start(double d0, double yaw0)
  {
    active_ = true;
    d0_ = d0;
    yaw0_ = yaw0;
    why_.clear();
  }
  void stop(const std::string & why)
  {
    if (active_) {why_ = why;}
    active_ = false;
  }
  bool active() const {return active_;}
  const std::string & why() const {return why_;}
  const OdomTurnConfig & config() const {return cfg_;}
  double traveled(double dist) const {return dist - d0_;}
  // 실제로 오른쪽으로 돈 각 [rad]
  double turned(double yaw) const {return -wrap(yaw - yaw0_);}
  double arc_end() const {return cfg_.start + std::max(cfg_.turn - cfg_.pre, 0.0) * cfg_.radius;}
  // 거리 d 에서 목표 회전각 [rad]
  double reference(double d) const
  {
    if (d <= 0.0) {return 0.0;}
    if (d < cfg_.start) {const double u = d / cfg_.start; return cfg_.pre * u * u;}
    return std::min(cfg_.pre + (d - cfg_.start) / std::max(cfg_.radius, 1e-3), cfg_.turn);
  }
  // 거리 d 에서 목표 곡률 [1/m] (오른쪽 +, reference 의 기울기)
  double curvature(double d) const
  {
    if (d <= 0.0) {return 0.0;}
    if (d < cfg_.start) {return 2.0 * cfg_.pre * d / (cfg_.start * cfg_.start);}
    return d < arc_end() ? 1.0 / std::max(cfg_.radius, 1e-3) : 0.0;
  }

  // 매 틱. v: 지금 속도 [m/s]. 명령 곡률 [1/m] (왼쪽 +). 끝났으면 없음
  std::optional<double> update(double dist, double yaw, double v)
  {
    if (!active_) {return std::nullopt;}
    const double d = dist - d0_;
    if (d > arc_end() + cfg_.give_up) {
      stop("거리 초과");
      return std::nullopt;
    }
    const double dp = d + std::max(v, 0.0) * kPreviewTime;
    return -(curvature(dp) + kHeadingGain * (reference(d) - turned(yaw)));
  }

private:
  OdomTurnConfig cfg_;
  bool active_ = false;
  double d0_ = 0.0, yaw0_ = 0.0;
  std::string why_;
};

}  // namespace ar_lane_follower
