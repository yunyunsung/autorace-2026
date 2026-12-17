#pragma once
// 시험용 세계: 지연·1차 응답이 있는 기구학 차 + 도면에서 만든 가짜 영상 관측
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "ar_parking/parking_mission.hpp"

namespace ar_parking_test
{
using ar_parking::ParkingConfig;
using ar_parking::ParkingMap;
using ar_parking::ParkingMission;
using ar_parking::ParkPhase;
using ar_parking::Point2;
using ar_parking::Pose2D;
using ar_parking::VisionObs;

struct SimCar
{
  double wheelbase = 0.206;   // 실제 차 (계획값과 다르게 줄 수 있음)
  double steer_max = 0.50;
  double tau_v = 0.15, tau_s = 0.05, delay = 0.20;   // 조향 명령 → 실제 0.2초 지연 (bag 측정)
  Pose2D pose;
  double v = 0.0, steer = 0.0, w = 0.0;
  std::deque<std::pair<double, double>> buf;
  double target = 0.0;

  void step(double t, double cmd_speed, double cmd_steer, double dt)
  {
    buf.emplace_back(t + delay, cmd_steer);
    while (!buf.empty() && buf.front().first <= t) {
      target = std::max(-steer_max, std::min(steer_max, buf.front().second));
      buf.pop_front();
    }
    v += (cmd_speed - v) * dt / tau_v;
    steer += (target - steer) * dt / tau_s;
    w = v * std::tan(steer) / wheelbase;
    pose.x += v * std::cos(pose.yaw + 0.5 * w * dt) * dt;
    pose.y += v * std::sin(pose.yaw + 0.5 * w * dt) * dt;
    pose.yaw += w * dt;
  }
};

struct SynthVision
{
  ParkingMap map;
  bool start_line = true;   // 시작선 검출을 줄지
  bool points = true;       // 흰 점을 줄지
  double noise = 0.005;
  int stride = 2;           // 선 위 1 cm 점 중 몇 개마다 하나 (실제 BEV 는 선 두께만큼 여러 줄)
  bool row2_hidden = false;  // 2행 칸에 정차 LIMO Pro → 2행 바닥(1·2행 사이 선 너머)은 안 보임
  std::vector<double> extra_lines;   // 횡단보도 선 가까운 가장자리 x (예: 안쪽 횡단보도 뒷선 −1.887). 바로 앞에 흰 줄무늬가 있음
  // 정차 LIMO (중심 x, y, 크기 x, y). 카메라(높이 0.19) → 바닥점 시선이 차체를 지나면 안 보임 (LIMO 높이 0.25)
  std::vector<std::array<double, 4>> limos;
  bool hidden(const Pose2D & p, double wx, double wy) const
  {
    const double cx = p.x + 0.255 * std::cos(p.yaw), cy = p.y + 0.255 * std::sin(p.yaw);
    for (const auto & b : limos) {
      // 선분 (cx,cy)→(wx,wy) 가 사각형과 겹치나 (slab)
      double t0 = 0.0, t1 = 1.0;
      const double d[2] = {wx - cx, wy - cy}, o[2] = {cx, cy};
      const double lo[2] = {b[0] - b[2] / 2, b[1] - b[3] / 2}, hi[2] = {b[0] + b[2] / 2, b[1] + b[3] / 2};
      bool hit = true;
      for (int k = 0; k < 2 && hit; ++k) {
        if (std::abs(d[k]) < 1e-12) {
          if (o[k] < lo[k] || o[k] > hi[k]) {hit = false;}
        } else {
          double a = (lo[k] - o[k]) / d[k], c2 = (hi[k] - o[k]) / d[k];
          if (a > c2) {std::swap(a, c2);}
          t0 = std::max(t0, a);
          t1 = std::min(t1, c2);
          if (t0 > t1) {hit = false;}
        }
      }
      if (hit) {return true;}
    }
    return false;
  }
  int limo_clutter = 0;      // LIMO 차체 아랫부분이 흰색으로 잡혀 바닥으로 잘못 투영된 점 수
  double pitch_err_deg = 0.0;  // 노드 pitch 과소 모의: 선을 err(d)=pitch_err·0.095·d² 만큼 멀게 본다 (작업 16)
  bool clutter_far = false;  // true: 잡음 점을 2행 LIMO 앞면(y −1.025) 너머에만 (차체는 바닥보다 높아 BEV 에서 더 멀리 찍힘)
  unsigned seed = 12345;

  double rnd()   // −0.5 ~ 0.5
  {
    seed = seed * 1103515245u + 12345u;
    return ((seed >> 8) & 0xffff) / 65535.0 - 0.5;
  }

  VisionObs make(const Pose2D & p, double stamp)
  {
    VisionObs o;
    o.stamp = stamp;
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    std::vector<double> lines_x = extra_lines;
    if (start_line) {lines_x.push_back(map.start_line_near_x());}
    for (size_t li = 0; li < lines_x.size(); ++li) {
      const double lx = lines_x[li];
      if (c <= 0.5 || o.has_line) {break;}
      const double d = (lx - p.x) / c;
      if (d >= 0.60 && d <= 1.10 && std::abs(p.y + d * s) < 0.2) {
        o.has_line = true;
        o.line_clear_before = li >= extra_lines.size();   // 시작선만 앞이 비어 있음
        // pitch 과소 모의: 노드가 선을 실제보다 멀리 본다. err(d) ≈ pitch_err_deg·0.095·d² (작업 16 배경 수치)
        const double d_err = d + pitch_err_deg * 0.095 * d * d;
        o.line_x_near = d_err + 2 * noise * rnd();
        o.line_alpha = p.yaw + 0.02 * rnd();
        o.has_offset = true;
        o.offset = p.y + (d - 0.05) * s + 2 * noise * rnd();
      }
    }
    if (points) {
      int k = 0;
      std::vector<ar_parking::Segment> segs = map.white_lines();
      for (const double lx : extra_lines) {segs.push_back({{lx + 0.02, -0.25}, {lx + 0.02, 0.25}});}   // 도면에 없는 흰 선
      for (const auto & seg : segs) {
        const double len = std::hypot(seg.b.x - seg.a.x, seg.b.y - seg.a.y);
        const int n = static_cast<int>(len / 0.01);
        for (int i = 0; i <= n; ++i, ++k) {
          if (k % stride) {continue;}
          const double wx = seg.a.x + (seg.b.x - seg.a.x) * i / n;
          const double wy = seg.a.y + (seg.b.y - seg.a.y) * i / n;
          if (row2_hidden && wy < -0.89) {continue;}
          if (!limos.empty() && hidden(p, wx, wy)) {continue;}
          const double qx = c * (wx - p.x) + s * (wy - p.y);
          const double qy = -s * (wx - p.x) + c * (wy - p.y);
          if (qx < 0.55 || qx > 1.6 || std::abs(qy) > 0.6 || std::abs(std::atan2(qy, qx - 0.255)) > 0.6) {
            continue;
          }
          o.white.push_back({qx + noise * rnd(), qy + noise * rnd()});
        }
      }
      for (int i = 0; i < 15; ++i) {   // 잡음 점 (반사 등)
        o.white.push_back({1.05 + rnd(), 1.0 * rnd()});
      }
      // 2행 LIMO 아랫부분: 2행 칸 안(1·2행 사이 선 너머) 아무 데나 바닥점처럼 잡힘
      for (int i = 0; i < limo_clutter; ++i) {
        const double wx = 1.25 + 0.5 * rnd() * 2.0;
        const double wy = clutter_far ? -1.175 + 0.3 * rnd() : -1.05 + 0.3 * rnd();
        const double qx = c * (wx - p.x) + s * (wy - p.y), qy = -s * (wx - p.x) + c * (wy - p.y);
        if (qx > 0.55 && qx < 1.6 && std::abs(qy) < 0.6) {o.white.push_back({qx, qy});}
      }
    }
    return o;
  }
};

// 가짜 라이다: 장애물 선분(도면 P 좌표)을 1 cm 점으로 보고 앞범퍼 앞 상자 판정 (front_guard 와 같은 상자)
struct SimLidar
{
  std::vector<ar_parking::Segment> obstacles;
  double front = 0.26, half = 0.14, stop_gap = 0.10;

  bool check(const Pose2D & p, double & gap) const
  {
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    int n = 0;
    gap = -1.0;
    for (const auto & seg : obstacles) {
      const double len = std::hypot(seg.b.x - seg.a.x, seg.b.y - seg.a.y);
      const int k = std::max(1, static_cast<int>(len / 0.01));
      for (int i = 0; i <= k; ++i) {
        const double wx = seg.a.x + (seg.b.x - seg.a.x) * i / k;
        const double wy = seg.a.y + (seg.b.y - seg.a.y) * i / k;
        const double qx = c * (wx - p.x) + s * (wy - p.y);
        const double qy = -s * (wx - p.x) + c * (wy - p.y);
        if (std::abs(qy) > half || qx <= front) {continue;}
        if (gap < 0 || qx - front < gap) {gap = qx - front;}
        if (qx - front <= stop_gap) {++n;}
      }
    }
    return n >= 2;
  }
};

// 가짜 2D 라이다 (원본 스캔): 참 자세에서 사각형(중심 x, y, 크기 x, y — P 좌표)에 빔을 쏜다. 안 맞으면 inf
struct SimScan
{
  std::vector<std::array<double, 4>> boxes;
  double lidar_x = 0.198, lidar_yaw_deg = -2.0;
  int n = 720;                       // 0.5° 간격 360°
  double max_range = 8.0;
  float no_return = std::numeric_limits<float>::infinity();
  double angle_min() const {return -std::acos(-1.0);}
  double angle_increment() const {return 2.0 * std::acos(-1.0) / n;}
  std::vector<float> make(const Pose2D & p) const
  {
    const double yaw = lidar_yaw_deg * std::acos(-1.0) / 180.0;
    const double ox = p.x + lidar_x * std::cos(p.yaw), oy = p.y + lidar_x * std::sin(p.yaw);
    std::vector<float> out(n, no_return);
    for (int i = 0; i < n; ++i) {
      const double th = p.yaw + yaw + angle_min() + i * angle_increment();
      const double d[2] = {std::cos(th), std::sin(th)}, o[2] = {ox, oy};
      double best = max_range;
      for (const auto & b : boxes) {
        const double lo[2] = {b[0] - b[2] / 2, b[1] - b[3] / 2}, hi[2] = {b[0] + b[2] / 2, b[1] + b[3] / 2};
        double t0 = 0.0, t1 = max_range;
        bool hit = true;
        for (int k = 0; k < 2 && hit; ++k) {
          if (std::abs(d[k]) < 1e-12) {
            if (o[k] < lo[k] || o[k] > hi[k]) {hit = false;}
          } else {
            double a = (lo[k] - o[k]) / d[k], c2 = (hi[k] - o[k]) / d[k];
            if (a > c2) {std::swap(a, c2);}
            t0 = std::max(t0, a);
            t1 = std::min(t1, c2);
            if (t0 > t1) {hit = false;}
          }
        }
        if (hit && t0 < best) {best = t0;}
      }
      if (best < max_range) {out[i] = static_cast<float>(best);}
    }
    return out;
  }
};

// 1행 k열(1~3) 칸 중앙에 세로로 선 LIMO Pro (0.22 × 0.32). dx: 칸 중심에서 옆으로 옮김
inline std::array<double, 4> limo_in_col(int col, double dx = 0.0)
{
  return {0.73 + 0.52 * (col - 1) + dx, -0.575, 0.22, 0.32};
}

struct RunResult
{
  Pose2D true_pose;
  Pose2D est_pose;
  ar_parking::CellFit fit;     // 실제 자세로 잰 칸 여유
  ParkPhase phase = ParkPhase::kIdle;
  int done_count = 0;
  bool anchored = false;
  std::string events;
  double v_at_turn = -1.0;     // 회전 시작(추정 s ≥ turn_start_s) 순간 실제 차 속도 [m/s]
  double t_active = -1.0;      // 미션 활성화 시각 (첫 approach 명령)
  double t_done = -1.0;        // done·fail 된 시각
  int col = 0;                 // 미션이 고른 열 (auto_col)
  ar_parking::CellFit fit_col; // 고른 열 칸 기준, 실제 자세의 여유
  double v_cmd_max_unchosen = 0.0;   // 열을 정하기 전 속도 명령 최대 [m/s]
  double activate_to_done() const {return (t_active >= 0 && t_done >= 0) ? t_done - t_active : -1.0;}
};

// 미션 상태: 0.5초까지 "다음 미션 4", 그 뒤 "미션 4 주행". 활성 전에는 차선 추종이 0.2 m/s 직진한다고 봄
// vis_phase: 영상 프레임 위상(첫 프레임 시각 오프셋 [s]). 회귀 비교에서 프레임 위상 잡음을 재기 위함
inline RunResult run_parking(
  const ParkingConfig & cfg, SimCar car, SynthVision vis, double odom_scale = 1.0,
  double gyro_err = 0.0, double t_max = 45.0, const SimLidar & lidar = SimLidar{},
  double vis_phase = 0.0, const SimScan * scan = nullptr)
{
  ParkingMission m(cfg);
  std::deque<std::pair<double, Pose2D>> hist;
  ar_parking::ParkingOutput out;
  RunResult r;
  const double dt = 0.01;
  double next_vis = vis_phase, next_step = 0.0, next_state = 0.0, next_scan = 0.0, end_t = -1.0;
  for (double t = 0.0; t < t_max; t += dt) {
    if (t >= next_scan) {   // 라이다 10 Hz
      next_scan += 0.1;
      double gap;
      const bool blocked = lidar.check(car.pose, gap);
      m.on_front(t, blocked, gap);
      if (scan) {m.on_scan(t, scan->make(car.pose), scan->angle_min(), scan->angle_increment());}
    }
    if (t >= next_state) {
      next_state += 0.05;
      if (t < 0.5) {
        m.on_state(0, cfg.mission_id, true);
      } else {
        m.on_state(cfg.mission_id, 0, true);
      }
    }
    m.on_motion(t, car.v * odom_scale, car.w + gyro_err);
    hist.emplace_back(t, car.pose);
    while (hist.size() > 300) {hist.pop_front();}
    if (t >= next_vis) {
      next_vis += 1.0 / 15.0;
      const double ts = t - 0.05;   // 영상 지연
      Pose2D pt = hist.front().second;
      for (const auto & h : hist) {
        if (h.first <= ts) {pt = h.second;}
      }
      const std::string before_vis = m.last_event();
      m.on_vision(vis.make(pt, ts));
      if (m.last_event() != before_vis) {r.events += m.last_event() + "\n";}   // 초기화(anchor) 기록
    }
    if (t >= next_step) {
      next_step += 0.02;
      const std::string before = m.last_event();
      out = m.step(t);
      if (out.active && r.t_active < 0) {r.t_active = t;}
      // 회전 시작 순간 실제 차 속도: 추정 진행 s 가 회전 시작점을 지날 때
      if (r.v_at_turn < 0 && m.anchored() && m.progress() >= m.path().turn_start_s()) {
        r.v_at_turn = car.v;
      }
      if (out.active && m.chosen_col() == 0) {r.v_cmd_max_unchosen = std::max(r.v_cmd_max_unchosen, out.speed);}
      if (out.done) {++r.done_count;}
      if (m.last_event() != before) {r.events += m.last_event() + "\n";}
    }
    const double sp = out.active ? out.speed : (t < 0.5 ? 0.2 : 0.0);
    const double st = out.active ? out.steer : 0.0;
    car.step(t, sp, st, dt);
    if ((m.phase() == ParkPhase::kDone || m.phase() == ParkPhase::kFail) && end_t < 0) {
      end_t = t;
      r.t_done = t;
    }
    if (end_t > 0 && t > end_t + 1.0) {break;}
  }
  r.true_pose = car.pose;
  r.est_pose = m.pose();
  r.fit = ar_parking::cell_fit(vis.map, car.pose,
      cfg.front, cfg.rear, cfg.half_width);
  r.phase = m.phase();
  r.anchored = m.anchored();
  r.col = m.chosen_col();
  if (r.col >= 1) {
    ar_parking::ParkingMapConfig mc = cfg.map;
    mc.target_col = r.col;
    r.fit_col = ar_parking::cell_fit(ParkingMap(mc), car.pose, cfg.front, cfg.rear, cfg.half_width);
  }
  return r;
}

}  // namespace ar_parking_test
