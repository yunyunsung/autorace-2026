#include "ar_traffic_light/traffic_light_judge.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace ar_traffic_light
{

const char * to_string(Color c)
{
  switch (c) {
    case Color::RED: return "RED";
    case Color::YELLOW: return "YELLOW";
    case Color::GREEN: return "GREEN";
    default: return "UNKNOWN";
  }
}

const char * to_string(GoReason r)
{
  switch (r) {
    case GoReason::GREEN: return "green";
    case GoReason::BLIND: return "blind";
    case GoReason::CAP: return "cap";
    default: return "-";
  }
}

void validate(const JudgeParams & p)
{
  auto require = [](bool ok, const std::string & what) {
      if (!ok) {throw std::invalid_argument("ar_traffic_light: " + what);}
    };
  const ClassIds & c = p.ids;
  require(c.body >= 0 && c.red >= 0 && c.yellow >= 0 && c.green >= 0, "클래스 번호가 음수");
  require(p.body_score >= 0.0 && p.body_score <= 1.0, "body_score 는 0~1");
  require(p.lamp_score >= 0.0 && p.lamp_score <= 1.0, "lamp_score 는 0~1");
  require(p.window > 0.0, "window 는 0 보다 커야 함");
  require(p.go_ratio > 0.0 && p.go_ratio <= 1.0, "go_ratio 는 (0, 1]");
  require(p.stop_ratio > 0.0 && p.stop_ratio <= 1.0, "stop_ratio 는 (0, 1]");
  require(p.min_frames >= 1, "min_frames 는 1 이상");
  require(p.release_frames >= 1, "release_frames 는 1 이상");
  require(p.blind_timeout >= 0.0, "blind_timeout 은 0(끔) 이상");
  require(p.cap_timeout >= 0.0, "cap_timeout 은 0(끔) 이상");
}

namespace
{

bool overlaps(const Det & a, const Det & b)
{
  return std::min(a.x2, b.x2) > std::max(a.x1, b.x1) && std::min(a.y2, b.y2) > std::max(a.y1, b.y1);
}

bool center_inside(const Det & lamp, const Det & body)
{
  const float cx = 0.5F * (lamp.x1 + lamp.x2);
  const float cy = 0.5F * (lamp.y1 + lamp.y2);
  return cx >= body.x1 && cx <= body.x2 && cy >= body.y1 && cy <= body.y2;
}

}  // namespace

FrameResult judge_frame(const std::vector<Det> & dets, const JudgeParams & p, const Det * prev_body)
{
  const Det * best = nullptr;       // 점수 최고 몸체
  const Det * best_prev = nullptr;  // 직전 몸체와 겹치는 것 중 점수 최고
  for (const Det & d : dets) {
    if (d.class_id != p.ids.body || d.score < p.body_score) {continue;}
    if (!best || d.score > best->score) {best = &d;}
    if (prev_body && overlaps(d, *prev_body) && (!best_prev || d.score > best_prev->score)) {
      best_prev = &d;
    }
  }
  FrameResult r;
  const Det * body = best_prev ? best_prev : best;
  if (!body) {return r;}
  r.body_found = true;
  r.body = *body;

  const Det * lamp = nullptr;
  for (const Det & d : dets) {
    const bool is_lamp = d.class_id == p.ids.red || d.class_id == p.ids.yellow || d.class_id == p.ids.green;
    if (!is_lamp || d.score < p.lamp_score || !center_inside(d, *body)) {continue;}
    if (!lamp || d.score > lamp->score) {lamp = &d;}
  }
  if (lamp) {
    r.color = lamp->class_id == p.ids.red ? Color::RED :
      lamp->class_id == p.ids.yellow ? Color::YELLOW : Color::GREEN;
    r.lamp_score = lamp->score;
  }
  return r;
}

TrafficLightJudge::TrafficLightJudge(const JudgeParams & p)
: p_(p)
{
  validate(p_);
}

void TrafficLightJudge::reset()
{
  st_ = JudgeStatus{};
  win_.clear();
  prev_body_.reset();
  t0_.reset();
  last_t_.reset();
}

const JudgeStatus & TrafficLightJudge::on_frame(double stamp, const std::vector<Det> & dets)
{
  // 시각이 거꾸로 가면 (bag 반복 재생 등) 창을 비우고, 지난 시간은 이어서 센다
  if (last_t_ && stamp < *last_t_) {
    win_.clear();
    t0_ = stamp - st_.elapsed;
  }
  last_t_ = stamp;
  if (!t0_) {t0_ = stamp;}
  st_.elapsed = stamp - *t0_;

  // 한 프레임
  st_.last = judge_frame(dets, p_, prev_body_ ? &*prev_body_ : nullptr);
  if (st_.last.body_found) {
    prev_body_ = st_.last.body;
    st_.seen = true;
  }

  // 창
  win_.push_back({stamp, st_.last.color});
  while (!win_.empty() && win_.front().t <= stamp - p_.window) {win_.pop_front();}
  int g = 0;
  int r = 0;
  int y = 0;
  for (const Sample & s : win_) {
    g += s.c == Color::GREEN;
    r += s.c == Color::RED;
    y += s.c == Color::YELLOW;
  }
  st_.n = static_cast<int>(win_.size());
  st_.green_ratio = static_cast<double>(g) / st_.n;
  const int known = g + r + y;
  st_.stop_ratio = known > 0 ? static_cast<double>(r + y) / known : 0.0;

  st_.color = Color::UNKNOWN;
  // GO 확정: 창 안 모든 프레임(못 본 것 포함) 중 초록이 go_ratio 이상
  if (st_.n >= p_.min_frames && st_.green_ratio >= p_.go_ratio) {
    st_.color = Color::GREEN;
    if (!st_.go) {
      st_.go = true;
      st_.reason = GoReason::GREEN;
    }
  } else if (r + y >= p_.release_frames && st_.stop_ratio >= p_.stop_ratio) {
    // GO 해제: 초록 → 빨강으로 바뀐 걸 놓치지 않게, 몸체를 못 본 프레임은 빼고 보인 색끼리만 비교한다.
    // 해제는 '계속 서 있기' 쪽이라 확정보다 빨리 한다. 출발한 뒤에는 정지선 노드가 GO 를 보지 않는다
    st_.color = r >= y ? Color::RED : Color::YELLOW;
    if (st_.go && st_.reason == GoReason::GREEN) {
      st_.go = false;
      st_.reason = GoReason::NONE;
    }
  }

  // 비상 출발 (0 = 끔)
  if (!st_.go) {
    if (p_.blind_timeout > 0.0 && !st_.seen && st_.elapsed >= p_.blind_timeout) {
      st_.go = true;
      st_.reason = GoReason::BLIND;
    } else if (p_.cap_timeout > 0.0 && st_.seen && st_.elapsed >= p_.cap_timeout) {
      st_.go = true;
      st_.reason = GoReason::CAP;
    }
  }
  return st_;
}

void TrafficLightJudge::on_input_lost()
{
  win_.clear();
  st_.n = 0;
  st_.green_ratio = 0.0;
  st_.stop_ratio = 0.0;
  st_.color = Color::UNKNOWN;
  st_.last = FrameResult{};
}

}  // namespace ar_traffic_light
