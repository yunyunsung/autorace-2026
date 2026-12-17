#include "ar_fork_sign/fork_sign_logic.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace ar_fork_sign
{

std::vector<int> select_candidates(
  const std::vector<Box> & dets, const std::vector<std::string> & classes, float min_score, int max_n)
{
  std::vector<int> idx;
  for (int i = 0; i < static_cast<int>(dets.size()); ++i) {
    const Box & d = dets[i];
    if (d.score < min_score || d.x2 <= d.x1 || d.y2 <= d.y1) {continue;}
    if (std::find(classes.begin(), classes.end(), d.class_name) == classes.end()) {continue;}
    idx.push_back(i);
  }
  std::stable_sort(idx.begin(), idx.end(), [&](int a, int b) {return dets[a].score > dets[b].score;});
  if (static_cast<int>(idx.size()) > max_n) {idx.resize(std::max(0, max_n));}
  return idx;
}

Rect crop_rect(const Box & b, int det_w, int det_h, int img_w, int img_h, const CropParams & p)
{
  const double sx = static_cast<double>(img_w) / det_w;
  const double sy = static_cast<double>(img_h) / det_h;
  const double cx = 0.5 * (b.x1 + b.x2) * sx;
  const double cy = 0.5 * (b.y1 + b.y2) * sy;
  double side = std::max((b.x2 - b.x1) * sx, (b.y2 - b.y1) * sy) * (1.0 + 2.0 * p.margin);
  side = std::max(side, static_cast<double>(p.min_px));
  int s = static_cast<int>(std::lround(side));
  s = std::min({s, img_w, img_h});
  int x = static_cast<int>(std::lround(cx - side / 2.0));
  int y = static_cast<int>(std::lround(cy - side / 2.0));
  if (s < static_cast<int>(std::lround(side))) {   // 영상보다 커서 줄였으면 줄인 크기로 다시 가운데
    x = static_cast<int>(std::lround(cx - s / 2.0));
    y = static_cast<int>(std::lround(cy - s / 2.0));
  }
  x = std::clamp(x, 0, img_w - s);
  y = std::clamp(y, 0, img_h - s);
  return Rect{x, y, s, s};
}

Pick pick_sign(const std::vector<Probs> & probs, float min_prob, float min_margin)
{
  int best = -1;
  float best_p = -1.0f;
  for (int i = 0; i < static_cast<int>(probs.size()); ++i) {
    const float m = std::max(probs[i].a, probs[i].b);
    if (m > best_p) {best_p = m; best = i;}
  }
  if (best < 0) {return Pick{-1, 0, 0.0f};}
  const Probs & q = probs[best];
  if (best_p < min_prob || std::fabs(q.a - q.b) < min_margin) {return Pick{-1, 0, 0.0f};}
  const bool best_a = q.a >= q.b;
  for (const auto & o : probs) {   // 반대쪽으로 확신하는 후보가 같이 있으면 엇갈림 → 내지 않는다
    const float opp = best_a ? o.b : o.a, same = best_a ? o.a : o.b;
    if (opp >= min_prob && opp - same >= min_margin) {return Pick{-1, 0, 0.0f};}
  }
  return Pick{best, best_a ? 1 : 2, best_p};
}

std::vector<Box> passthrough(const std::vector<Box> & dets)
{
  std::vector<Box> out;
  for (const auto & d : dets) {
    if (d.class_name == "sign_A" || d.class_name == "sign_B") {out.push_back(d);}
  }
  return out;
}

ForkVote::ForkVote(int frames, float min_score)
: frames_(frames), min_score_(min_score) {}

void ForkVote::feed(const std::vector<Box> & dets, double t)
{
  if (decided_) {return;}
  bool a = false, b = false;
  for (const auto & d : dets) {
    if (d.score < min_score_) {continue;}
    if (d.class_name == "sign_A") {a = true;}
    if (d.class_name == "sign_B") {b = true;}
  }
  n_a_ += a ? 1 : 0;
  n_b_ += b ? 1 : 0;
  if (n_a_ >= frames_ || n_b_ >= frames_) {
    decided_ = VoteResult{n_a_ >= frames_ ? 1 : 2, t, n_a_, n_b_};
  }
}

}  // namespace ar_fork_sign
