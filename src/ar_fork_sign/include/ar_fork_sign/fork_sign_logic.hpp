// 갈림길 표지판 확인 로직 (ROS·OpenCV 없음): 후보 고르기, 원본 크롭 좌표, 분류 결과에서 1개 고르기, 영상 버퍼.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ar_fork_sign
{

// 검출 하나 (인지 입력 영상 좌표, 보통 640x360)
struct Box
{
  int class_id;
  std::string class_name;
  float score;
  float x1, y1, x2, y2;
};

struct Rect
{
  int x, y, w, h;
  bool operator==(const Rect & o) const {return x == o.x && y == o.y && w == o.w && h == o.h;}
};

struct CropParams
{
  double margin;   // 박스 한 변의 이 비율만큼 사방 여유 (0.3 → 한 변 1.6배)
  int min_px;      // 크롭 한 변 최소 [원본 px]
};

// 분류기 출력 (softmax)
struct Probs
{
  float a, b, none;
};

struct Pick
{
  int index;      // 고른 후보 번호, -1 = 없음
  int class_id;   // 1 = SIGN_A, 2 = SIGN_B (ar_msgs/Detection 상수), 없음이면 0
  float prob;     // 고른 클래스 확률
};

// classes 에 있는 클래스 중 score >= min_score 인 박스 번호를 점수 내림차순으로 최대 max_n 개. 뒤집힌 박스(x2<=x1, y2<=y1)는 뺀다
std::vector<int> select_candidates(
  const std::vector<Box> & dets, const std::vector<std::string> & classes, float min_score, int max_n);

// 검출 박스(det_w x det_h 좌표) → 원본(img_w x img_h) 정사각 크롭. 한 변 = max(w·sx, h·sy)·(1+2·margin), 최소 min_px,
// 영상보다 크면 min(img_w, img_h). 크기를 유지한 채 영상 안으로 밀어 넣는다
Rect crop_rect(const Box & b, int det_w, int det_h, int img_w, int img_h, const CropParams & p);

// 후보 중 max(a, b) 가 가장 큰 것. max >= min_prob 이고 |a - b| >= min_margin 이면 그 클래스, 아니면 없음
Pick pick_sign(const std::vector<Probs> & probs, float min_prob, float min_margin);

// 통과 모드 (모델 없음): sign_A·sign_B 검출만 그대로
std::vector<Box> passthrough(const std::vector<Box> & dets);

// M7(ar_static_obstacle on_detections)의 갈림길 방향 규칙: 프레임마다 점수 min_score 이상 sign_A / sign_B 를 봤으면 1씩,
// 먼저 frames 가 된 쪽으로 확정하고 그 뒤로는 안 바꾼다. 재생 시험에서 분류기 방식과 예전 방식을 같은 규칙으로 비교한다
struct VoteResult
{
  int class_id;   // 1 = SIGN_A, 2 = SIGN_B
  double t;       // 확정한 프레임 시각
  int n_a, n_b;   // 그때까지 센 프레임 수
};

class ForkVote
{
public:
  ForkVote(int frames, float min_score);
  void feed(const std::vector<Box> & dets, double t);
  std::optional<VoteResult> decided() const {return decided_;}
  int count_a() const {return n_a_;}
  int count_b() const {return n_b_;}

private:
  int frames_;
  float min_score_;
  int n_a_ = 0, n_b_ = 0;
  std::optional<VoteResult> decided_;
};

// 최근 cap 장을 stamp [ns] 로 찾는 버퍼
template<class T>
class StampBuffer
{
public:
  explicit StampBuffer(size_t cap)
  : cap_(cap) {}

  void push(int64_t ns, T v)
  {
    buf_.emplace_back(ns, std::move(v));
    while (buf_.size() > cap_) {buf_.pop_front();}
  }

  // |stamp - ns| <= tol_ns 인 것 중 가장 가까운 것
  std::optional<T> find(int64_t ns, int64_t tol_ns) const
  {
    const std::pair<int64_t, T> * best = nullptr;
    int64_t best_d = 0;
    for (const auto & e : buf_) {
      const int64_t d = e.first > ns ? e.first - ns : ns - e.first;
      if (d <= tol_ns && (best == nullptr || d < best_d)) {best = &e; best_d = d;}
    }
    if (best == nullptr) {return std::nullopt;}
    return best->second;
  }

  void clear() {buf_.clear();}
  size_t size() const {return buf_.size();}

private:
  size_t cap_;
  std::deque<std::pair<int64_t, T>> buf_;
};

}  // namespace ar_fork_sign
