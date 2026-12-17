#include "ar_lane_perception/detection.hpp"

#include <algorithm>
#include <numeric>

namespace ar_lane_perception
{

float box_iou(const float * a, const float * b)
{
  const float ix = std::max(0.0f, std::min(a[2], b[2]) - std::max(a[0], b[0]));
  const float iy = std::max(0.0f, std::min(a[3], b[3]) - std::max(a[1], b[1]));
  const float inter = ix * iy;
  const float uni = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter;
  return uni > 0.0f ? inter / uni : 0.0f;
}

std::vector<Detection> decode_detections(
  const float * boxes, const float * scores, int n, int c, const DetectParams & p)
{
  // 1) 앵커마다 가장 높은 클래스, 문턱 넘는 것만
  std::vector<int> idx, cls;
  std::vector<float> best;
  for (int i = 0; i < n; ++i) {
    const float * s = scores + static_cast<size_t>(i) * c;
    const int k = static_cast<int>(std::max_element(s, s + c) - s);
    if (s[k] > p.score_thresh &&
      std::find(p.ignore_classes.begin(), p.ignore_classes.end(), k) == p.ignore_classes.end())
    {
      idx.push_back(i);
      cls.push_back(k);
      best.push_back(s[k]);
    }
  }
  // 2) 점수 내림차순, 같은 클래스끼리만 NMS (torchvision batched_nms 와 같음)
  std::vector<int> order(idx.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {return best[a] > best[b];});
  std::vector<int> keep;
  for (int o : order) {
    const float * bo = boxes + static_cast<size_t>(idx[o]) * 4;
    bool ok = true;
    for (int k : keep) {
      if (cls[k] == cls[o] && box_iou(boxes + static_cast<size_t>(idx[k]) * 4, bo) > p.iou_thresh) {
        ok = false;
        break;
      }
    }
    if (ok) {keep.push_back(o);}
    if (static_cast<int>(keep.size()) >= p.max_dets) {break;}
  }
  // 3) 영상 좌표로 (pad 빼고 영상 안으로)
  std::vector<Detection> out;
  out.reserve(keep.size());
  const float xm = static_cast<float>(p.width - 1), ym = static_cast<float>(p.height - 1);
  for (int k : keep) {
    const float * b = boxes + static_cast<size_t>(idx[k]) * 4;
    Detection d;
    d.class_id = cls[k];
    d.score = best[k];
    d.x1 = std::clamp(b[0], 0.0f, xm);
    d.x2 = std::clamp(b[2], 0.0f, xm);
    d.y1 = std::clamp(b[1] - static_cast<float>(p.pad), 0.0f, ym);
    d.y2 = std::clamp(b[3] - static_cast<float>(p.pad), 0.0f, ym);
    out.push_back(d);
  }
  return out;
}

}  // namespace ar_lane_perception
