#include "ar_parking/ground_vision.hpp"

#include <algorithm>
#include <cmath>

namespace ar_parking
{

GroundVision::GroundVision(const CameraModel & cam, const VisionParams & p)
: cam_(cam), p_(p)
{
  nx_ = static_cast<int>(std::floor((p_.x_max - p_.x_min) / p_.res + 1e-9)) + 1;
  ny_ = static_cast<int>(std::floor(2.0 * p_.y_half / p_.res + 1e-9)) + 1;
  u_.assign(nx_ * ny_, -1);
  v_.assign(nx_ * ny_, -1);
  for (int i = 0; i < nx_; ++i) {
    for (int j = 0; j < ny_; ++j) {
      double u, v;
      if (project_ground(cam_, gx(i), gy(j), u, v)) {
        u_[i * ny_ + j] = static_cast<int>(std::lround(u));
        v_[i * ny_ + j] = static_cast<int>(std::lround(v));
      }
    }
  }
}

VisionObs GroundVision::process(
  const uint8_t * data, int width, int height, int step, PixelOrder order, double stamp) const
{
  VisionObs o;
  o.stamp = stamp;
  (void)order;   // 밝기 max(r,g,b) 는 채널 순서와 무관 (색 무관 판정)
  if (data == nullptr || width != cam_.width || height != cam_.height) {
    return o;   // 크기가 camera_info 와 다르면 쓰지 않음
  }
  const int n = nx_ * ny_;
  std::vector<uint8_t> valid(n, 0), tape(n, 0);
  std::vector<int> L(n, 0);   // 밝기 max(r,g,b)
  for (int k = 0; k < n; ++k) {
    if (u_[k] < 0) {continue;}
    const uint8_t * px = data + static_cast<size_t>(v_[k]) * step + static_cast<size_t>(u_[k]) * 3;
    const int r = px[0], g = px[1], b = px[2];   // 밝기는 채널 순서와 무관
    valid[k] = 1;
    L[k] = std::max({r, g, b});
  }
  // 행(거리)마다 바닥 밝기 L_floor = 유효 칸의 floor_percentile 분위.
  // 가로선이 한 행을 꽉 채우면 그 행 분위가 솟으므로, 가까운 행들(±line_max_thick) 중 최솟값을 바닥으로 삼는다.
  const int win = std::max(1, static_cast<int>(std::lround(p_.line_max_thick / p_.res)));
  std::vector<double> row_floor(nx_, -1.0);
  for (int i = 0; i < nx_; ++i) {
    std::vector<int> vals;
    vals.reserve(ny_);
    for (int j = 0; j < ny_; ++j) {
      if (valid[i * ny_ + j]) {vals.push_back(L[i * ny_ + j]);}
    }
    if (vals.size() < 10) {continue;}
    const size_t q = std::min(vals.size() - 1,
        static_cast<size_t>(p_.floor_percentile / 100.0 * vals.size()));
    std::nth_element(vals.begin(), vals.begin() + q, vals.end());
    row_floor[i] = vals[q];
  }
  for (int i = 0; i < nx_; ++i) {
    double floor = -1.0;
    for (int ii = std::max(0, i - win); ii <= std::min(nx_ - 1, i + win); ++ii) {
      if (row_floor[ii] >= 0.0 && (floor < 0.0 || row_floor[ii] < floor)) {floor = row_floor[ii];}
    }
    if (floor < 0.0) {continue;}
    const double thr = std::max(p_.tape_abs_min, p_.tape_ratio * floor);
    for (int j = 0; j < ny_; ++j) {
      const int k = i * ny_ + j;
      if (valid[k] && L[k] >= thr) {tape[k] = 1;}
    }
  }
  return observe(valid, tape, stamp);
}

VisionObs GroundVision::process_masks(
  const uint8_t * ll, const uint8_t * sl, int width, int height, int step, double stamp) const
{
  VisionObs o;
  o.stamp = stamp;
  // 마스크는 카메라 영상을 그대로 줄인 것이어야 투영표(원 영상 픽셀)를 비율로 옮길 수 있다
  if (ll == nullptr || width <= 0 || height <= 0 || step < width ||
    static_cast<int64_t>(width) * cam_.height != static_cast<int64_t>(height) * cam_.width)
  {
    return o;
  }
  const int n = nx_ * ny_;
  std::vector<uint8_t> valid(n, 0), tape(n, 0);
  for (int k = 0; k < n; ++k) {
    if (u_[k] < 0) {continue;}
    const size_t off = static_cast<size_t>(v_[k] * height / cam_.height) * step +
      static_cast<size_t>(u_[k] * width / cam_.width);
    valid[k] = 1;
    tape[k] = ll[off] != 0 || (sl != nullptr && sl[off] != 0);
  }
  return observe(valid, tape, stamp);
}

VisionObs GroundVision::observe(
  const std::vector<uint8_t> & valid, const std::vector<uint8_t> & tape, double stamp) const
{
  VisionObs o;
  o.stamp = stamp;
  // 정합용 테이프 점
  for (int i = 0; i < nx_; i += p_.point_stride) {
    for (int j = 0; j < ny_; j += p_.point_stride) {
      if (tape[i * ny_ + j]) {o.white.push_back({gx(i), gy(j)});}
    }
  }
  // 가로선: 차 중앙 폭에서 테이프가 가로로 꽉 찬 행이 이어지는 띠 (가까운 쪽 먼저)
  const int i_lo = std::max(0, static_cast<int>(std::ceil((p_.line_x_min - p_.x_min) / p_.res - 1e-9)));
  const int i_hi = std::min(nx_ - 1, static_cast<int>(std::floor((p_.line_x_max - p_.x_min) / p_.res + 1e-9)));
  std::vector<int> center_cols;
  for (int j = 0; j < ny_; ++j) {
    if (std::abs(gy(j)) < p_.line_center_half) {center_cols.push_back(j);}
  }
  auto row_on = [&](int i) {
      int nv = 0, nw = 0;
      for (int j : center_cols) {
        nv += valid[i * ny_ + j];
        nw += tape[i * ny_ + j];
      }
      return nv > 0.8 * center_cols.size() && nw > p_.line_fill * nv;
    };
  for (int i = i_lo; i <= i_hi; ++i) {
    if (!row_on(i)) {continue;}
    int e = i;
    while (e + 1 < nx_ && row_on(e + 1)) {++e;}
    const double thick = (e - i + 1) * p_.res;
    const bool clipped = i == i_lo && i > 0 && row_on(i - 1);   // 가까운 가장자리가 범위 밖
    if (!clipped && thick <= p_.line_max_thick && e > i) {
      // 기울기: 띠 주변 테이프 칸으로 x = a + b·y
      double sy = 0, sx = 0, syy = 0, sxy = 0, ymin = 1e9, ymax = -1e9;
      int m = 0;
      bool has_center = false;   // 띠가 차 중앙(±start_center_half)을 덮나 (회랑 가로지름)
      for (int ii = std::max(0, i - 3); ii <= std::min(nx_ - 1, e + 3); ++ii) {
        for (int j = 0; j < ny_; ++j) {
          if (!tape[ii * ny_ + j] || std::abs(gy(j)) > 0.24) {continue;}
          const double y = gy(j), x = gx(ii);
          sy += y; sx += x; syy += y * y; sxy += x * y; ++m;
          ymin = std::min(ymin, y); ymax = std::max(ymax, y);
          if (std::abs(y) <= p_.start_center_half) {has_center = true;}
        }
      }
      // 중앙 띠(±line_center_half) 채움률: 띠 행(i..e)에서 center_cols 중 테이프 비율
      int cv = 0, cw = 0;
      for (int ii = i; ii <= e; ++ii) {
        for (int j : center_cols) {cv += valid[ii * ny_ + j]; cw += tape[ii * ny_ + j];}
      }
      const double center_fill = cv > 0 ? static_cast<double>(cw) / cv : 0.0;
      const double den = m * syy - sy * sy;
      // 시작선다움 (작업 19, 옆 치우침 강인): 총 span·중앙포함·중앙채움. (옛 ymin≤−0.20&&ymax≥+0.20 대체)
      const bool start_like = is_start_line_band(ymax - ymin, has_center, center_fill, p_);
      if (m >= 30 && start_like && std::abs(den) > 1e-12) {
        const double bslope = (m * sxy - sx * sy) / den;
        o.has_line = true;
        o.line_x_near = gx(i);
        o.line_alpha = std::atan(bslope);
        // 선 바로 앞(차 쪽, 보이는 첫 행 ~ 선 3 cm 앞) 중앙 띠의 테이프 비율
        int nv = 0, nw = 0;
        for (int ii = 0; ii <= i - 3; ++ii) {
          for (int j : center_cols) {
            nv += valid[ii * ny_ + j];
            nw += tape[ii * ny_ + j];
          }
        }
        o.line_clear_before = nv == 0 || nw < p_.clear_before_max * nv;
      }
      break;   // 가장 가까운 띠 하나만
    }
    i = e;
  }
  // 옆 위치: 가로선 바로 앞 행에서 좌우 테이프 띠(노란 회랑 차선) 안쪽 가장자리의 가운데
  const double x_row = o.has_line ? o.line_x_near - 0.05 : 0.80;
  const int ir = std::clamp(static_cast<int>(std::lround((x_row - p_.x_min) / p_.res)), 0, nx_ - 1);
  double left = 1e9, right = -1e9;   // left: 왼쪽(y>0) 띠의 안쪽(작은 y) 가장자리; right: 오른쪽(y<0) 띠의 안쪽(큰 y)
  for (int j = 0; j < ny_; ++j) {
    if (!tape[ir * ny_ + j]) {continue;}
    const double y = gy(j);
    if (y > 0.05) {left = std::min(left, y);}
    if (y < -0.05) {right = std::max(right, y);}
  }
  const double wid = left - right;
  if (left < 1e8 && right > -1e8 && wid > 0.35 && wid < 0.75) {
    o.has_offset = true;
    o.offset = -(left + right) / 2.0 * p_.lane_width / wid;
  }
  return o;
}

}  // namespace ar_parking
