#include "ar_ground_vision/bev_mask.hpp"

#include <algorithm>
#include <cmath>

namespace ar_ground_vision
{

BevMask::BevMask(const CameraModel & cam, const BevParams & p)
: cam_(cam), p_(p)
{
  nx_ = static_cast<int>(std::floor((p_.x_max - p_.x_min) / p_.res + 1e-9)) + 1;
  ny_ = static_cast<int>(std::floor(2.0 * p_.y_half / p_.res + 1e-9)) + 1;
  u_.assign(nx_ * ny_, -1);
  v_.assign(nx_ * ny_, -1);
  for (int i = 0; i < nx_; ++i) {
    for (int j = 0; j < ny_; ++j) {
      double u, v;
      if (project_ground(cam_, x(i), y(j), u, v)) {
        u_[i * ny_ + j] = static_cast<int>(std::lround(u));
        v_[i * ny_ + j] = static_cast<int>(std::lround(v));
      }
    }
  }
}

bool BevMask::sample(
  const uint8_t * mask, int w, int h, int step,
  std::vector<uint8_t> & valid, std::vector<uint8_t> & on) const
{
  // 마스크는 카메라 영상을 그대로 줄인 것이어야 투영표(원 영상 픽셀)를 비율로 옮길 수 있다
  if (mask == nullptr || w <= 0 || h <= 0 || step < w ||
    static_cast<int64_t>(w) * cam_.height != static_cast<int64_t>(h) * cam_.width)
  {
    return false;
  }
  const int n = nx_ * ny_;
  valid.assign(n, 0);
  on.assign(n, 0);
  for (int k = 0; k < n; ++k) {
    if (u_[k] < 0) {continue;}
    const size_t off = static_cast<size_t>(v_[k] * h / cam_.height) * step +
      static_cast<size_t>(u_[k] * w / cam_.width);
    valid[k] = 1;
    on[k] = mask[off] != 0;
  }
  return true;
}

std::vector<Band> BevMask::find_bands(
  const std::vector<uint8_t> & valid, const std::vector<uint8_t> & on, const BandParams & bp) const
{
  std::vector<int> cols;
  for (int j = 0; j < ny_; ++j) {
    if (std::abs(y(j)) < bp.center_half) {cols.push_back(j);}
  }
  std::vector<int> nv(nx_, 0), nw(nx_, 0);
  for (int i = 0; i < nx_; ++i) {
    for (int j : cols) {
      nv[i] += valid[i * ny_ + j];
      nw[i] += on[i * ny_ + j];
    }
  }
  auto row_valid = [&](int i) {return nv[i] >= bp.min_valid * cols.size();};
  auto row_on = [&](int i) {return row_valid(i) && nw[i] >= bp.fill * nv[i];};
  std::vector<Band> out;
  for (int i = 0; i < nx_; ++i) {
    if (!row_on(i)) {continue;}
    int e = i;
    while (e + 1 < nx_ && row_on(e + 1)) {++e;}
    const double thick = (e - i + 1) * p_.res;
    if (thick <= bp.max_thick + 1e-9) {
      int sv = 0, sw = 0;
      for (int ii = i; ii <= e; ++ii) {sv += nv[ii]; sw += nw[ii];}
      Band b;
      b.x_near = x(i);
      b.x_far = x(e) + p_.res;
      b.fill = sv > 0 ? static_cast<double>(sw) / sv : 0.0;
      b.clipped = i == 0 || !row_valid(i - 1);   // 바로 앞 행이 화면 밖: 선이 화면 아래끝에 잘림
      out.push_back(b);
    }
    i = e;
  }
  return out;
}

std::vector<Band> BevMask::find_oblique_bands(
  const std::vector<uint8_t> & valid, const std::vector<uint8_t> & on, const ObliqueParams & op) const
{
  std::vector<Band> out;
  const int n = nx_ * ny_;
  if (static_cast<int>(on.size()) != n || static_cast<int>(valid.size()) != n) {return out;}
  // 차 중심선(y = 0)에서 화면에 보이는 가장 가까운 x: 이보다 가까운 위치는 화면 아래끝에 잘린 것
  int jc = 0;
  for (int j = 0; j < ny_; ++j) {
    if (std::abs(y(j)) < std::abs(y(jc))) {jc = j;}
  }
  double x_vis = p_.x_max;
  for (int i = 0; i < nx_; ++i) {
    if (valid[i * ny_ + jc]) {x_vis = x(i); break;}
  }
  const double max_tan = std::tan(op.max_angle_deg * M_PI / 180.0);

  std::vector<uint8_t> seen(n, 0);
  std::vector<int> stack, cells;
  for (int k0 = 0; k0 < n; ++k0) {
    if (!on[k0] || seen[k0]) {continue;}
    // 8 방향으로 이어진 덩어리
    cells.clear();
    stack.assign(1, k0);
    seen[k0] = 1;
    while (!stack.empty()) {
      const int k = stack.back();
      stack.pop_back();
      cells.push_back(k);
      const int i = k / ny_, j = k % ny_;
      for (int di = -1; di <= 1; ++di) {
        for (int dj = -1; dj <= 1; ++dj) {
          const int ii = i + di, jj = j + dj;
          if (ii < 0 || ii >= nx_ || jj < 0 || jj >= ny_) {continue;}
          const int kk = ii * ny_ + jj;
          if (on[kk] && !seen[kk]) {seen[kk] = 1; stack.push_back(kk);}
        }
      }
    }
    if (static_cast<int>(cells.size()) < op.min_cells) {continue;}

    // 주축 (2x2 공분산)
    double mx = 0.0, my = 0.0;
    for (int k : cells) {mx += x(k / ny_); my += y(k % ny_);}
    mx /= cells.size();
    my /= cells.size();
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (int k : cells) {
      const double dx = x(k / ny_) - mx, dy = y(k % ny_) - my;
      sxx += dx * dx; syy += dy * dy; sxy += dx * dy;
    }
    const double phi = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
    const double ux = std::cos(phi), uy = std::sin(phi);   // 선 방향 (x, y)
    if (std::abs(uy) < 1e-6 || std::abs(ux) > max_tan * std::abs(uy)) {continue;}   // 너무 세로(차선 방향)
    double tmin = 1e9, tmax = -1e9;
    for (int k : cells) {
      const double t = (x(k / ny_) - mx) * ux + (y(k % ny_) - my) * uy;
      tmin = std::min(tmin, t);
      tmax = std::max(tmax, t);
    }
    const double len = tmax - tmin + p_.res;
    const double thick = cells.size() * p_.res * p_.res / len;   // 넓이 / 길이
    if (len < op.min_len || thick < op.min_thick || thick > op.max_thick) {continue;}
    const double shift = -my * ux / uy;                           // 중심에서 y = 0 까지 x 변화
    if (std::abs(shift) > op.max_extrap) {continue;}
    const double x0 = mx + shift;
    const double half_x = 0.5 * thick / std::abs(uy);             // 기운 선의 x 방향 반두께
    Band b;
    b.x_near = x0 - half_x;
    b.x_far = x0 + half_x;
    b.fill = 1.0;
    b.clipped = b.x_near < x_vis + p_.res;
    // 선 방향 (ux, uy) 에 수직이고 앞(x > 0)을 향하는 방향 = 차로 축
    const double nx = uy > 0.0 ? uy : -uy, ny = uy > 0.0 ? -ux : ux;
    b.angle = std::atan2(ny, nx);
    b.length = len;
    b.cx = mx + 0.5 * (tmin + tmax) * ux;   // 주축 위 보이는 구간의 가운데
    b.cy = my + 0.5 * (tmin + tmax) * uy;
    // 끝점과 잘림: 끝에서 선 방향으로 3칸 더 간 곳이 격자 밖이거나 화면 밖이면 잘린 끝 (선이 거기서 끝난 게 아님)
    auto clipped_at = [&](double ex, double ey, double dir) {
      for (int k = 1; k <= 3; ++k) {
        const double qx = ex + dir * k * p_.res * ux, qy = ey + dir * k * p_.res * uy;
        const int i = static_cast<int>(std::lround((qx - p_.x_min) / p_.res));
        const int j = static_cast<int>(std::lround((p_.y_half - qy) / p_.res));
        if (i < 0 || i >= nx_ || j < 0 || j >= ny_ || !valid[i * ny_ + j]) {return true;}
      }
      return false;
    };
    b.e1x = mx + tmin * ux; b.e1y = my + tmin * uy;
    b.e2x = mx + tmax * ux; b.e2y = my + tmax * uy;
    b.e1_clip = clipped_at(b.e1x, b.e1y, -1.0);
    b.e2_clip = clipped_at(b.e2x, b.e2y, +1.0);
    out.push_back(b);
  }
  std::sort(out.begin(), out.end(), [](const Band & a, const Band & b) {return a.x_near < b.x_near;});
  return out;
}

}  // namespace ar_ground_vision
