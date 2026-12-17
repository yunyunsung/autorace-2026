#include "ar_lane_planner/lane_planner.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <opencv2/imgproc.hpp>

namespace ar_lane_planner
{
namespace
{
// 최소제곱 다항식 (낮은 차수부터)
std::vector<double> polyfit(const std::vector<double> & x, const std::vector<double> & y, int deg)
{
  const int n = static_cast<int>(x.size());
  cv::Mat a(n, deg + 1, CV_64F), b(n, 1, CV_64F), c;
  for (int i = 0; i < n; ++i) {
    double p = 1.0;
    for (int j = 0; j <= deg; ++j) {
      a.at<double>(i, j) = p;
      p *= x[i];
    }
    b.at<double>(i) = y[i];
  }
  cv::solve(a, b, c, cv::DECOMP_SVD);
  return std::vector<double>(c.begin<double>(), c.end<double>());
}

double polyval(const std::vector<double> & c, double x)
{
  double y = 0.0;
  for (auto it = c.rbegin(); it != c.rend(); ++it) {
    y = y * x + *it;
  }
  return y;
}

double polyder_val(const std::vector<double> & c, double x)
{
  double y = 0.0;
  for (int j = static_cast<int>(c.size()) - 1; j >= 1; --j) {
    y = y * x + j * c[j];
  }
  return y;
}

double median(std::vector<double> v)
{
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

bool changes_camera(const PlannerConfig & a, const PlannerConfig & b)
{
  return a.cam_height != b.cam_height || a.cam_x != b.cam_x || a.cam_y != b.cam_y ||
         a.cam_pitch_deg != b.cam_pitch_deg || a.bev_x_min != b.bev_x_min || a.bev_x_max != b.bev_x_max ||
         a.bev_y_half != b.bev_y_half || a.bev_res != b.bev_res || a.lane_width != b.lane_width;
}
}  // namespace

double LanePath::y(double x) const
{
  if (!coef.empty()) {
    // 스무딩 곡선. [x_lo, x_hi] 밖은 끝점 접선 (고차 외삽 발산 방지)
    if (x < x_lo) {return polyval(coef, x_lo) + polyder_val(coef, x_lo) * (x - x_lo);}
    if (x > x_hi) {return polyval(coef, x_hi) + polyder_val(coef, x_hi) * (x - x_hi);}
    return polyval(coef, x);
  }
  return line_b * x;
}

LanePlanner::LanePlanner(const PlannerConfig & cfg)
: cfg_(cfg), width_(cfg.lane_width) {}

void LanePlanner::set_config(const PlannerConfig & cfg)
{
  const bool camera = changes_camera(cfg_, cfg);
  cfg_ = cfg;
  if (camera) {
    rebuild();
  }
}

void LanePlanner::set_camera(const CameraIntrinsics & k, int mask_w, int mask_h)
{
  cam_ = k;
  mask_w_ = mask_w;
  mask_h_ = mask_h;
  rebuild();
}

void LanePlanner::rebuild()
{
  if (!cam_) {
    return;
  }
  const auto k = mask_intrinsics(*cam_, mask_w_, mask_h_);
  bev_.emplace(ground_homography(k, cfg_.cam_x, cfg_.cam_y, cfg_.cam_height, cfg_.cam_pitch_deg * M_PI / 180.0),
    cfg_.bev_x_min, cfg_.bev_x_max, cfg_.bev_y_half, cfg_.bev_res);
  vis_ = bev_->warp(cv::Mat::ones(mask_h_, mask_w_, CV_8U)) > 0;
  const int rows = bev_->rows(), cols = bev_->cols();
  gx_.create(rows, cols, CV_64F);
  gy_.create(rows, cols, CV_64F);
  gr_.create(rows, cols, CV_64F);
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const double x = cfg_.bev_x_max - (r + 0.5) * cfg_.bev_res;
      const double y = cfg_.bev_y_half - (c + 0.5) * cfg_.bev_res;
      gx_.at<double>(r, c) = x;
      gy_.at<double>(r, c) = y;
      gr_.at<double>(r, c) = std::hypot(x, y);
    }
  }
  reset();
}

void LanePlanner::reset()
{
  prev_.reset();
  width_ = cfg_.lane_width;
}

double LanePlanner::vis_start() const
{
  // 차 정면(|y| ≤ 0.15m)이 카메라에 다 보이기 시작하는 거리 [m]
  const int c0 = bev_->col_of(0.15), c1 = bev_->col_of(-0.15);
  int last = -1;
  for (int r = 0; r < vis_.rows; ++r) {
    bool all = true;
    for (int c = c0; c <= c1 && all; ++c) {
      all = vis_.at<uint8_t>(r, c) != 0;
    }
    if (all) {last = r;}
  }
  return last < 0 ? cfg_.bev_x_max : cfg_.bev_x_max - (last + 0.5) * cfg_.bev_res;
}

std::function<double(double)> LanePlanner::predictor(const std::optional<ar_pose::Pose2D> & pose_img) const
{
  // 직전 경로 → 이번 영상 시각 차 기준 y(x). 직전·이번 포즈가 다 있으면 world 를 거쳐 차 이동만큼 옮긴 뒤 2차로 맞춘다
  if (!prev_ || prev_->conf < cfg_.conf_pred_min) {return nullptr;}
  if (prev_->pose_img && pose_img) {
    std::vector<double> xs, ys;
    for (const auto & p : prev_->path) {
      const ar_pose::Point2 b = pose_img->to_base(prev_->pose_img->to_world({p.x, p.y}));
      if (b.x > -0.1 && b.x < 1.6) {
        xs.push_back(b.x);
        ys.push_back(b.y);
      }
    }
    if (xs.size() < 4) {return nullptr;}
    const std::vector<double> c = polyfit(xs, ys, 2);
    return [c](double x) {return polyval(c, x);};
  }
  const LanePath prev = *prev_;
  return [prev](double x) {return prev.y(x);};
}

LanePath LanePlanner::plan(const cv::Mat & da, const std::optional<ar_pose::Pose2D> & pose_img)
{
  if (!ready()) {
    LanePath none;
    none.width = width_;
    return none;
  }
  const Bev & bev = *bev_;
  const cv::Mat da_b = bev.warp(da != 0) > 0;
  const std::function<double(double)> pred = predictor(pose_img);

  // 화면 맨 아래 왜곡 구간을 자르고 나머지 보이는 영역 전체를 전방 방향 띠로 나눈다
  double x0 = vis_start() + cfg_.band_crop;
  const double x1 = cfg_.bev_x_max - cfg_.bev_res;
  if (x1 - x0 < 0.15) {x0 = x1 - 0.15;}
  const int r_top = bev.row_of(x1), r_bot = bev.row_of(x0) + 1;
  cv::Mat dam = cv::Mat::zeros(da_b.size(), CV_8U);
  cv::Mat(da_b & vis_).rowRange(r_top, r_bot).copyTo(dam.rowRange(r_top, r_bot));

  // 내 차로 da 덩어리 하나: 가장 가까이서 시작하고 예측 중심(없으면 정면)에 가까운 덩어리
  cv::Mat lab;
  const int n = cv::connectedComponents(dam, lab, 8, CV_32S);
  if (n <= 1) {
    LanePath r = ring_fallback(da_b, {});
    r.pose_img = pose_img;
    return finish(r);
  }
  std::vector<int> area(n, 0);
  std::vector<double> xn(n, 1e9);
  for (int r = 0; r < lab.rows; ++r) {
    for (int c = 0; c < lab.cols; ++c) {
      const int k = lab.at<int>(r, c);
      if (k > 0) {
        ++area[k];
        xn[k] = std::min(xn[k], gx_.at<double>(r, c));
      }
    }
  }
  int best = 0;
  double best_score = 1e9;
  for (int k = 1; k < n; ++k) {
    if (area[k] * cfg_.bev_res * cfg_.bev_res < cfg_.comp_min_area) {continue;}
    double sy = 0.0;
    int cnt = 0;
    for (int r = 0; r < lab.rows; ++r) {
      for (int c = 0; c < lab.cols; ++c) {
        if (lab.at<int>(r, c) == k && gx_.at<double>(r, c) <= xn[k] + 0.05) {
          sy += gy_.at<double>(r, c);
          ++cnt;
        }
      }
    }
    const double yc = sy / cnt;
    const double yp = pred ? pred(xn[k]) : 0.0;
    const double score = (xn[k] - x0) + std::abs(yc - yp);
    if (score < best_score) {
      best = k;
      best_score = score;
    }
  }
  if (best == 0) {
    LanePath r = ring_fallback(da_b, {});
    r.pose_img = pose_img;
    return finish(r);
  }
  const cv::Mat comp = lab == best;

  // 띠마다 덩어리 da 픽셀의 무게중심
  std::vector<double> edges(cfg_.band_n + 1);
  const double step = (x1 - x0) / cfg_.band_n;
  for (int i = 0; i <= cfg_.band_n; ++i) {edges[i] = x0 + i * step;}
  edges.back() = x1;
  const double band_px = (1.0 / cfg_.bev_res) * (edges[1] - edges[0]);
  std::vector<BandPoint> pts;
  std::vector<double> widths;
  for (int i = 0; i < cfg_.band_n; ++i) {
    const int ra = std::max(bev.row_of(edges[i + 1]), 0);
    const int rb = std::min(bev.row_of(edges[i]) + 1, bev.rows());
    if (rb <= ra) {continue;}
    double sx = 0.0, sy = 0.0;
    int cnt = 0, c_first = -1, c_last = -1;
    for (int r = ra; r < rb; ++r) {
      for (int c = 0; c < comp.cols; ++c) {
        if (comp.at<uint8_t>(r, c)) {
          sx += gx_.at<double>(r, c);
          sy += gy_.at<double>(r, c);
          ++cnt;
          if (c_first < 0 || c < c_first) {c_first = c;}
          c_last = std::max(c_last, c);
        }
      }
    }
    if (cnt < cfg_.band_min_fill * band_px * (width_ / cfg_.bev_res)) {continue;}   // da 가 거의 없음
    // 띠 행 전부에서 보이는 열인가
    auto col_visible = [&](int c) {
        for (int r = ra; r < rb; ++r) {
          if (!vis_.at<uint8_t>(r, c)) {return false;}
        }
        return true;
      };
    bool cut = c_first - 2 < 0 || !col_visible(c_first - 2) || !col_visible(c_first - 1) ||
      c_last + 3 > comp.cols || !col_visible(c_last + 1) || !col_visible(c_last + 2);
    pts.push_back({sx / cnt, sy / cnt, cut ? Source::kDaEdge : Source::kDa});
    if (!cut) {widths.push_back(static_cast<double>(cnt) / (rb - ra) * cfg_.bev_res);}
  }
  if (widths.size() >= 3) {
    width_ += cfg_.width_alpha * (median(widths) - width_);
  }
  if (static_cast<int>(pts.size()) < cfg_.band_min) {
    LanePath r = ring_fallback(da_b, pts);
    r.pose_img = pose_img;
    return finish(r);
  }

  // 스무딩: 4점 이상 2차, 3점 1차. fit_tol 넘게 벗어난 점 하나는 빼고 다시 맞춘다 (남는 자유도가 있을 때만)
  std::sort(pts.begin(), pts.end(), [](const BandPoint & a, const BandPoint & b) {return a.x < b.x;});
  const size_t np = pts.size();
  std::vector<bool> keep(np, true);
  auto fit = [&]() {
      std::vector<double> xs, ys;
      for (size_t i = 0; i < np; ++i) {
        if (keep[i]) {
          xs.push_back(pts[i].x);
          ys.push_back(pts[i].y);
        }
      }
      return polyfit(xs, ys, xs.size() >= 4 ? 2 : 1);
    };
  std::vector<double> coef = fit();
  size_t worst = 0;
  double worst_res = -1.0;
  for (size_t i = 0; i < np; ++i) {
    const double res = std::abs(polyval(coef, pts[i].x) - pts[i].y);
    if (res > worst_res) {
      worst_res = res;
      worst = i;
    }
  }
  if (worst_res > cfg_.fit_tol && np > 4) {
    keep[worst] = false;
    coef = fit();
  }

  LanePath res;
  res.pose_img = pose_img;
  res.coef = coef;
  res.points = pts;
  res.width = width_;
  int kept = 0, n_da = 0, n_edge = 0;
  double sum_x = 0.0;
  res.x_lo = 1e9;
  res.x_hi = -1e9;
  for (size_t i = 0; i < np; ++i) {
    if (!keep[i]) {continue;}
    ++kept;
    sum_x += pts[i].x;
    res.x_lo = std::min(res.x_lo, pts[i].x);
    res.x_hi = std::max(res.x_hi, pts[i].x);
    (pts[i].source == Source::kDaEdge ? n_edge : n_da)++;
  }
  const double raw = static_cast<double>(kept) / cfg_.band_n;
  double conf = raw;
  const double xm = sum_x / kept;
  if (raw < cfg_.conf_strong && pred && std::abs(res.y(xm) - pred(xm)) > cfg_.jump_max) {
    conf *= 0.3;     // 근거가 약한데 직전과 크게 다름 → 의심 (근거가 강하면 새 값을 믿는다)
  }
  res.conf = std::min(conf, 1.0);
  res.source = n_edge > n_da ? Source::kDaEdge : Source::kDa;
  if (res.conf < cfg_.ring_below) {
    LanePath ring = ring_fallback(da_b, pts);
    ring.pose_img = pose_img;
    if (ring.conf > res.conf) {
      return finish(ring);
    }
  }
  res = finish(res);                   // 경로 점까지 채워 둬야 다음 프레임 예측에 쓸 수 있다
  if (res.conf >= cfg_.conf_pred_min) {
    prev_ = res;
  }
  return res;
}

LanePath LanePlanner::ring_fallback(const cv::Mat & da_b, std::vector<BandPoint> pts) const
{
  // 차 앞 고리(r0 ~ r0+dr) 안 '내 차로' da 덩어리 무게중심을 목표점으로 하는 직선 (급코너에서 띠 점이 모자랄 때)
  LanePath none;
  none.width = width_;
  none.points = pts;
  const cv::Mat m = (da_b & vis_) / 255;
  if (cv::countNonZero(m) < 50) {return none;}
  cv::Mat lab;
  const int n = cv::connectedComponents(m, lab, 8, CV_32S);
  double vis_r = 1e9;
  std::vector<double> dmin(n, 1e9);
  for (int r = 0; r < lab.rows; ++r) {
    for (int c = 0; c < lab.cols; ++c) {
      const double rr = gr_.at<double>(r, c);
      if (vis_.at<uint8_t>(r, c)) {vis_r = std::min(vis_r, rr);}
      const int k = lab.at<int>(r, c);
      if (k > 0) {dmin[k] = std::min(dmin[k], rr);}
    }
  }
  int best = 0;
  double best_d = 1e9;
  for (int k = 1; k < n; ++k) {
    if (dmin[k] < best_d) {
      best = k;
      best_d = dmin[k];
    }
  }
  if (best == 0 || best_d > vis_r + cfg_.ring_touch) {return none;}   // 차 바로 앞까지 안 이어진 da = 다른 차로
  const double r0 = std::max(cfg_.ring_r0, best_d + 0.05);
  double sx = 0.0, sy = 0.0;
  int cnt = 0;
  for (int r = 0; r < lab.rows; ++r) {
    for (int c = 0; c < lab.cols; ++c) {
      const double rr = gr_.at<double>(r, c);
      if (lab.at<int>(r, c) == best && rr >= r0 && rr <= r0 + cfg_.ring_dr) {
        sx += gx_.at<double>(r, c);
        sy += gy_.at<double>(r, c);
        ++cnt;
      }
    }
  }
  if (cnt * cfg_.bev_res * cfg_.bev_res < cfg_.ring_min_area) {return none;}
  const double tx = sx / cnt, ty = sy / cnt;
  LanePath res = none;
  res.source = Source::kDaRing;
  res.conf = cfg_.conf_ring;
  res.ray = std::array<double, 2>{tx, ty};
  res.line_b = tx > 0.05 ? ty / tx : 0.0;
  return res;
}

LanePath LanePlanner::finish(LanePath r) const
{
  if (r.source == Source::kNone) {return r;}
  const int n = static_cast<int>(std::ceil((cfg_.path_x_max + 1e-9 - cfg_.path_x_min) / cfg_.path_step));
  if (r.ray) {
    // 원점 → 목표점 직선 위, 원점에서 path_x_min ~ path_x_max 거리
    const auto [tx, ty] = *r.ray;
    const double d = std::max(std::hypot(tx, ty), 1e-3);
    for (int i = 0; i < n; ++i) {
      const double t = (cfg_.path_x_min + i * cfg_.path_step) / d;
      r.path.push_back({tx * t, ty * t});
    }
  } else {
    for (int i = 0; i < n; ++i) {
      const double x = cfg_.path_x_min + i * cfg_.path_step;
      r.path.push_back({x, r.y(x)});
    }
  }
  return r;
}

}  // namespace ar_lane_planner
