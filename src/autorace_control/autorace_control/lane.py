"""da 마스크 → 차로 중심 경로 (ROS 의존 없음). ll 은 쓰지 않는다 (DA 띠 중점 방식).

절차
1. da 마스크를 BEV(바닥 좌표, base_link)로 편다.
2. 화면 맨 아래(차에 가장 가까운 쪽)는 왜곡이 커서 버린다:
   카메라가 보기 시작하는 거리 + _BAND_CROP 부터 BEV 끝(x_max)까지 보이는 영역 전체를 쓴다.
3. 그 안에서 '내 차로' da 덩어리 하나를 고른다(가장 가까이서 시작하고 예측 중심에 가까운 덩어리).
4. 그 구간을 전방(x) 방향 띠 _BAND_N(8)개로 나누고, 띠마다 덩어리 da 픽셀의 무게중심을 점으로 찍는다.
   - da 가 띠의 일정 비율(_BAND_MIN_FILL) 미만이면 그 띠는 버린다.
   - 시야 경계에 닿은 띠도 똑같이 무게중심을 쓴다(경계 오프셋 없음). 표시만 da_edge.
5. 점들을 다항식(4점 이상 2차, 3점 1차)으로 스무딩해 경로로 쓴다.
   3cm 넘게 벗어난 점 하나는 빼고 다시 맞춘다. 점 범위 밖은 끝점 접선으로 연장(외삽 발산 방지).
6. 신뢰도 conf = 유효 띠 수 / 띠 수, 근거가 약한데 직전과 크게 다르면 감점.
7. 유효 띠가 _BAND_MIN 개 미만이면 da 고리 폴백.
"""
import cv2
import numpy as np

SRC_NONE, SRC_LL_BOTH, SRC_LL_RIGHT, SRC_DA, SRC_LL_LEFT, SRC_DA_RING, SRC_DA_EDGE = 0, 1, 2, 3, 4, 5, 6
SRC_NAMES = {0: "none", 1: "ll_both", 2: "ll_right", 3: "da", 4: "ll_left", 5: "da_ring", 6: "da_edge"}

# DA 띠 중점 방식 (내부 상수, 튜닝 파라미터 아님)
_BAND_N = 8          # 띠 개수 (잘라낸 뒤 x_max 까지 전체를 나눔, 띠 하나 약 9cm)
_BAND_CROP = 0.10    # 시야 시작 거리에서 이만큼 더 버림 [m] (화면 맨 아래 왜곡)
_BAND_MIN = 3        # 유효 띠가 이보다 적으면 고리 폴백
_FIT_TOL = 0.03      # 스무딩 곡선에서 이만큼 [m] 넘게 벗어난 중점 하나는 뺀다
_BAND_MIN_FILL = 0.15  # 띠 안 da 픽셀이 (띠 행 수 × 차로 폭)의 이 비율 미만이면 그 띠는 버림
_COMP_MIN_AREA = 0.01  # 이보다 작은 da 덩어리는 잡음 [m²]


class LaneResult:
    def __init__(self, coef, conf, source, pose_img, width, points, ray=None, fit=None):
        self.ray = ray              # da_ring 폴백일 때 목표점 (x, y): 경로 = 원점→목표 직선
        self.fit = fit              # (다항식 계수, x_lo, x_hi): 띠 중점 스무딩 곡선. 범위 밖은 접선 연장
        self.coef = coef            # (a, b, c), 이미지 시점 base_link (2차 근사, 참고용)
        self.conf = conf
        self.source = source
        self.pose_img = pose_img    # 이미지 시점 world 포즈 (odom 없으면 None)
        self.width = width
        self.points = points        # Nx3 (x, y, src) 디버그용

    def y(self, x):
        if self.fit is not None:
            return _fit_y(self.fit, x)
        a, b, c = self.coef
        return a * x * x + b * x + c

    def curvature(self, x):
        a, b, _ = self.coef
        dy = 2 * a * x + b
        return 2 * a / (1 + dy * dy) ** 1.5

    def sample(self, x0=0.05, x1=1.3, step=0.05):
        if self.ray is not None:
            tx, ty = self.ray
            d = np.hypot(tx, ty)
            ts = np.arange(0.05, 1.3 + 1e-9, step) / max(d, 1e-3)
            return np.stack([tx * ts, ty * ts], axis=1)
        xs = np.arange(x0, x1 + 1e-9, step)
        return np.stack([xs, self.y(xs)], axis=1)


class LaneEstimator:
    def __init__(self, p, bev):
        self.p = p                  # dict (params.yaml 의 lane 섹션)
        self.bev = bev
        self.width = p["W"]         # 실측 차로폭 이동평균
        self.prev = None            # 직전 결과 (예측용)
        self._vis = None            # BEV 에서 카메라에 실제로 보이는 영역
        self._grid = None

    def _visible(self, shape):
        if self._vis is None or self._vis_shape != shape:
            self._vis = self.bev.warp(np.ones(shape, np.uint8)) > 0
            self._vis_shape = shape
        return self._vis

    def _pred_y(self, x, pose_img):
        """직전 중심선을 이번 이미지 시점 base 로 옮긴 예측 y(x). 없으면 0(정면)."""
        if self.prev is None:
            return None
        if self.prev.pose_img is not None and pose_img is not None:
            pts = self.prev.pose_img.pts_to_world(self.prev.sample())
            pb = pose_img.pts_to_base(pts)
            pb = pb[(pb[:, 0] > -0.1) & (pb[:, 0] < 1.6)]
            if len(pb) < 4:
                return None
            coef = np.polyfit(pb[:, 0], pb[:, 1], 2)
            return lambda xx: float(np.polyval(coef, xx))
        return lambda xx: float(self.prev.y(xx))

    def _vis_start(self, vis):
        """차 정면(|y| ≤ 0.15m)이 카메라에 다 보이기 시작하는 거리 [m]."""
        c0, c1 = self.bev.col_of(0.15), self.bev.col_of(-0.15)
        rows = np.nonzero(vis[:, c0:c1 + 1].all(axis=1))[0]
        if len(rows) == 0:
            return self.bev.x_max
        return float(self.bev.x_max - (rows.max() + 0.5) * self.bev.res)   # 가장 아래(가까운) 행

    def extract(self, da, ll=None, pose_img=None):
        """da: uint8/bool 마스크. ll 은 받기만 하고 쓰지 않는다. 반환 LaneResult."""
        p = self.p
        bev = self.bev
        da_b = self.bev.warp(da.astype(np.uint8)) > 0
        vis = self._visible(da.shape)
        X, Y, _ = self._xy_grid(da_b.shape)

        pred = self._pred_y(None, pose_img) if self.prev is not None and self.prev.conf >= p["conf_pred_min"] else None

        # 화면 맨 아래(가까운 쪽) 왜곡 구간을 자르고, 나머지 보이는 영역 전체(x_max 까지)를 전방(x) 방향 띠로 나눈다
        x0 = self._vis_start(vis) + _BAND_CROP
        x1 = bev.x_max - bev.res
        if x1 - x0 < 0.15:
            x0 = x1 - 0.15
        r_top, r_bot = bev.row_of(x1), bev.row_of(x0) + 1
        dam = np.zeros_like(da_b)
        dam[r_top:r_bot] = (da_b & vis)[r_top:r_bot]

        # 내 차로 da 덩어리 하나만 쓴다: 가장 가까운 띠에서 예측 중심(없으면 정면)에 가장 가까운 덩어리
        n, lab = cv2.connectedComponents(dam.astype(np.uint8), connectivity=8)
        if n <= 1:
            return self._ring_fallback(da_b, vis, pose_img, np.zeros((0, 3)))
        best, best_score = 0, 1e9
        for k in range(1, n):
            m = lab == k
            if m.sum() * bev.res ** 2 < _COMP_MIN_AREA:
                continue
            xn = float(X[m].min())                             # 덩어리의 가장 가까운 거리
            near = m & (X <= xn + 0.05)
            yc = float(Y[near].mean())
            yp = pred(xn) if pred is not None else 0.0
            score = (xn - x0) + abs(yc - yp)                   # 가까이서 시작하고 예측 중심에 가까울수록
            if score < best_score:
                best, best_score = k, score
        if best == 0:
            return self._ring_fallback(da_b, vis, pose_img, np.zeros((0, 3)))
        comp = lab == best

        # 띠마다 그 덩어리 da 픽셀의 무게중심 (직사각형 안 DA 중점)
        edges = np.linspace(x0, x1, _BAND_N + 1)
        band_px = (bev.res ** -1) * (edges[1] - edges[0])        # 띠 하나의 행 수
        pts, widths = [], []
        for xa, xb in zip(edges[:-1], edges[1:]):
            ra, rb = max(bev.row_of(xb), 0), min(bev.row_of(xa) + 1, bev.rows)
            if rb <= ra:
                continue
            m = comp[ra:rb]
            cnt = int(m.sum())
            if cnt < _BAND_MIN_FILL * band_px * (self.width / bev.res):
                continue                                       # 이 띠에는 da 가 거의 없음
            # 띠 안 덩어리 da 픽셀의 무게중심. 시야 경계에 닿은 띠는 표시만 da_edge 로 (화면 확인용, 계산은 같다)
            xs, ys = X[ra:rb][m], Y[ra:rb][m]
            cols = np.nonzero(m.any(axis=0))[0]
            vrow = vis[ra:rb].all(axis=0)
            cut = (cols[0] - 2 < 0 or not vrow[max(cols[0] - 2, 0):cols[0]].all()
                   or cols[-1] + 3 > len(vrow) or not vrow[cols[-1] + 1:cols[-1] + 3].all())
            pts.append((float(xs.mean()), float(ys.mean()), SRC_DA_EDGE if cut else SRC_DA))
            if not cut:
                widths.append(cnt / (rb - ra) * bev.res)

        if len(widths) >= 3:
            self.width += p["width_alpha"] * (float(np.median(widths)) - self.width)
        if len(pts) < _BAND_MIN:
            return self._ring_fallback(da_b, vis, pose_img, np.array(pts).reshape(-1, 3))

        P = np.array(pts, dtype=np.float64)
        P = P[np.argsort(P[:, 0])]
        w = np.ones(len(P))
        fit, keep = _smooth_fit(P[:, 0], P[:, 1], w)
        xq = np.linspace(fit[1], fit[2], 8)
        coef = np.polyfit(xq, _fit_y(fit, xq), 2)              # 2차 근사 (curvature·참고용)
        raw = float(keep.sum()) / _BAND_N
        conf = raw
        xm = float(P[keep, 0].mean())
        if raw < p["conf_strong"] and pred is not None and abs(_fit_y(fit, xm) - pred(xm)) > p["jump_max"]:
            conf *= 0.3              # 근거가 약한데 직전과 크게 다름 → 의심 (근거가 강하면 새 값을 믿는다)
        srcs = P[keep, 2].astype(int).tolist()
        source = max(set(srcs), key=srcs.count)
        res = LaneResult(tuple(float(v) for v in coef), min(conf, 1.0), source, pose_img, self.width, P, fit=fit)
        if res.conf < p["ring_below"]:
            ring = self._ring_fallback(da_b, vis, pose_img, P)
            if ring.conf > res.conf:
                return ring
        if res.conf >= p["conf_pred_min"]:
            self.prev = res
        return res

    def _xy_grid(self, shape):
        """BEV 칸마다 바닥 좌표 (X 전방, Y 왼쪽, 거리)."""
        if self._grid is None or self._grid[0].shape != shape:
            rr, cc = np.mgrid[0:shape[0], 0:shape[1]]
            X = self.bev.x_max - (rr + 0.5) * self.bev.res
            Y = self.bev.y_half - (cc + 0.5) * self.bev.res
            self._grid = (X, Y, np.hypot(X, Y))
        return self._grid

    def _ring_fallback(self, da_b, vis, pose_img, P):
        """행 스캔 실패(차로가 차에 대해 크게 비스듬함, 급코너) 시: 차 앞 고리(r0~r1) 안의
        '내 차로' da 덩어리 무게중심을 목표점으로 한다. 이 모델의 da 는 내 차로만 칠하므로 성립."""
        p = self.p
        none = LaneResult((0.0, 0.0, 0.0), 0.0, SRC_NONE, pose_img, self.width, P)
        m = (da_b & vis).astype(np.uint8)
        if m.sum() < 50:
            return none
        n, lab = cv2.connectedComponents(m, connectivity=8)
        X, Y, R = self._xy_grid(m.shape)
        vis_start = float(R[vis].min())          # 카메라가 보기 시작하는 거리
        best, best_d = 0, 1e9
        for k in range(1, n):
            d = float(R[lab == k].min())           # 차에 가장 가까운 덩어리 = 내 차로
            if d < best_d:
                best, best_d = k, d
        if best == 0 or best_d > vis_start + p["ring_touch"]:
            return none                          # 차 바로 앞까지 이어지지 않은 da = 다른 차로일 수 있음
        r0 = max(p["ring_r0"], best_d + 0.05)
        ring = (lab == best) & (R >= r0) & (R <= r0 + p["ring_dr"])
        if ring.sum() * self.bev.res ** 2 < p["ring_min_area"]:
            return none
        tx, ty = float(X[ring].mean()), float(Y[ring].mean())
        b = ty / tx if tx > 0.05 else 0.0
        return LaneResult((0.0, b, 0.0), p["conf_ring"], SRC_DA_RING, pose_img, self.width, P, ray=(tx, ty))

    def reset(self):
        self.prev = None
        self.width = self.p["W"]


def _smooth_fit(x, y, w):
    """띠 중점 → 가중 다항식 스무딩. 차수: 4점 이상 2차, 3점 1차 (3차는 곡선에서 끝이 뒤집혀 쓰지 않음).
    잔차가 _FIT_TOL 넘는 점이 있으면 가장 큰 하나를 빼고 다시 맞춘다(남는 자유도가 있을 때만).
    반환 ((계수, x_lo, x_hi), 사용한 점 마스크)"""
    keep = np.ones(len(x), dtype=bool)

    def _fit(k):
        n = int(k.sum())
        deg = 2 if n >= 4 else 1
        return np.polyfit(x[k], y[k], deg, w=w[k])

    c = _fit(keep)
    res = np.abs(np.polyval(c, x) - y)
    if res.max() > _FIT_TOL and keep.sum() > 4:
        keep[int(np.argmax(res))] = False
        c = _fit(keep)
    return (c, float(x[keep].min()), float(x[keep].max())), keep


def _fit_y(fit, x):
    """스무딩 곡선 y(x). [x_lo, x_hi] 밖은 끝점 접선으로 연장(고차 다항식 외삽 발산 방지)."""
    c, lo, hi = fit
    dc = np.polyder(c)
    xq = np.asarray(x, dtype=np.float64)
    y = np.polyval(c, np.clip(xq, lo, hi))
    y = np.where(xq < lo, np.polyval(c, lo) + np.polyval(dc, lo) * (xq - lo), y)
    y = np.where(xq > hi, np.polyval(c, hi) + np.polyval(dc, hi) * (xq - hi), y)
    return float(y) if y.ndim == 0 else y
