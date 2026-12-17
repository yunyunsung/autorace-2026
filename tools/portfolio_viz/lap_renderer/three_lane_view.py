"""미션 7(3차선) 화면: 고정 Frenet 지도(s = 차로 방향, d = 왼쪽 +) 위에 노드가 실제로 고른 경로.

근거 (모두 녹화·로그된 것):
- 지도 좌표: race.log `Frenet 좌표 고정: 원점 … 방향 …` 시각과 `추적 시작: … 지금 차와 X°` (차로 축 = 그때 차 방향 + X)
- 차 자세: 노드와 같은 방식(ImuOdom) = /odom 속도 적분 거리 + /imu 자이로 적분 요
- 차로: 가운데 차로 중심 = `가운데 차로 중심 = 시작선 가운데 (차에서 옆으로 +Y m)`, 폭 lane_width, 3개
- 섬·입구: 설정값(island_s, entry_*) + 로그의 시작선 거리, 갈림길 확정(`[FORK] 갈림길 … 확정`) 뒤 반대쪽 차로까지 넓힘
- 고른 경로: `[PATH]`/`[PATH LOCK]` 로그의 통과점 (s 구간, d). 통과점 사이 곡선은 노드 규칙(곡률 0.6·kappa_max 안의 가장 짧은 5차 곡선,
  자리가 남으면 늦게 시작)을 따라 다시 그린 근사
- 바닥 그림: 녹화된 카메라 영상을 바닥에 펴서 지도에 이어 붙인 것, 라이다 점: /ar/lidar/points_base 를 그 시각 자세로 옮긴 것
viz_geom(11-19 이후 bag)이 있으면 견준 후보까지 있지만 여기서는 쓰지 않는다 (로그만으로 같은 그림이 나오게).
"""
import bisect
import math
import re

import cv2
import numpy as np

LANE_W = 0.52
KAPPA_MAX = 1.5
ISLAND_MAP = 4.36       # 도면 시작선 → 섬 시작 (static_obstacle.yaml island_s)
BUMPER = 0.26
ISLAND_TIP = 0.23
ENTRY_HALF, TAPER_S0, TAPER_S1 = 0.28, 0.04, 0.54
LOOKAHEAD = 0.4         # path_tracker.lookahead (11-18)


def parse_log(lines, t0e):
    """race.log 에서 3차선 판단 기록 (시각은 bag 기준 초)."""
    def bt(line):
        m = re.search(r"\[(\d{10}\.\d+)\]", line)
        return float(m.group(1)) - t0e if m else None
    r = dict(paths=[], origin_t=None, axis_rel=None, center_d=0.0, line_ahead=0.4, fork_t=None, fork_dir=None, fork_votes=None,
             end_t=None, on_t=None)
    for ln in lines:
        if "static_obstacle" not in ln:
            continue
        if "켜짐:" in ln and r["on_t"] is None:
            r["on_t"] = bt(ln)
            m = re.search(r"시작선 ([\d.]+) m 앞", ln)
            if m:
                r["line_ahead"] = float(m.group(1))
        m = re.search(r"시작선 ([\d.]+) m 앞에서 추적 시작", ln)
        if m:
            r["line_ahead"] = float(m.group(1))
        m = re.search(r"가운데 차로 중심 = .*옆으로 ([-+\d.]+) m", ln)
        if m:
            r["center_d"] = float(m.group(1))
        m = re.search(r"지금 차와 ([-+\d.]+)°", ln)
        if m and r["axis_rel"] is None:
            r["axis_rel"] = math.radians(float(m.group(1)))
        if "Frenet 좌표 고정" in ln and r["origin_t"] is None:
            r["origin_t"] = bt(ln)
        m = re.search(r"\[FORK\] 갈림길 (왼쪽|오른쪽) 확정 \(표지판 (\d+)/(\d+)", ln)
        if m and r["fork_t"] is None:
            r["fork_t"], r["fork_dir"], r["fork_votes"] = bt(ln), ("L" if m.group(1) == "왼쪽" else "R"), (int(m.group(2)), int(m.group(3)))
        if "[FORK] 끝" in ln and r["end_t"] is None:
            r["end_t"] = bt(ln)
        m = re.search(r"\[(PATH(?: LOCK)?)\] rows (\d+), seg (-?\d+)/(\d+) clean, cost ([\d.]+)(.*?)\| pass (.*)$", ln)
        if m:
            passes = [(float(a), float(b), float(d)) for a, b, d in re.findall(r"s([-\d.]+)-([-\d.]+) d([-+\d.]+)", m.group(7))]
            r["paths"].append(dict(t=bt(ln), lock=m.group(1) == "PATH LOCK", rows=int(m.group(2)), clean=int(m.group(3)),
                                   total=int(m.group(4)), cost=float(m.group(5)), hit="HIT/OVER" in m.group(6), passes=passes))
    return r


class Pose:
    """노드의 ImuOdom 과 같은 방식: 거리 = odom 속도 적분, 요 = 자이로 적분."""

    def __init__(self, imu, odom, bias=-0.0001):
        ot = [o["t"] for o in odom]
        yaw = x = y = 0.0
        last = None
        self.t, self.p = [], []
        for s in imu:
            if last is not None:
                dt = s["t"] - last
                yaw += (s["gz"] - bias) * dt
                v = odom[max(bisect.bisect_right(ot, s["t"]) - 1, 0)]["v"]
                x += v * dt * math.cos(yaw)
                y += v * dt * math.sin(yaw)
            last = s["t"]
            self.t.append(s["t"])
            self.p.append((x, y, yaw))

    def at(self, t):
        return self.p[max(bisect.bisect_right(self.t, t) - 1, 0)]


def quintic(s0, s1, d0, m0, d1, n=24):
    """(d0, 기울기 m0, d''=0) → (d1, 0, 0) 5차 다항."""
    L = s1 - s0
    if L <= 1e-3:
        return [(s1, d1)]
    a0, a1, a2 = d0, m0 * L, 0.0
    # d(u) = a0 + a1 u + a2 u² + a3 u³ + a4 u⁴ + a5 u⁵,  d(1)=d1, d'(1)=0, d''(1)=0
    A = np.array([[1, 1, 1], [3, 4, 5], [6, 12, 20]], float)
    b = np.array([d1 - a0 - a1 - a2, -a1 - 2 * a2, -2 * a2])
    a3, a4, a5 = np.linalg.solve(A, b)
    out = []
    for k in range(1, n + 1):
        u = k / n
        out.append((s0 + u * L, a0 + a1 * u + a2 * u * u + a3 * u ** 3 + a4 * u ** 4 + a5 * u ** 5))
    return out


def need_len(dd):
    return math.sqrt(5.774 * abs(dd) / (0.6 * KAPPA_MAX)) if abs(dd) > 1e-3 else 0.0


def build_path(car, passes):
    """차(s, d, a)에서 통과점들을 노드 규칙대로 이은 경로 [(s, d)]."""
    s, d, a = car
    m0 = math.tan(max(-1.2, min(1.2, a)))
    pts = [(s, d)]
    cur_s, cur_d, cur_m = s, d, m0
    for (pa, pb, pd) in passes:
        if pb <= cur_s:
            continue
        pa = max(pa, cur_s)
        L = min(max(need_len(pd - cur_d), 0.25), pa - cur_s) if pa > cur_s else 0.0
        if L > 0.05:
            start = pa - L
            if start > cur_s and abs(cur_m) < 1e-3:
                pts.append((start, cur_d))
            elif start > cur_s:      # 기울어진 채 출발: 처음부터 곡선
                start = cur_s
            pts += quintic(start, pa, cur_d, cur_m if start == cur_s else 0.0, pd)
        pts.append((pb, pd))
        cur_s, cur_d, cur_m = pb, pd, 0.0
    return pts


class ThreeLane:
    def __init__(self, D, log_lines, t0e, G2P):
        self.L = parse_log(log_lines, t0e)
        self.ok = self.L["origin_t"] is not None and self.L["axis_rel"] is not None and self.L["paths"]
        if not self.ok:
            return
        self.pose = Pose(D["/imu"], D["/odom"])
        ox, oy, oyaw = self.pose.at(self.L["origin_t"])
        self.ox, self.oy, self.axis = ox, oy, oyaw + self.L["axis_rel"]
        self.c_d = self.L["center_d"]
        la = self.L["line_ahead"]
        self.island_s = ISLAND_MAP + la + BUMPER
        self.entry_s = la + 0.20
        self.G2P_inv = np.linalg.inv(G2P)
        self.lidar = D["/ar/lidar/points_base"]
        self.lt = [s["t"] for s in self.lidar]
        self.pt = [p["t"] for p in self.L["paths"]]
        # 지도 (전체 구간): s -0.6 ~ 8.6, d -1.3 ~ 1.5, 100 px/m
        self.PPM = 100.0
        self.S0, self.S1, self.D0, self.D1 = -0.8, 8.6, -1.3, 1.6
        self.mw, self.mh = int((self.D1 - self.D0) * self.PPM), int((self.S1 - self.S0) * self.PPM)
        self.mosaic = np.full((self.mh, self.mw, 3), 24, np.uint8)
        self.best = np.full((self.mh, self.mw), np.inf, np.float32)
        self.hits = np.zeros((self.mh, self.mw), np.uint8)
        self.C = np.array([[0, -self.PPM, self.D1 * self.PPM], [-self.PPM, 0, self.S1 * self.PPM], [0, 0, 1.0]])
        rr, cc = np.mgrid[0:self.mh, 0:self.mw].astype(np.float32)
        self.gs, self.gd = self.S1 - rr / self.PPM, self.D1 - cc / self.PPM
        self.trail = []
        self.ghosts = []
        self.last_scan = -1
        self.last_path_i = -1
        self.cur_path = None

    # 좌표
    def car_sd(self, t):
        x, y, yaw = self.pose.at(t)
        dx, dy = x - self.ox, y - self.oy
        c, s = math.cos(self.axis), math.sin(self.axis)
        return c * dx + s * dy, -s * dx + c * dy, yaw - self.axis

    def B(self, car):
        s, d, a = car
        return np.array([[math.cos(a), -math.sin(a), s], [math.sin(a), math.cos(a), d], [0, 0, 1.0]])

    def half_road(self, s):
        full = 1.5 * LANE_W
        u = s - self.entry_s
        if u < TAPER_S0:
            return ENTRY_HALF
        if u < TAPER_S1:
            return ENTRY_HALF + (full - ENTRY_HALF) * (u - TAPER_S0) / (TAPER_S1 - TAPER_S0)
        return full

    def in_mission(self, t):
        return self.L["on_t"] is not None and t >= self.L["on_t"]

    # 지도 쌓기 (순서대로 불러야 한다)
    def add_camera(self, img_full, t):
        car = self.car_sd(t)
        CB = self.C @ self.B(car)
        roi = np.array([[0.60, 0.55], [1.7, 1.0], [1.7, -1.0], [0.60, -0.55]])
        poly = (CB @ np.c_[roi, np.ones(4)].T).T
        poly = (poly[:, :2] / poly[:, 2:]).astype(np.int32)
        x0, y0 = np.maximum(poly.min(0) - 2, 0)
        x1, y1 = np.minimum(poly.max(0) + 2, [self.mw, self.mh])
        if x1 <= x0 or y1 <= y0:
            return
        T = np.array([[1, 0, -x0], [0, 1, -y0], [0, 0, 1.0]])
        Hm = T @ CB @ self.G2P_inv
        size = (int(x1 - x0), int(y1 - y0))
        warped = cv2.warpPerspective(img_full, Hm, size, flags=cv2.INTER_LINEAR)
        mask = np.zeros(size[::-1], np.uint8)
        cv2.fillPoly(mask, [(poly - [x0, y0]).reshape(-1, 1, 2)], 255)
        dist = np.hypot(self.gs[y0:y1, x0:x1] - car[0], self.gd[y0:y1, x0:x1] - car[1])
        best = self.best[y0:y1, x0:x1]
        take = (mask > 0) & (dist < best - 0.02)
        self.mosaic[y0:y1, x0:x1][take] = warped[take]
        best[take] = dist[take]

    def scan_sd(self, sc):
        car = self.car_sd(sc["t"])
        p = np.c_[sc["x"], sc["y"]]
        if not len(p):
            return np.zeros((0, 2))
        B = self.B(car)
        q = (B[:2, :2] @ p.T).T + B[:2, 2]
        return q

    def step(self, t, img_full):
        """t 까지 지도·경로 갱신."""
        if not self.in_mission(t):
            return
        self.add_camera(img_full, t)
        i = bisect.bisect_right(self.lt, t) - 1
        while self.last_scan < i:
            self.last_scan += 1
            sc = self.lidar[self.last_scan]
            if sc["t"] < self.L["on_t"]:
                continue
            q = self.scan_sd(sc)
            if len(q):
                c = np.round((self.D1 - q[:, 1]) * self.PPM).astype(int)
                r = np.round((self.S1 - q[:, 0]) * self.PPM).astype(int)
                ok = (c >= 0) & (c < self.mw) & (r >= 0) & (r < self.mh)
                fr = np.zeros_like(self.hits)
                fr[r[ok], c[ok]] = 1
                self.hits = cv2.add(self.hits, cv2.dilate(fr, np.ones((2, 2), np.uint8)))
        car = self.car_sd(t)
        self.trail.append(car[:2])
        j = bisect.bisect_right(self.pt, t) - 1
        if j >= 0 and j != self.last_path_i:
            P = self.L["paths"][j]
            new = build_path(self.car_sd(P["t"]), P["passes"])
            if self.cur_path is not None and self._changed(self.cur_path, new):
                self.ghosts = (self.ghosts + [self.cur_path])[-4:]
            self.cur_path = new
            self.last_path_i = j

    @staticmethod
    def _changed(a, b, tol=0.08):
        a, b = np.array(a), np.array(b)
        lo, hi = max(a[0, 0], b[0, 0]), min(a[-1, 0], b[-1, 0])
        if hi - lo < 0.15:
            return False
        s = np.arange(lo, hi, 0.05)
        return float(np.max(np.abs(np.interp(s, a[:, 0], a[:, 1]) - np.interp(s, b[:, 0], b[:, 1])))) > tol

    def plan_at(self, t):
        j = bisect.bisect_right(self.pt, t) - 1
        return self.L["paths"][j] if j >= 0 else None

    def island_poly(self, t):
        """섬 (가상 장애물): 가운데 차로, 확정 뒤 반대쪽 차로까지. 앞쪽 끝은 뾰족."""
        s0, s1 = self.island_s, self.island_s + 3.2
        lo, hi = self.c_d - LANE_W / 2, self.c_d + LANE_W / 2
        if self.L["fork_t"] is not None and t >= self.L["fork_t"]:
            if self.L["fork_dir"] == "L":
                lo -= LANE_W
            else:
                hi += LANE_W
        mid = (lo + hi) / 2
        return [(s0, mid), (s0 + ISLAND_TIP, hi), (s1, hi), (s1, lo), (s0 + ISLAND_TIP, lo)]

    def target(self, car, path):
        """Pure Pursuit 목표점: 경로에서 뒷축으로부터 Ld 이상인 첫 점 (차 앞쪽)."""
        if not path:
            return None
        s, d, a = car
        for ps, pd in path:
            if ps > s and math.hypot(ps - s, pd - d) >= LOOKAHEAD:
                return ps, pd
        return path[-1]


def draw_follow(tl, t, size, steer):
    """② 확대 지도 (차를 따라감). size = (w, h). 반환 BGR 이미지와 그려진 것 요약."""
    w, h = size
    ppm = 165.0
    car = tl.car_sd(t)
    s_lo = car[0] - 0.75
    s_hi = s_lo + h / ppm
    d_c = 0.15 if abs(car[1] - 0.15) < 0.6 else car[1]
    d_hi = tl.c_d + w / ppm / 2
    d_lo = d_hi - w / ppm
    # 지도에서 잘라 확대
    def M(s, d):   # (s, d) → 출력 픽셀
        return (d_hi - d) * ppm, (s_hi - s) * ppm
    c0 = (tl.D1 - d_hi) * tl.PPM
    r0 = (tl.S1 - s_hi) * tl.PPM
    k = ppm / tl.PPM
    A = np.array([[k, 0, -c0 * k], [0, k, -r0 * k]], np.float32)
    base = (tl.mosaic * 0.62).astype(np.uint8)
    base[tl.hits >= 2] = (60, 220, 255)
    img = cv2.warpAffine(base, A, (w, h), flags=cv2.INTER_LINEAR, borderValue=(24, 24, 24))
    return img, M, (s_lo, s_hi, d_lo, d_hi), car


def draw_overview(tl, t, size):
    w, h = size
    ppm = min(h / (8.6 + 0.6), w / (tl.D1 - tl.D0))
    s_hi = 8.4
    d_hi = tl.c_d + w / ppm / 2
    c0 = (tl.D1 - d_hi) * tl.PPM
    r0 = (tl.S1 - s_hi) * tl.PPM
    k = ppm / tl.PPM
    A = np.array([[k, 0, -c0 * k], [0, k, -r0 * k]], np.float32)
    base = (tl.mosaic * 0.55).astype(np.uint8)
    base[tl.hits >= 2] = (60, 220, 255)
    img = cv2.warpAffine(base, A, (w, h), flags=cv2.INTER_AREA, borderValue=(24, 24, 24))

    def M(s, d):
        return (d_hi - d) * ppm, (s_hi - s) * ppm
    return img, M
