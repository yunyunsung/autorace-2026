"""미션별 제어기 (ROS 의존 없음): M7 3차선 회피 + M2 갈림길, M8 라바콘, M1 신호등, M4 주차."""
import math

import cv2
import numpy as np

from .geometry import clamp, wrap
from .lidar import cluster


# ───────────────────────────── M2 갈림길 투표 ─────────────────────────────
class ForkVoter:
    """YOLO fork_a / fork_b 검출을 시간 감쇠 투표. A=+1(왼쪽, 남), B=-1(오른쪽, 북)."""

    def __init__(self, half_life=3.0, sum_min=3.0, ratio=3.0):
        self.hl, self.sum_min, self.ratio = half_life, sum_min, ratio
        self.score = {+1: 0.0, -1: 0.0}
        self.t = None

    def _decay(self, now):
        if self.t is not None:
            k = 0.5 ** ((now - self.t) / self.hl)
            for j in self.score:
                self.score[j] *= k
        self.t = now

    def add(self, now, cls, score):
        self._decay(now)
        j = +1 if cls == "fork_a" else -1 if cls == "fork_b" else 0
        if j:
            self.score[j] += score

    def decision(self, now):
        self._decay(now)
        a, b = self.score[+1], self.score[-1]
        if a >= self.sum_min and a >= self.ratio * max(b, 1e-3):
            return +1
        if b >= self.sum_min and b >= self.ratio * max(a, 1e-3):
            return -1
        return 0

    def leaning(self):
        a, b = self.score[+1], self.score[-1]
        return 0 if a == b else (+1 if a > b else -1)


# ───────────────────────────── M7 3차선 회피 ─────────────────────────────
class Box:
    __slots__ = ("x0", "x1", "yc", "n")

    def __init__(self, x0, x1, yc):
        self.x0, self.x1, self.yc, self.n = x0, x1, yc, 1


class M7Corridor:
    """회랑 좌표(x 진행, y 왼쪽, 원점=진입선 가운데 차로 중심)에서 규칙 기반 차로 선택.

    - 장애물: LiDAR 클러스터를 회랑 박스로 누적(정차 LIMO 0.33×0.22 가정, 정적).
    - 차로변경: 목표 헤딩을 θmax 로 포화시키는 횡위치 제어기 → 곡률이 ω 한계 안.
    - 변경 허가: 옮겨갈 차로의 [x-0.35, x+D_CHANGE+0.35] 가 비어 있어야 함(대각 진입 구간 포함).
    - 교착: 후진하지 않는다(후방 장애물 위험). 정지 후 stuck 플래그 → 사람이 미션 포기 선언 판단.
    - 섬: 가운데 차로 x∈[x_hex0, x_hex1] 를 가상 장애물로 둔다.
    """

    def __init__(self, cfg):
        self.c = cfg
        self.W = cfg["W"]
        self.boxes = []
        self.lane = 0
        self.target = 0
        self.changing = False
        self.theta = math.radians(45)
        self.stuck_since = None

    # 장애물 갱신 -------------------------------------------------------
    def update_obstacles(self, pts_corr):
        for cx, cy, size, n in cluster(pts_corr, eps=0.06, min_pts=3):
            if abs(cy) > 1.5 * self.W + 0.1:
                continue                       # 트랙 밖
            x_near = cx - size / 2
            for b in self.boxes:
                if abs(b.yc - cy) < 0.15 and b.x0 - 0.2 < cx < b.x1 + 0.2:
                    b.x0 = min(b.x0, x_near)
                    b.x1 = max(b.x1, b.x0 + 0.33)
                    b.yc = (b.yc * b.n + cy) / (b.n + 1)
                    b.n += 1
                    break
            else:
                self.boxes.append(Box(x_near, x_near + 0.33, cy))

    def _obstacles(self):
        hx0, hx1 = self.c["x_hex0"], self.c["x_hex1"]
        return self.boxes + [Box(hx0, hx1, 0.0)]

    def gap(self, j, x_front):
        yj = j * self.W
        g = math.inf
        for b in self._obstacles():
            if abs(b.yc - yj) < self.W / 2 + 0.06 and b.x1 > x_front - 0.05:
                g = min(g, b.x0 - x_front)
        return g

    def lane_clear(self, j, xa, xb):
        yj = j * self.W
        for b in self._obstacles():
            if abs(b.yc - yj) < self.W / 2 + 0.06 and b.x1 > xa and b.x0 < xb:
                return False
        return True

    # 제어 ---------------------------------------------------------------
    def lateral(self, y, psi):
        c = self.c
        psi_des = clamp(c["k_lat"] * (self.target * self.W - y), -self.theta, self.theta)
        return clamp(c["k_psi"] * wrap(psi_des - psi), -c["w_max"], c["w_max"])

    def step(self, x, y, psi, desired, now):
        """x,y,psi: 회랑 좌표의 차체 포즈. desired: 원하는 차로(0 또는 갈림길 ±1). 반환 (v, w, info)"""
        c = self.c
        xf = x + c["x_bumper"]
        if self.changing:
            if abs(y - self.target * self.W) < 0.05 and abs(psi) < math.radians(5):
                self.changing = False
                self.lane = self.target
            return c["v"], self.lateral(y, psi), "changing"

        if x < c["x_trapezoid"]:
            desired = 0
        j = self.lane
        g = self.gap(j, xf)
        blocked = g < c["d_trig"]

        def can_change(n):
            return (n in (-1, 0, 1) and g >= c["d_min_change"]
                    and self.lane_clear(n, x - 0.35, x + c["d_change"] + 0.35)
                    and x + c["d_change"] < (c["x_hex0"] - 0.2 if n == 0 else math.inf))

        if blocked or j != desired:
            order = sorted({j - 1, j + 1} & {-1, 0, 1},
                           key=lambda n: (abs(n - desired), -self.gap(n, xf)))
            for n in order:
                if can_change(n) and (blocked or self.gap(n, xf) >= c["d_trig"]):
                    self.target, self.changing = n, True
                    self.theta = math.radians(45)
                    self.stuck_since = None
                    return c["v"], self.lateral(y, psi), "start_change"
        self.target = j
        w = self.lateral(y, psi)
        if blocked:
            if g > 0.15:
                return 0.08, w, "approach"
            if self.stuck_since is None:
                self.stuck_since = now
            return 0.0, 0.0, "stuck" if now - self.stuck_since > c["t_stuck"] else "wait"
        return c["v"], w, "keep"


# ───────────────────────────── M8 라바콘 ─────────────────────────────
class ConeGate:
    """콘 게이트 중점 추종 (회랑: x 진행, y 왼쪽, 원점 = M8 시작선 차로 중심).

    - 최근 3스캔 합집합에서 콘 클러스터를 뽑는다.
    - 가장 가까운 앞 콘과 Δx<0.4, 0.30<|Δy|<1.0 인 반대편 콘이 있으면 '게이트' → 두 콘의 중점.
    - 단일 콘이 경로 위면 회랑 중심 쪽으로 R_INFL 만큼 비켜 지나간다.
    - 콘이 없으면 회랑 중심(y=0).
    """

    def __init__(self, cfg):
        self.c = cfg
        self.prev_side = +1
        self.last_cone_x = -math.inf

    def target(self, cones_c, x, y):
        c = self.c
        ahead = sorted([q for q in cones_c if q[0] > x + c["x_bumper"] - 0.05 and q[0] < x + 1.3],
                       key=lambda q: q[0])
        for q in cones_c:
            self.last_cone_x = max(self.last_cone_x, q[0])
        if not ahead:
            return x + 0.6, 0.0, "free"
        q0 = ahead[0]
        for q in ahead[1:]:
            if abs(q[0] - q0[0]) < 0.4 and 0.30 < abs(q[1] - q0[1]) < 1.0:
                return (q0[0] + q[0]) / 2, (q0[1] + q[1]) / 2, "gate"
        if abs(q0[1] - y) < c["r_infl"] + 0.05:
            side = (1 if q0[1] < 0 else -1) if abs(q0[1]) > 0.05 else self.prev_side
            self.prev_side = side
            return q0[0], q0[1] + side * c["r_infl"], "pass"
        return x + 0.6, 0.0, "clear"

    @staticmethod
    def cones_from_points(pts_corr, size_max):
        out = []
        for cx, cy, size, n in cluster(pts_corr, eps=0.05, min_pts=2):
            if 0.02 <= size <= size_max and abs(cy) < 0.8:
                out.append((cx, cy))
        return out


# ───────────────────────────── M1 신호등 ─────────────────────────────
class TrafficLightJudge:
    """정지 위치에서 미리 저장한 신호등 템플릿(램프 칸 마스킹) 위치 탐색 + 점등 판정.

    GO 는 (1) 템플릿이 탐색창 안에서 찾아지고 (2) 3칸 중 정확히 하나만 켜졌고
    (3) 켜진 칸이 '녹색 칸' 위치이며 (4) 색상도 녹색일 때만. 하나라도 어긋나면 UNKNOWN.
    광고 모니터는 탐색창 밖이므로 무시된다.
    """

    LABELS = ("red", "yellow", "green")

    def __init__(self, roi):
        """roi(dict): template(png 경로), housing [x,y,w,h], lamps {red:[dx,dy,w,h],...}, win_u, win_v, tm_thr"""
        self.roi = roi
        tpl = cv2.imread(roi["template"], cv2.IMREAD_GRAYSCALE)
        if tpl is None:
            raise FileNotFoundError(roi["template"])
        self.tpl = tpl
        self.mask = np.full_like(tpl, 255)
        for lab in self.LABELS:
            dx, dy, w, h = roi["lamps"][lab]
            self.mask[dy:dy + h, dx:dx + w] = 0

    def locate(self, gray):
        x, y, w, h = self.roi["housing"]
        wu, wv = self.roi["win_u"], self.roi["win_v"]
        H, Wd = gray.shape
        x0, y0 = max(x - wu, 0), max(y - wv, 0)
        x1, y1 = min(x + w + wu, Wd), min(y + h + wv, H)
        win = gray[y0:y1, x0:x1]
        if win.shape[0] < h or win.shape[1] < w:
            return None
        res = cv2.matchTemplate(win, self.tpl, cv2.TM_CCOEFF_NORMED, mask=self.mask)
        res = np.nan_to_num(res, nan=-1.0, posinf=-1.0, neginf=-1.0)
        _, score, _, loc = cv2.minMaxLoc(res)
        if score < self.roi["tm_thr"]:
            return None
        return x0 + loc[0], y0 + loc[1]

    def state(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        pos = self.locate(gray)
        if pos is None:
            return "NO_LIGHT"
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        lit = []
        for lab in self.LABELS:
            dx, dy, w, h = self.roi["lamps"][lab]
            patch = hsv[pos[1] + dy:pos[1] + dy + h, pos[0] + dx:pos[0] + dx + w]
            if patch.size == 0:
                return "UNKNOWN"
            on = patch[..., 2] > self.roi.get("v_on", 200)
            lit.append((float(on.mean()), lab, patch[on]))
        lit.sort(key=lambda t: -t[0])
        (f0, lab0, px0), (f1, _, _) = lit[0], lit[1]
        if f0 < self.roi.get("lit_frac", 0.25) or f0 < 1.8 * f1:
            return "UNKNOWN"
        if len(px0) and not _hue_ok(px0[:, 0], lab0):
            return "UNKNOWN"
        return lab0.upper()


def _hue_ok(hues, label):
    h = float(np.median(hues))
    if label == "red":
        return h < 12 or h > 165
    if label == "yellow":
        return 12 <= h <= 40
    return 40 < h < 100           # green (LED 는 청록 쪽으로 번질 수 있음)


# ───────────────────────────── M4 T자 주차 ─────────────────────────────
class ParkingPlanner:
    """주차 회랑(x 동쪽, y 왼쪽, 원점 = M1 정지 시 앞바퀴 위치의 차로 중심).

    1열 칸 중심 x = cells_x, 칸 중심 y = -cell_dy (오른쪽, 남).
    지나가며 오른쪽 LiDAR 점을 칸별로 세어 점유를 판정하고, 기본 칸이 차 있으면 가장 가까운 빈 칸.
    """

    def __init__(self, cfg):
        self.c = cfg
        self.counts = [0] * len(cfg["cells_x"])
        self.goal = cfg["default_cell"]

    def observe(self, pts_corr):
        c = self.c
        for i, cx in enumerate(c["cells_x"]):
            m = ((np.abs(pts_corr[:, 0] - cx) < 0.18) & (pts_corr[:, 1] < -c["cell_dy"] + 0.22)
                 & (pts_corr[:, 1] > -c["cell_dy"] - 0.22)) if len(pts_corr) else np.zeros(0, bool)
            self.counts[i] += int(m.sum())

    def choose(self):
        c = self.c
        occ = [n >= c["occ_min_pts"] for n in self.counts]
        if not occ[self.goal]:
            return self.goal
        free = [i for i in range(len(occ)) if not occ[i]]
        if free:
            self.goal = min(free, key=lambda i: abs(i - c["default_cell"]))
        return self.goal
