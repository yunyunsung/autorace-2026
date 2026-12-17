"""트랙 위 위치 추정: 경로거리 s, 불확실도 σ_s, 구간 번호 k, 코너 진행각 φ.

- s: odom 경로길이 누적(전진 +, 후진 −, 제자리 회전 중 미적분). 흰 가로선을 볼 때마다 지도값으로 재정렬.
- 구간 k: 0 상단 바깥(동쪽) → 1 우측(남) → 2 하단(서) → 3 좌측(북) → 4 상단 안쪽(동).
  기준 헤딩 ψ_seg(k) = ψ_top − k·π/2  (ψ_top = 출발 직선에서 잰 차로 방향)
- 코너 판정: s 가 코너 창 안이면서 (헤딩이 10° 이상 돌았거나 차선이 오른쪽으로 휨) — s 단독 금지.
"""
import math
from collections import deque

from .geometry import wrap


class Localizer:
    def __init__(self, cfg):
        self.c = cfg
        self.s = 0.0
        self.s_last_anchor = 0.0
        self.prev = None
        self.k = 0
        self.psi_top = None
        self._psi_samples = []
        self.corner_active = False
        self.corner_k = -1
        self.phi = 0.0
        self.hist = deque(maxlen=60)      # (t, s) — 이미지 시점 s 조회

    # ── 갱신 ──
    def update(self, t, pose, v):
        if self.prev is not None:
            ds = math.hypot(pose.x - self.prev.x, pose.y - self.prev.y)
            if ds > 1e-4:
                self.s += ds if v >= -0.005 else -ds
        self.prev = pose.copy()
        self.yaw = pose.yaw
        self.hist.append((t, self.s))

    def s_at(self, t):
        best = None
        for ti, si in self.hist:
            if best is None or abs(ti - t) < abs(best[0] - t):
                best = (ti, si)
        return best[1] if best else self.s

    @property
    def sigma(self):
        return self.c["sigma0"] + self.c["sigma_k"] * max(self.s - self.s_last_anchor, 0.0)

    def anchor(self, s_true):
        self.s = s_true
        self.s_last_anchor = s_true

    def resync(self, s_true, k, sigma_reset=True):
        """M7/M2·M8 종료 시 회랑 진행축으로 s 재정렬, k 확정."""
        self.s = s_true
        if sigma_reset:
            self.s_last_anchor = s_true
        self.k = k
        self.corner_active = False

    # ── 헤딩 기준 ──
    def add_psi_top_sample(self, yaw, lane_heading):
        self._psi_samples.append(wrap(yaw + lane_heading))
        if len(self._psi_samples) >= 5:
            sx = sum(math.cos(a) for a in self._psi_samples)
            sy = sum(math.sin(a) for a in self._psi_samples)
            self.psi_top = math.atan2(sy, sx)

    def set_psi_top_if_missing(self, yaw):
        if self.psi_top is None:
            self.psi_top = yaw

    def psi_seg(self, k=None):
        k = self.k if k is None else k
        return wrap((self.psi_top or 0.0) - k * math.pi / 2)

    # ── 코너 ──
    def in_window(self, k):
        wins = self.c["corner_windows"]
        if k >= len(wins):
            return False
        a, b = wins[k]
        m = 2 * self.sigma
        return a - m <= self.s <= b + m

    def update_corner(self, ll_curvature, allowed):
        """allowed: 차로추종 상태에서만 True (M7/M8 등에서는 동결)."""
        rel = -wrap(self.yaw - self.psi_seg())        # 시계방향 회전량 (현재 구간 기준)
        if not self.corner_active:
            self.phi = 0.0
            if allowed and self.in_window(self.k) and (
                    rel >= math.radians(10) or ll_curvature <= self.c["corner_kappa"]):
                self.corner_active, self.corner_k = True, self.k
        else:
            if self.k == self.corner_k and rel > math.pi / 4:
                self.k += 1
                rel = -wrap(self.yaw - self.psi_seg())
            self.phi = rel if self.k == self.corner_k else math.pi / 2 + rel
            if self.k > self.corner_k and abs(rel) < math.radians(8):
                self.corner_active = False
                self.phi = 0.0
        return self.corner_active
