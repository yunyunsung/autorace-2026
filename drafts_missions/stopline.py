"""흰 가로선(정지선·미션 시작선) 검출과 ±5cm 정밀 정지 (M3·M1, M4 정렬에도 재사용).

세그 모델은 흰 횡단보도/정지선을 잘 못 잡으므로 원본 컬러 영상에서 고전 처리로 찾는다.
- 흰색 = HSV V 상위(적응 임계) & S 낮음 → BEV(x 0.10~1.70m, 먼 쪽 선까지 보이도록)
- 차로 중심 ±0.22m 폭의 60% 이상을 가로지르는 2~8cm 두께 띠 = 가로선
- 횡단보도 쌍: 두 가로선 간격 0.48~0.62m + 그 사이 세로 막대 ≥2 → 앞선이 정지선임을 확정
"""
import math

import cv2
import numpy as np

from .geometry import runs_1d


class HLine:
    __slots__ = ("x_near", "thick")

    def __init__(self, x_near, thick):
        self.x_near, self.thick = x_near, thick


def detect_hlines(bgr, bev, lane_y=None, v_min=170, s_max=60):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h = hsv.shape[0]
    road = hsv[h // 2:, :, 2]
    v_thr = max(v_min, float(np.percentile(road, 92)))
    white = ((hsv[..., 2] >= v_thr) & (hsv[..., 1] <= s_max)).astype(np.uint8)
    wb = bev.warp(white) > 0

    hit = np.zeros(bev.rows, dtype=bool)
    for r in range(bev.rows):
        x = bev.x_of(r)
        yc = lane_y(x) if lane_y else 0.0
        c0, c1 = bev.col_of(yc + 0.22), bev.col_of(yc - 0.22)
        seg = wb[r, c0:c1 + 1]
        if seg.size == 0:
            continue
        longest = max((e - s for s, e in runs_1d(seg)), default=0)
        hit[r] = longest >= 0.6 * seg.size

    lines = []
    for s, e in runs_1d(hit):                      # 행 s..e-1 (s 가 먼 쪽)
        thick = (e - s) * bev.res
        if 0.015 <= thick <= 0.08:
            lines.append(HLine(bev.x_of(e - 1) - bev.res / 2, thick))
    lines.sort(key=lambda l: l.x_near)

    pair = False
    if len(lines) >= 2:
        gap = lines[1].x_near - lines[0].x_near
        if 0.48 <= gap <= 0.62:
            ra = bev.row_of(lines[0].x_near + lines[0].thick + 0.03)
            rb = bev.row_of(lines[1].x_near - 0.03)
            if ra > rb:
                yc = lane_y(lines[0].x_near) if lane_y else 0.0
                band = wb[rb:ra, bev.col_of(yc + 0.25):bev.col_of(yc - 0.25) + 1]
                cols_white = band.mean(axis=0) > 0.6 if band.size else np.zeros(0, bool)
                bars = [r for r in runs_1d(cols_white) if (r[1] - r[0]) * bev.res >= 0.02]
                pair = len(bars) >= 2
    return lines[:3], pair


class StopLineController:
    """지도 예측 + 흰선 측정 융합 정지.

    s 는 '앞바퀴가 지나간 경로 거리'. 목표 s_line 은 정지선 근단.
    가까운 측정일수록 BEV 오차가 작으므로 1/d² 가중. 가감속 중 프레임은 버림(피치 변화).
    """

    def __init__(self, cfg):
        self.c = cfg
        self.active = False

    def enter(self, s_map_line, zone_v):
        self.s_line = s_map_line
        self.zone_v = zone_v
        self.w_sum = 0.0
        self.locked = False
        self.by_pair = False
        self.t_zero = None
        self.active = True

    def gate(self, sigma_s):
        if self.by_pair or self.w_sum > 0:
            return 0.15
        return min(max(3 * sigma_s, 0.15), 0.80)

    def on_lines(self, lines, pair, s_now, sigma_s, accel_now):
        """lines: 이미지 시점 기준이므로 s_now 는 이미지 시점의 s 를 넘길 것."""
        c = self.c
        if not self.active or self.locked or not lines or accel_now:
            return
        ln = lines[0]
        d = ln.x_near - c["x_fw"]                  # 앞바퀴 → 선 근단
        if d > c["d_max_meas"] or ln.x_near < c["x_min_visible"] + 0.03:
            return
        s_meas = s_now + d
        innov = s_meas - self.s_line
        if pair and abs(innov) <= 0.80 and not self.by_pair:
            self.s_line, self.w_sum, self.by_pair = s_meas, 1.0 / max(d, 0.2) ** 2, True
            return
        if not self.by_pair and innov > max(0.30, 2 * sigma_s):
            return                                  # 지도보다 훨씬 먼 단일선 = 횡단보도 반대편 선 의심
        if abs(innov) > self.gate(sigma_s):
            return
        w = 1.0 / max(d, 0.2) ** 2
        self.s_line = (self.s_line * self.w_sum + s_meas * w) / (self.w_sum + w) if self.w_sum else s_meas
        self.w_sum += w
        if d < 0.35 and self.w_sum >= 12:
            self.locked = True

    def step(self, s_now, v_meas, now):
        """반환 (v_cmd, stopped)"""
        c = self.c
        d = (self.s_line - c["stop_bias"]) - s_now
        if d <= c["d_done"]:
            v = 0.0
        elif d > 0.70:
            v = self.zone_v
        else:
            v = min(c["v_approach"], math.sqrt(2 * c["a_brake"] * max(d - 0.02, 0.0)) + c["v_creep"])
            if d < 0.04:
                v = c["v_creep"]
        if v == 0.0:
            if self.t_zero is None:
                self.t_zero = now
        else:
            self.t_zero = None
        stopped = self.t_zero is not None and (
            (abs(v_meas) < 0.01 and now - self.t_zero > 0.3) or now - self.t_zero > 0.6)
        return v, stopped
