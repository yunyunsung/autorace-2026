"""LiDAR 유틸: 스캔 → base_link 점, 클러스터, 앞범퍼 기준 근접 정지 박스."""
import math

import numpy as np


def scan_to_points(ranges, angle_min, angle_inc, lidar_x, lidar_y, lidar_yaw, r_min=0.05, r_max=3.0):
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r)) + lidar_yaw
    ok = np.isfinite(r) & (r > r_min) & (r < r_max)
    r, a = r[ok], a[ok]
    return np.stack([lidar_x + r * np.cos(a), lidar_y + r * np.sin(a)], axis=1)


def cluster(points, eps=0.06, min_pts=2):
    """각도순 점열을 인접 거리로 끊는 단순 클러스터. 반환: [(cx, cy, size, n), ...]"""
    if len(points) == 0:
        return []
    ang = np.arctan2(points[:, 1], points[:, 0])
    P = points[np.argsort(ang)]
    out, start = [], 0
    for i in range(1, len(P) + 1):
        if i == len(P) or np.hypot(*(P[i] - P[i - 1])) > eps:
            seg = P[start:i]
            if len(seg) >= min_pts:
                c = seg.mean(axis=0)
                size = float(np.max(np.hypot(seg[:, 0] - c[0], seg[:, 1] - c[1]))) * 2
                out.append((float(c[0]), float(c[1]), size, len(seg)))
            start = i
    return out


def box_hit(points, x0, x1, y_half, min_pts=2):
    if len(points) == 0:
        return False
    m = (points[:, 0] >= x0) & (points[:, 0] <= x1) & (np.abs(points[:, 1]) <= y_half)
    return int(m.sum()) >= min_pts


class SafetyBox:
    """앞범퍼 기준 근접 정지. 프로필별 (앞 거리, 반폭)."""

    PROFILES = {
        "normal": (0.12, 0.13),
        "m7": (0.10, 0.13),
        "m8": (0.06, 0.12),
        "m4": (0.08, 0.12),
        "off": None,
    }

    def __init__(self, x_bumper, cone_extra=0.0):
        self.x_bumper = x_bumper
        self.cone_extra = cone_extra    # 콘 바닥 반경 − 스캔 높이 단면 반경

    def check(self, points, profile):
        p = self.PROFILES.get(profile)
        if p is None:
            return True
        ahead, half = p
        if profile == "m8":
            ahead += self.cone_extra
            half += self.cone_extra
        return not box_hit(points, self.x_bumper, self.x_bumper + ahead, half)


def side_distance(points, x_lo, x_hi, side):
    """옆 물체까지의 최소 거리 (side=+1 왼쪽, -1 오른쪽). 없으면 None (M4 센터링)"""
    if len(points) == 0:
        return None
    m = (points[:, 0] > x_lo) & (points[:, 0] < x_hi) & (side * points[:, 1] > 0.05)
    if not m.any():
        return None
    return float(np.min(np.abs(points[m, 1])))


def deg(a):
    return a * 180.0 / math.pi
