"""좌표·BEV·포즈 유틸. ROS 의존 없음.

좌표 규약 (모든 모듈 공통)
- base_link: x 전방, y 왼쪽, yaw CCW +. 원점 = 뒷바퀴 축 중앙 (Ackermann 회전 기준점).
- world: /odom 프레임.
- 제어기 출력 ω + = 좌회전(CCW). 트랙은 시계방향이라 코너는 모두 우회전(ω<0).
"""
import math
from collections import deque

import cv2
import numpy as np


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class Pose2D:
    __slots__ = ("x", "y", "yaw")

    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw

    def to_world(self, px, py):
        """base(px,py) → world"""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * px - s * py, self.y + s * px + c * py

    def to_base(self, wx, wy):
        """world(wx,wy) → base"""
        dx, dy = wx - self.x, wy - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def pts_to_world(self, pts):
        if len(pts) == 0:
            return np.zeros((0, 2))
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        R = np.array([[c, -s], [s, c]])
        return pts @ R.T + np.array([self.x, self.y])

    def pts_to_base(self, pts):
        if len(pts) == 0:
            return np.zeros((0, 2))
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        R = np.array([[c, s], [-s, c]])
        return (pts - np.array([self.x, self.y])) @ R.T

    def copy(self):
        return Pose2D(self.x, self.y, self.yaw)


class OdomBuffer:
    """이미지 stamp 시점의 포즈를 꺼내기 위한 1초 링버퍼 (지연 보상)."""

    def __init__(self, horizon=1.5):
        self.buf = deque()
        self.horizon = horizon

    def push(self, t, pose, v):
        self.buf.append((t, pose.copy(), v))
        while self.buf and t - self.buf[0][0] > self.horizon:
            self.buf.popleft()

    def latest(self):
        return self.buf[-1] if self.buf else None

    def at(self, t):
        """t 시점 포즈 (선형 보간). 버퍼 밖이면 가장 가까운 값."""
        if not self.buf:
            return None
        if t <= self.buf[0][0]:
            return self.buf[0][1]
        if t >= self.buf[-1][0]:
            return self.buf[-1][1]
        prev = self.buf[0]
        for cur in self.buf:
            if cur[0] >= t:
                t0, p0, _ = prev
                t1, p1, _ = cur
                a = (t - t0) / max(t1 - t0, 1e-6)
                return Pose2D(p0.x + a * (p1.x - p0.x), p0.y + a * (p1.y - p0.y),
                              p0.yaw + a * wrap(p1.yaw - p0.yaw))
            prev = cur
        return self.buf[-1][1]


class BEV:
    """이미지 → 바닥(base_link) 호모그래피를 이용한 조감도 격자.

    H: 이미지 픽셀(u,v,1) → 바닥(x,y,1) [m]. tools/calib_bev.py 로 구한다.
    격자: row 0 = x_max(먼 쪽), col 0 = +y_half(왼쪽). res [m/px].
    """

    def __init__(self, H, x_min, x_max, y_half, res):
        self.H = np.asarray(H, dtype=np.float64).reshape(3, 3)
        self.x_min, self.x_max, self.y_half, self.res = x_min, x_max, y_half, res
        self.rows = int(round((x_max - x_min) / res))
        self.cols = int(round(2 * y_half / res))
        S = np.array([[0.0, -1.0 / res, y_half / res],
                      [-1.0 / res, 0.0, x_max / res],
                      [0.0, 0.0, 1.0]])
        self.M = S @ self.H

    def warp(self, img):
        return cv2.warpPerspective(img, self.M, (self.cols, self.rows), flags=cv2.INTER_NEAREST)

    def row_of(self, x):
        return int(clamp((self.x_max - x) / self.res, 0, self.rows - 1))

    def x_of(self, row):
        return self.x_max - (row + 0.5) * self.res

    def col_of(self, y):
        return int(clamp((self.y_half - y) / self.res, 0, self.cols - 1))

    def y_of(self, col):
        return self.y_half - (col + 0.5) * self.res


def pinhole_ground_homography(fx, fy, cx, cy, cam_x, cam_y, cam_h, pitch):
    """카메라 내부 파라미터 + 장착 위치·높이·피치(아래로 +, rad) → 이미지 픽셀→바닥(base_link) 호모그래피.

    바닥점 d = (X−cam_x, Y−cam_y, −cam_h) 를 카메라 광학 좌표(x 오른쪽, y 아래, z 전방)로:
      xc = −(Y−cam_y),  yc = −sinθ·(X−cam_x) + h·cosθ,  zc = cosθ·(X−cam_x) + h·sinθ
    """
    s, c = math.sin(pitch), math.cos(pitch)
    A = np.array([[0.0, -1.0, cam_y],
                  [-s, 0.0, s * cam_x + cam_h * c],
                  [c, 0.0, -c * cam_x + cam_h * s]])
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
    G = K @ A                      # 바닥(X,Y,1) → 픽셀
    return np.linalg.inv(G)        # 픽셀 → 바닥


def mask_intrinsics(K_info, mask_w, mask_h):
    """camera_info 내부 파라미터를 마스크 해상도로 변환.

    가로는 영상 전체를 쓰고 비율을 유지한 채 축소했다고 본다. 세로가 남으면 위아래 크롭,
    모자라면 위아래 패딩(레터박스) — 예: 640x480 → 640x360 가운데 크롭이면 cy 가 60 줄어든다.
    """
    fx, fy, cx, cy, cw, ch = K_info
    s = mask_w / cw
    return fx * s, fy * s, cx * s, cy * s - (ch * s - mask_h) / 2.0


def ackermann_steer(v, w, wheelbase, steer_max):
    """(v, ω) → 중심 조향각 [rad], 왼쪽 +. 정지 중에는 곡률이 정의되지 않으므로 0."""
    if v < 1e-3:
        return 0.0
    return clamp(math.atan(wheelbase * w / v), -steer_max, steer_max)


def runs_1d(b):
    """bool 1D 배열의 True 구간 [(start, end_exclusive), ...]"""
    if b.size == 0:
        return []
    d = np.diff(np.concatenate(([0], b.astype(np.int8), [0])))
    starts = np.where(d == 1)[0]
    ends = np.where(d == -1)[0]
    return list(zip(starts.tolist(), ends.tolist()))


def corridor_frame(origin_pose, psi_ref):
    """미션 회랑 좌표: 원점 origin_pose(x,y), x축 = psi_ref 방향, y = 왼쪽."""
    ox, oy = origin_pose.x, origin_pose.y
    c, s = math.cos(psi_ref), math.sin(psi_ref)

    def to_c(wx, wy):
        dx, dy = wx - ox, wy - oy
        return c * dx + s * dy, -s * dx + c * dy

    def to_w(cx, cy):
        return ox + c * cx - s * cy, oy + s * cx + c * cy

    return to_c, to_w
