"""대회 트랙 도면(PNG)으로 차선 추종 폐루프 시뮬.

  python3 tests/t_track.py <2026Track.png> [--pitch 5 --height 0.18 --v_max 0.35 --lookahead 0.53 --confusers]

- 도면 PNG(10m×6m)에서 노란 차선(+3차선 흰 점선)을 ll, 차선 사이 통로를 da 로 쓴다.
- 매 프레임 차 포즈에서 카메라가 볼 마스크를 지도에서 직접 샘플링해 만든다(기본 yolop 측정값 21.8fps, 지연 100ms).
- 차 모델: Ackermann 자전거 모델. pose 는 뒷바퀴 축, 조향은 1차 지연·각도 한계가 있다.
- 판정: 규정 II-나대로 한쪽 측면 앞·뒤 바퀴가 모두 선을 넘으면 차로 이탈. 선에 닿은 횟수도 따로 센다.
- --confusers: 흰 노면 표시(횡단보도·글자·마름모·정지선)도 ll 로 칠해 오인식 내성 시험.
- --noise 0~4: 실제 세그 실패를 흉내 낸 마스크 손상(ll 끊김, da 구멍·새기, 가짜 ll, 프레임 누락).
구간 1: 출발 → 우상단 코너 → 지그재그 → 횡단보도 → 우하단 코너 → 3차선(섬 앞)
구간 2: 좌측(합류 후) → 좌상단 코너 → 안쪽 상단 차로 → 주차장 앞
구간 3: 3차선 가운데 차로 → 섬(갈림길, 미션 없이 기본 B 쪽) → 합류
(섬의 A/B 선택·라바콘·정지는 미션 로직 담당이라 제외)
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "autorace_control"))
from autorace_control.follower import LaneFollower  # noqa: E402
from autorace_control.geometry import BEV, Pose2D, ackermann_steer, mask_intrinsics, pinhole_ground_homography  # noqa: E402
from autorace_control.lane import SRC_NAMES, LaneEstimator  # noqa: E402
from autorace_control.params import ACK, BEV_CFG, DEFAULTS, ctl_params, lane_params  # noqa: E402

PX0 = 8                      # 도면 테두리 픽셀
S = 10.0 / 1269.0            # m/px


def w2p(x, y):
    return x / S + PX0, -y / S + PX0      # world(x 동, y 북) → 픽셀(u, v)


def p2w(u, v):
    return (u - PX0) * S, -(v - PX0) * S


def load_track(path, confusers):
    im = cv2.imread(path)
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    yellow = (hsv[..., 0] >= 8) & (hsv[..., 0] <= 35) & (hsv[..., 1] > 90) & (hsv[..., 2] > 120)
    white = (hsv[..., 1] < 70) & (hsv[..., 2] > 170)
    inside = np.zeros(yellow.shape, bool)
    inside[PX0 + 2:-PX0 - 2, PX0 + 2:-PX0 - 2] = True
    yellow &= inside
    white &= inside
    # 3차선 흰 점선 (하단, 섬 오른쪽)
    dashed = np.zeros_like(white)
    dashed[600:700, 545:1075] = white[600:700, 545:1075]
    ll = yellow | dashed | (white if confusers else False)
    ll = cv2.dilate(ll.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0       # 모델 ll 두께 ~4cm
    # da: 노란 선으로 막힌 통로 중 출발점이 속한 영역
    walls = yellow.copy()
    walls[26:98, 33:38] = True          # 출발 차로 왼쪽 끝은 도면에서 열려 있음 → 막아서 da 가 차로 밖으로 새지 않게
    free = (~cv2.dilate(walls.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)) & inside
    n, lab = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)
    u0, v0 = w2p(1.0, -0.42)
    da = lab == lab[int(v0), int(u0)]
    ydist = cv2.distanceTransform((~yellow).astype(np.uint8), cv2.DIST_L2, 5) * S   # 노란 선까지 거리 [m]
    return im, da, ll, ydist, da.copy()      # 마지막 = 전체 통로 (규정 이탈 판정용)


class Camera:
    def __init__(self, K, pitch, h, cam_x=DEFAULTS["cam_x"], mask=(640, 360)):
        fx, fy, cx, cy = mask_intrinsics(K, *mask)
        self.H = pinhole_ground_homography(fx, fy, cx, cy, cam_x, 0.0, h, math.radians(pitch))
        W_, H_ = mask
        uu, vv = np.meshgrid(np.arange(W_), np.arange(H_))
        q = self.H @ np.stack([uu.ravel(), vv.ravel(), np.ones(uu.size)])
        ok = q[2] > 1e-9
        X = np.where(ok, q[0] / np.where(ok, q[2], 1), np.nan)
        Y = np.where(ok, q[1] / np.where(ok, q[2], 1), np.nan)
        # 지평선 위(바닥 아님)·너무 먼 곳 제외
        v_h = cy - fy * math.tan(math.radians(pitch))
        valid = (vv.ravel() > v_h + 2) & (X > 0) & (X < 3.0)
        self.idx = np.nonzero(valid)[0]
        self.X, self.Y = X[valid], Y[valid]
        self.shape = (H_, W_)

    def render(self, pose, da_map, ll_map):
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        wx = pose.x + c * self.X - s * self.Y
        wy = pose.y + s * self.X + c * self.Y
        u = np.round(wx / S + PX0).astype(int)
        v = np.round(-wy / S + PX0).astype(int)
        inb = (u >= 0) & (u < da_map.shape[1]) & (v >= 0) & (v < da_map.shape[0])
        da = np.zeros(self.shape[0] * self.shape[1], bool)
        ll = np.zeros_like(da)
        ii = self.idx[inb]
        da[ii] = da_map[v[inb], u[inb]]
        ll[ii] = ll_map[v[inb], u[inb]]
        return da.reshape(self.shape), ll.reshape(self.shape)


STEER_TAU = 0.15             # 조향 1차 지연 [s]. bag 의 명령→각속도 지연 0.18s 에서 추정 (전송 지연 포함)


def wheels(pose):
    pts = [(ACK["wheelbase"], 0.10), (ACK["wheelbase"], -0.10), (0.0, 0.10), (0.0, -0.10)]
    return [pose.to_world(x, y) for x, y in pts]


class Corruptor:
    """실제 세그 출력의 실패를 흉내 낸 마스크 손상 (level 0 = 없음).
    bag 에서 본 유형: ll 끊김, da 구멍, da 가 옆 매트로 샘, 노면 글자 같은 가짜 ll, 프레임 누락.
    실제 오류는 몇 프레임 이어지므로 손상 모양을 hold 프레임 동안 유지한다."""

    TYPES = ("ll_erase", "da_hole", "da_leak", "ll_fake", "drop")

    def __init__(self, level, seed, hold=3, types=None):
        self.types = set(types) if types else set(self.TYPES)
        self.L = level
        self.rng = np.random.default_rng(seed)
        self.hold = hold
        self.n = 0
        self.ops = []

    def _new_ops(self, da):
        r, L, ops = self.rng, self.L, []
        H, W = da.shape
        for _ in range(2 * L):                                   # ll 끊김: 가로 띠 영역 지우기
            ops.append(("ll_erase", int(r.integers(0, W)), int(r.integers(H // 3, H)),
                        int(r.integers(60, 200)), int(r.integers(20, 70))))
        for _ in range(L):                                       # da 구멍
            ops.append(("da_hole", int(r.integers(0, W)), int(r.integers(H // 2, H)),
                        int(r.integers(20, 70)), int(r.integers(10, 40))))
        ys, xs = np.nonzero(da)
        for _ in range(L):                                       # da 새기: da 경계 근처에 덩어리 붙이기
            if len(xs):
                i = int(r.integers(0, len(xs)))
                ops.append(("da_leak", int(xs[i]) + int(r.integers(-60, 61)), int(ys[i]),
                            int(r.integers(30, 120)), int(r.integers(10, 45))))
        for _ in range(L):                                       # 가짜 ll (노면 글자·얼룩)
            if len(xs):
                i = int(r.integers(0, len(xs)))
                ops.append(("ll_fake", int(xs[i]), int(ys[i]), int(r.integers(15, 60)), float(r.uniform(0, np.pi))))
        return ops

    def apply(self, da, ll):
        """반환 (da, ll) 또는 None(프레임 누락)"""
        if self.L == 0:
            return da, ll
        if self.rng.random() < 0.04 * self.L and "drop" in self.types:
            return None
        if self.n % self.hold == 0:
            self.ops = [o for o in self._new_ops(da) if o[0] in self.types]
        self.n += 1
        da = da.astype(np.uint8).copy()
        ll = ll.astype(np.uint8).copy()
        for op in self.ops:
            if op[0] == "ll_erase":
                _, x, y, w, h = op
                ll[max(y - h // 2, 0):y + h // 2, max(x - w // 2, 0):x + w // 2] = 0
            elif op[0] == "da_hole":
                cv2.ellipse(da, (op[1], op[2]), (op[3], op[4]), 0, 0, 360, 0, -1)
            elif op[0] == "da_leak":
                cv2.ellipse(da, (op[1], op[2]), (op[3], op[4]), 0, 0, 360, 1, -1)
            elif op[0] == "ll_fake":
                _, x, y, ln, th = op
                cv2.line(ll, (x, y), (int(x + ln * np.cos(th)), int(y + ln * np.sin(th))), 1, 6)
        return da > 0, ll > 0


def run(segment, start, end_fn, cam, maps, P, bev, t_max=60.0, fps=21.8, lat=0.10, corrupt=None):
    im, da_map, ll_map, ydist = maps[:4]
    est = LaneEstimator(lane_params(P), bev)
    fol = LaneFollower(ctl_params(P))
    pose = Pose2D(*start)
    delta = 0.0
    t, dt, frame_t = 0.0, 0.05, -1.0
    queue, ln, traj = [], None, []
    min_clear, departures, inside_line, touches, in_dep = 1e9, 0, False, 0, False
    corridor = maps[4]
    dep_pts, touch_pts = [], []
    srcs, modes = {}, {}
    n_move, n_sat = 0, 0
    while t < t_max:
        if t - frame_t >= 1 / fps - 1e-9:
            frame_t = t
            d, l = cam.render(pose, da_map, ll_map)
            dl = corrupt.apply(d, l) if corrupt else (d, l)
            if dl is not None:
                queue.append((t + lat, pose.copy(), dl[0], dl[1]))
        while queue and queue[0][0] <= t + 1e-9:
            _, pimg, d, l = queue.pop(0)
            ln = est.extract(d, l, pimg)
            fol.update_lane(ln, t)
            srcs[SRC_NAMES[ln.source]] = srcs.get(SRC_NAMES[ln.source], 0) + 1
            if getattr(ln, "corner_open", False):
                srcs["코너창"] = srcs.get("코너창", 0) + 1
        (v, w), _ = fol.step(t, pose, ln, fps, dt)
        modes[fol.mode] = modes.get(fol.mode, 0) + 1
        cmd_delta = ackermann_steer(v, w, ACK["wheelbase"], ACK["steer_max"])
        if v > 0.02:
            n_move += 1
            n_sat += abs(cmd_delta) >= ACK["steer_max"] - 1e-3
        delta += (cmd_delta - delta) * min(dt / STEER_TAU, 1.0)
        w_real = v * math.tan(delta) / ACK["wheelbase"]
        pose = Pose2D(pose.x + v * math.cos(pose.yaw) * dt, pose.y + v * math.sin(pose.yaw) * dt, pose.yaw + w_real * dt)
        cl = 1e9
        outside = []
        for wx, wy in wheels(pose):
            u, vv = w2p(wx, wy)
            iu, iv = int(round(u)), int(round(vv))
            if 0 <= iv < ydist.shape[0] and 0 <= iu < ydist.shape[1]:
                cl = min(cl, ydist[iv, iu])
                # 바퀴가 선을 넘음 = 통로 밖이고 선 위도 아님
                outside.append((not corridor[iv, iu]) and ydist[iv, iu] > 0.01)
            else:
                outside.append(True)
        min_clear = min(min_clear, cl)
        on_line = cl < 0.01
        if on_line and not inside_line:
            touches += 1
            touch_pts.append((pose.x, pose.y, fol.mode))
        inside_line = on_line
        # 규정 II-나: 한쪽 측면의 앞·뒤 바퀴가 모두 선을 넘으면 차로 이탈 (wheels 순서: 앞왼, 앞오, 뒤왼, 뒤오)
        dep = (outside[0] and outside[2]) or (outside[1] and outside[3])
        if dep and not in_dep:
            departures += 1
            dep_pts.append((pose.x, pose.y, fol.mode))
        in_dep = dep
        traj.append((pose.x, pose.y, v, fol.mode))
        t += dt
        if end_fn(pose):
            break
    done = end_fn(pose)
    dist = sum(math.hypot(traj[i + 1][0] - traj[i][0], traj[i + 1][1] - traj[i][1]) for i in range(len(traj) - 1))
    print(f"[{segment}] {'완료' if done else '미완료'} {t:.1f}s, 주행 {dist:.2f}m, 평균속도 {dist / max(t, 1e-6):.2f}m/s, "
          f"바퀴-노란선 최소거리 {min_clear * 100:.1f}cm, 선에 닿음 {touches}회, 규정상 차로 이탈 {departures}회, "
          f"조향 한계 {100 * n_sat / max(n_move, 1):.0f}%")
    print(f"     모드 {modes}  출처 {srcs}")
    if touch_pts:
        print("     접촉 위치(px):", ", ".join(f"({w2p(x, y)[0]:.0f},{w2p(x, y)[1]:.0f}){m}" for x, y, m in touch_pts))
    if dep_pts:
        print("     이탈 위치(px):", ", ".join(f"({w2p(x, y)[0]:.0f},{w2p(x, y)[1]:.0f}){m}" for x, y, m in dep_pts))
    return traj, done, departures, min_clear


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("png")
    ap.add_argument("--pitch", type=float, default=5.0)
    ap.add_argument("--pitch_err", type=float, default=0.0, help="노드 설정 피치 = 실제 + 오차 (보정 오차 시험)")
    ap.add_argument("--height", type=float, default=0.18)
    ap.add_argument("--cam_x", type=float, default=DEFAULTS["cam_x"])
    ap.add_argument("--v_max", type=float, default=DEFAULTS["v_max"])
    ap.add_argument("--lookahead", type=float, default=DEFAULTS["lookahead"])
    ap.add_argument("--lane_width", type=float, default=0.50)
    ap.add_argument("--confusers", action="store_true")
    ap.add_argument("--out", default="track_sim.png")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--noise", type=int, default=0, help="마스크 손상 단계 0~4")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--noise_types", default="", help="쉼표로 손상 종류 제한: ll_erase,da_hole,da_leak,ll_fake,drop")
    a = ap.parse_args()

    maps = load_track(a.png, a.confusers)
    K = (902.07, 902.07, 648.33, 317.78, 1280, 720)     # lane_cam 실측 camera_info (Dabai DC1 1280x720)
    cam = Camera(K, a.pitch, a.height, a.cam_x)
    P = dict(DEFAULTS, cam_pitch_deg=a.pitch + a.pitch_err, cam_height=a.height, cam_x=a.cam_x, v_max=a.v_max, lookahead=a.lookahead,
             lane_width=a.lane_width)
    cam_node = Camera(K, a.pitch + a.pitch_err, a.height, a.cam_x) if a.pitch_err else cam   # 노드가 믿는 카메라
    bev = BEV(cam_node.H, BEV_CFG["x_min"], BEV_CFG["x_max"], BEV_CFG["y_half"], BEV_CFG["res"])

    def lane_center(u, v_top, v_bot):
        return p2w(u, (v_top + v_bot) / 2)[1]

    # 구간 1: 체커기(u≈135) 상단 바깥 차로, 동쪽 → 3차선 섬 앞(u<590, 하단)에서 종료
    #   da 는 지금 차로만: 안쪽 상단 차로(출발 차로 아래)는 구간 1 에서 내 차로가 아님
    y1 = lane_center(0, 28, 95)
    da1 = maps[1].copy()
    da1[100:200, :1110] = False
    maps1 = (maps[0], da1, maps[2], maps[3], maps[4])
    seg1 = run("구간1 출발→3차선", (p2w(150, 0)[0], y1, 0.0),
               lambda p: w2p(p.x, p.y)[0] < 600 and w2p(p.x, p.y)[1] > 560, cam, maps1, P, bev, t_max=90,
               corrupt=Corruptor(a.noise, a.seed, types=a.noise_types.split(",") if a.noise_types else None))
    # 구간 2: 좌측 차로(u 68~132) 합류 후 지점에서 북쪽 → 안쪽 상단 차로 → 주차장 앞(u>760)
    x2 = p2w((68 + 132) / 2, 0)[0]
    # 실제 모델의 da 는 '지금 달리는 차로'만 칠한다 → 구간 2 에서는 바로 위 출발 차로를 da 에서 뺀다
    da2 = maps[1].copy()
    da2[:100, :1110] = False
    maps2 = (maps[0], da2, maps[2], maps[3], maps[4])
    seg2 = run("구간2 좌측→안쪽 상단", (x2, p2w(0, 520)[1], math.pi / 2),
               lambda p: w2p(p.x, p.y)[0] > 760 and w2p(p.x, p.y)[1] < 200, cam, maps2, P, bev, t_max=60,
               corrupt=Corruptor(a.noise, a.seed + 1000, types=a.noise_types.split(",") if a.noise_types else None))

    # 구간 3: 3차선 가운데 차로(점선 v615~683 사이)에서 서쪽 → 섬(갈림길) → 합류 뒤(u<200)
    #   중앙 차로는 섬에 막힌다. 섬 끝을 보고 fork_side 차로(기본 B=오른쪽, 북)로 비켜 가야 한다
    #   실차 모델은 섬 안쪽 매트도 da 로 칠했다(bag speed0.35_1105_143234: 섬 테두리를 ll_both 로 잡음) → 섬 안쪽도 da
    im_, _, _, _, _ = maps
    hsv = cv2.cvtColor(im_, cv2.COLOR_BGR2HSV)
    yel = (hsv[..., 0] >= 8) & (hsv[..., 0] <= 35) & (hsv[..., 1] > 90) & (hsv[..., 2] > 120)
    n_, lab_ = cv2.connectedComponents((~cv2.dilate(yel.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)).astype(np.uint8), connectivity=4)
    da3 = maps[1] | (lab_ == lab_[649, 440])
    maps3 = (maps[0], da3, maps[2], maps[3], maps[4])
    seg3 = run("구간3 3차선→섬→합류", (p2w(1050, 0)[0], p2w(0, 649)[1], math.pi),
               lambda p: w2p(p.x, p.y)[0] < 200, cam, maps3, P, bev, t_max=40,
               corrupt=Corruptor(a.noise, a.seed + 2000, types=a.noise_types.split(",") if a.noise_types else None))

    im = maps[0].copy()
    col = {"track": (0, 255, 0), "weak": (0, 200, 255), "hold": (0, 0, 255), "lost": (255, 0, 255), "wait": (255, 255, 255),
           "corner": (255, 255, 255), "exit": (255, 255, 0)}
    for traj, _, _, _ in (seg1, seg2, seg3):
        for x, y, v, m in traj:
            u, vv = w2p(x, y)
            cv2.circle(im, (int(u), int(vv)), 1, col.get(m, (255, 255, 255)), -1)
    cv2.imwrite(a.out, im)
    if not a.quiet:
        print("경로 그림:", os.path.abspath(a.out), "(초록 track, 주황 weak, 빨강 hold, 보라 lost)")


if __name__ == "__main__":
    main()
