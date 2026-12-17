"""한 바퀴 인지 → 판단 → 제어 영상 (bag 하나).
평상시(미션 0)는 참고 영상과 같은 3패널, 미션 구간은 미션 전용 3패널, 미션이 바뀌는 순간은 전환 카드.
사용: python render_lap.py <data_dir> <out_frames_dir> [workers]
그리는 값은 모두 bag 에 녹화된 것 (DA·차선·흰 가로선 마스크만 HybridNets v6 오프라인 추론).
"""
import bisect
import json
import math
import re
import statistics
import sys
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

data, out = Path(sys.argv[1]), Path(sys.argv[2])
WORKERS = int(sys.argv[3]) if len(sys.argv) > 3 else 6
out.mkdir(parents=True, exist_ok=True)
from collections import defaultdict  # noqa: E402
D = defaultdict(list, json.load(open(data / "data.json")))   # bag 에 없는 토픽은 빈 목록
PITCH_LOG = json.load(open(data / "imu_pitch.json")) if (data / "imu_pitch.json").exists() else []
META = json.load(open(data / "meta.json"))
BAG_NAME, T0E = META["name"], META["start_epoch"]
LOG = open(data / "race.log", encoding="utf-8", errors="replace").read().splitlines() if (data / "race.log").exists() else []


def log_after(pattern, t_from, t_to=1e9):
    """race.log 에서 bag 시각 [t_from, t_to] 안 첫 매치 (match, t)."""
    for ln in LOG:
        mm = re.search(r"\[(\d{10}\.\d+)\]", ln)
        if not mm:
            continue
        tt = float(mm.group(1)) - T0E
        if t_from <= tt <= t_to:
            m2 = re.search(pattern, ln)
            if m2:
                return m2, tt
    return None, None

# ── 화면 배치 (참고 영상과 같음) ──
PW, CH, HEAD, INFO, FOOT = 640, 540, 64, 104, 50
W, H = PW * 3, HEAD + CH + INFO + FOOT
IY = HEAD + CH
BG, PANEL = (17, 20, 24), (26, 30, 36)
WHITE, GREY, DIM = (236, 238, 240), (150, 156, 164), (90, 96, 104)
C_DA, C_LL, C_SL = (46, 170, 70), (225, 45, 45), (235, 170, 40)
C_PATH, C_BAND, C_TGT, C_ARC = (40, 200, 255), (255, 255, 255), (255, 70, 200), (255, 215, 0)
C_SPEED, C_CMD, C_CAP = (120, 200, 255), (255, 140, 100), (255, 80, 80)
FONT = "/System/Library/Fonts/AppleSDGothicNeo.ttc"


def F(sz, bold=False):
    return ImageFont.truetype(FONT, sz, index=6 if bold else 2)


F_T, F_S, F_M, F_L, F_XL = F(26, True), F(15), F(18), F(20, True), F(30, True)
F_XXL, F_HUGE = F(44, True), F(64, True)

# ── 미션 정보 ──
MIS = {
    0: dict(ko="차선 주행", col=(120, 200, 255)),
    5: dict(ko="방지턱", en="Speed Bump", col=(255, 170, 60), num=5),
    6: dict(ko="서행 유도선", en="Slow Guide", col=(250, 220, 70), num=6),
    3: dict(ko="보행자 · 횡단보도", en="Pedestrian", col=(255, 110, 140), num=3),
    7: dict(ko="3차선 장애물 회피", en="Three-Lane", col=(170, 130, 255), num=7),
    2: dict(ko="갈림길", en="Fork", col=(90, 220, 200), num=2),
    8: dict(ko="라바콘 협로", en="Cones", col=(255, 150, 40), num=8),
    1: dict(ko="신호등", en="Traffic Light", col=(110, 230, 110), num=1),
    4: dict(ko="주차", en="Parking", col=(80, 170, 255), num=4),
}
WHY_KO = {"distance": "출발선부터 잰 거리로 진입", "line_ahead": "흰 시작선을 미리 보고 진입", "prev_exit": "앞 미션이 끝나 바로 이어서 진입",
          "done": "미션 노드가 '완료'를 보냄", "line": "흰 선을 지나 구간 종료", "start": "출발"}
CHANGE_KO = {  # 전환 카드: 무엇이 바뀌나
    5: ("조향 = 차선 추종 그대로", "속도 = 0.2 m/s 상한 (/ar/control/slow)", "끝 = IMU 기울기로 방지턱 넘음 확인"),
    6: ("조향 = 차선 추종 그대로", "속도 = 0.2 m/s 상한", "끝 = 다음 미션(보행자) 시작과 함께"),
    3: ("조향 = 차선 추종 그대로", "속도 = 정지선까지 남은 거리로 줄인 상한", "정지선 앞 완전정지 → 3.5 s 대기 → 출발"),
    7: ("조향·속도 = 3차선 노드 (/ar/cmd/three_lane)", "라이다로 차로 3개의 빈 거리를 재서 길 고르기", "갈림길 표지판 A/B 를 세어 방향 결정"),
    2: ("조향 = 차선 경로 (왼쪽 길로 합류)", "방향 = 3차선 구간에서 센 표지판 A → 왼쪽", ""),
    8: ("조향·속도 = 라바콘 노드 (/ar/cmd/cones)", "라이다 점 → 콘 → 마주보는 콘쌍의 가운데", "Pure Pursuit Ld 0.4 m, 0.8 m/s"),
    1: ("조향 = 차선 추종 그대로", "속도 = 정지선 상한 (/ar/speed_limit/traffic_light)", "초록불 70 % 이상 → GO"),
}

# ── 카메라·BEV 기하 (render.py 와 같음) ──
info = D["/camera/color/camera_info"][0]
K = np.array(info["K"]).reshape(3, 3)
CAM_X, CAM_Y, CAM_H, PITCH = 0.255, 0.0, 0.19, math.radians(6.5)
s_, c_ = math.sin(PITCH), math.cos(PITCH)
A = np.array([[0, -1, CAM_Y], [-s_, 0, s_ * CAM_X + CAM_H * c_], [c_, 0, -c_ * CAM_X + CAM_H * s_]])
G2P = K @ A
X_VIS = 0.55


class Bev:
    """바닥 평면 보기. x_min~x_max(전방), ±y_half(좌우)를 CH 높이에 맞춘다."""

    def __init__(self, x_min, x_max, y_half):
        self.x_min, self.x_max, self.y_half = x_min, x_max, y_half
        self.res = (x_max - x_min) / CH
        self.bw = int(round(2 * y_half / self.res))
        B2G = np.array([[0, -self.res, x_max], [-self.res, 0, y_half], [0, 0, 1.0]])
        self.m_img = G2P @ B2G
        self.m_mask = np.diag([0.5, 0.5, 1.0]) @ self.m_img

    def g2b(self, x, y):
        return (self.y_half - y) / self.res, (self.x_max - x) / self.res

    def warp(self, img, M, interp=cv2.INTER_LINEAR):
        w = cv2.warpPerspective(img, M, (self.bw, CH), flags=interp | cv2.WARP_INVERSE_MAP, borderValue=0)
        w[int((self.x_max - X_VIS) / self.res):] = 0
        return w


BV = Bev(-0.15, 1.45, 0.95)      # 참고 영상과 같은 BEV
BL = Bev(-0.20, 2.20, 1.05)      # 라이다용 넓은 BEV (3차선·라바콘)
RES, BW = BV.res, BV.bw
g2b = BV.g2b

# ── 시계열 ──
IMGS = D["/camera/color/image_raw/compressed"]
paths = D["/ar/lane/path"]; dets = D["/ar/perception/detections"]; fsig = D["/ar/perception/fork_signs"]
stat = D["/ar/lane_follower/status"]; ack = D["/limo/ack_cmd"]; odom = D["/odom"]; ms = D["/ar/mission_state"]
lidar = D["/ar/lidar/points_base"]; sobs = D["/ar/static_obstacle/status"]
_keys = {}


def latest(arr, t, key="t"):
    if not arr:
        return defaultdict(float, t=-1e9, d=[], x=[], y=[])
    k = id(arr)
    if k not in _keys:
        _keys[k] = [a[key] for a in arr]
    i = bisect.bisect_right(_keys[k], t) - 1
    return arr[max(i, 0)]


def by_stamp(arr, st, tol=0.06):
    k = ("s", id(arr))
    if k not in _keys:
        _keys[k] = [(a.get("stamp") or 0) for a in arr]
    ks = _keys[k]
    i = bisect.bisect_left(ks, st)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(arr) and (best is None or abs(ks[j] - st) < abs((best.get("stamp") or 0) - st)):
            best = arr[j]
    return best if best is not None and abs((best.get("stamp") or 0) - st) <= tol else None


def series(arr, key, t0, t1, tkey="t"):
    return [(a[tkey], a[key]) for a in arr if t0 <= a[tkey] <= t1]


# 미션 구간 [(mid, t0, t1, why, s)]
SEGS = []
for m in ms:
    if not SEGS or SEGS[-1][0] != m["mid"]:
        if SEGS:
            SEGS[-1][2] = m["t"]
        SEGS.append([m["mid"], m["t"], None, m["why"], m["s"]])
SEGS[-1][2] = IMGS[-1]["t"]
if SEGS[0][0] != 0:   # 미션 상태가 오기 전 = 출발 직후 차선 주행
    SEGS.insert(0, [0, 0.0, SEGS[0][1], "start", 0.0])
SEGS[0][1] = 0.0
T_END = IMGS[-1]["t"]
MISSION_ORDER = [s[0] for s in SEGS if s[0] != 0]


def seg_at(t):
    if t < SEGS[0][2]:
        return SEGS[0]
    for sg in SEGS:
        if sg[1] <= t < sg[2]:
            return sg
    return SEGS[-1]


# 방지턱: 앞바퀴 올라탄 순간 = done - hold(3.0 s) (bump_detector.hpp), 기준 = 그 직전 1.0~0.3 s 중앙값
_bd = D.get("/ar/mission/bump/done", [])
T_BUMP_DONE = _bd[0]["t"] if _bd else 1e9
T_BUMP_HIT = T_BUMP_DONE - 3.0
_pb = [p["p"] for p in PITCH_LOG if T_BUMP_HIT - 1.0 <= p["t"] <= T_BUMP_HIT - 0.3]
_seg5 = next((sg for sg in SEGS if sg[0] == 5), None)
if not _pb and _seg5:
    _pb = [p["p"] for p in PITCH_LOG if _seg5[1] - 1.0 <= p["t"] <= _seg5[1]]
BUMP_BASE = statistics.median(_pb) if _pb else 0.0

# 보행자: 상한 0 이 된 순간, 완전정지 순간, done
_pl = D.get("/ar/speed_limit/pedestrian", [])
T_PED_ZERO = next((p["t"] for p in _pl if p["v"] <= 0.001), 1e9)
T_PED_STOP = next((o["t"] for o in odom if o["t"] > T_PED_ZERO and abs(o["v"]) < 0.02), 1e9)
_pd = D.get("/ar/mission/pedestrian/done", [])
T_PED_DONE = _pd[0]["t"] if _pd else 1e9
# 신호등 GO
_seg1 = next((sg for sg in SEGS if sg[0] == 1), None)
T_GO = next((g["t"] for g in D.get("/traffic_light/go", []) if g["v"] > 0.5 and _seg1 and g["t"] >= _seg1[1] - 0.1), 1e9)


def green_ratio(t, win=0.5):
    """traffic_light_node 와 같은 규칙: 창 안 모든 프레임 중 '몸체 안에 초록 불빛' 프레임 비율."""
    fr = [d for d in dets if t - win < d["t"] <= t]
    if not fr:
        return None, 0
    g = 0
    for d in fr:
        bodies = [x for x in d["d"] if x["n"] == "traffic_light" and x["s"] >= 0.3]
        if not bodies:
            continue
        b = max(bodies, key=lambda x: x["s"])["b"]
        lights = [x for x in d["d"] if x["n"].startswith("light_") and x["s"] >= 0.3
                  and b[0] <= (x["b"][0] + x["b"][2]) / 2 <= b[2] and b[1] <= (x["b"][1] + x["b"][3]) / 2 <= b[3]]
        if lights and max(lights, key=lambda x: x["s"])["n"] == "light_green":
            g += 1
    return g / len(fr), len(fr)


def parse_so(s):
    r = {}
    m = re.search(r"lane=(\w)", s); r["lane"] = m.group(1) if m else "?"
    m = re.search(r"free L ([\d.]+) C ([\d.]+) R ([\d.]+)", s)
    r["free"] = tuple(map(float, m.groups())) if m else (2, 2, 2)
    m = re.search(r"fork (\S+) (\d+)/(\d+)", s); r["fork"] = m.groups() if m else ("?", "0", "0")
    r["lock"] = "PATH LOCK" in s
    m = re.search(r"boxes (\d+)", s); r["boxes"] = int(m.group(1)) if m else 0
    r["hit"] = "HIT/OVER" in s
    r["done"] = s.rstrip().endswith("done")
    return r


# ── 그림 도구 ──
def put_alpha(base, mask, color, a):
    m = mask.astype(bool)
    base[m] = (base[m] * (1 - a) + np.array(color[::-1]) * a).astype(np.uint8)


def to_pil(bgr):
    return Image.fromarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))


def cam_img(f, seg):
    img = cv2.resize(cv2.imread(str(data / f["file"])), (640, 360), interpolation=cv2.INTER_AREA)
    put_alpha(img, seg["da"], C_DA, 0.45)
    put_alpha(img, seg["ll"], C_LL, 0.85)
    put_alpha(img, seg["sl"], C_SL, 0.85)
    return img


def det_boxes(det, names=None, thr=0.35):
    out_ = []
    if det:
        for d in det["d"]:
            if d["s"] >= thr and (names is None or d["n"] in names):
                out_.append((d["n"], d["s"], tuple(d["b"])))
    return out_


def draw_boxes(dr, boxes, ox, oy, col=(235, 235, 235), width=2):
    for n, sc, (x1, y1, x2, y2) in boxes:
        dr.rectangle([ox + x1, oy + y1, ox + x2, oy + y2], outline=col, width=width)
        lab = f"{n} {sc:.2f}"
        tw = dr.textlength(lab, font=F_S)
        lx = min(ox + x1, ox + PW - tw - 10)
        dr.rectangle([lx, oy + y1 - 20, lx + tw + 8, oy + y1], fill=col)
        dr.text((lx + 4, oy + y1 - 19), lab, font=F_S, fill=(20, 20, 20))


def bev_layers(f, seg, bv):
    full = cv2.imread(str(data / f["file"]))
    b = bv.warp(full, bv.m_img)
    da = bv.warp(seg["da"] * 255, bv.m_mask, cv2.INTER_NEAREST) > 127
    ll = bv.warp(seg["ll"] * 255, bv.m_mask, cv2.INTER_NEAREST) > 127
    sl = bv.warp(seg["sl"] * 255, bv.m_mask, cv2.INTER_NEAREST) > 127
    return b, da, ll, sl


def draw_grid(d, ox, bv=BV, step=0.25, labels=True):
    x = 0.0
    while x < bv.x_max:
        _, v = bv.g2b(x, 0)
        d.line([(ox, HEAD + v), (ox + bv.bw, HEAD + v)], fill=(55, 60, 68), width=1)
        if labels:
            d.text((ox + 6, HEAD + v - 18), f"{x:.2f} m", font=F_S, fill=DIM)
        x += step
    y = -math.floor(bv.y_half / 0.25) * 0.25
    while y <= bv.y_half:
        u, _ = bv.g2b(0, y)
        d.line([(ox + u, HEAD), (ox + u, HEAD + CH)], fill=(45, 50, 58), width=1)
        y += 0.25


def car(d, ox, steer=None, bv=BV):
    G = bv.g2b
    pts = [G(0.26, 0.11), G(0.26, -0.11), G(-0.065, -0.11), G(-0.065, 0.11)]
    d.polygon([(ox + u, HEAD + v) for u, v in pts], fill=(70, 76, 86), outline=(200, 205, 212))

    def wheel(x, y, ang):
        L, Wd = 0.05, 0.022
        cs, sn = math.cos(ang), math.sin(ang)
        q = [(x + cs * dx - sn * dy, y + sn * dx + cs * dy) for dx, dy in [(L, Wd), (L, -Wd), (-L, -Wd), (-L, Wd)]]
        d.polygon([(ox + G(*p)[0], HEAD + G(*p)[1]) for p in q], fill=(20, 20, 20), outline=(230, 230, 230))
    for yy in (0.115, -0.115):
        wheel(0.0, yy, 0.0)
        wheel(0.20, yy, steer or 0.0)
    u, v = G(0, 0)
    d.ellipse([ox + u - 4, HEAD + v - 4, ox + u + 4, HEAD + v + 4], fill=WHITE)


def steer_gauge(dr, gx, gy, steer, gw=250, title=True):
    if title:
        side = "오른쪽" if steer < -0.01 else ("왼쪽" if steer > 0.01 else "직진")
        dr.text((gx, gy - 32), f"조향 δ {abs(math.degrees(steer)):4.1f}° {side}", font=F_L, fill=(255, 140, 100))
    dr.rectangle([gx, gy, gx + gw, gy + 18], outline=GREY)
    mid = gx + gw / 2
    dr.line([(mid, gy - 4), (mid, gy + 22)], fill=GREY, width=2)
    fill_to = mid - (steer / 0.5) * (gw / 2)
    fill_to = max(gx, min(gx + gw, fill_to))
    dr.rectangle([min(mid, fill_to), gy + 2, max(mid, fill_to), gy + 16], fill=(255, 120, 80))
    dr.text((gx, gy + 24), "왼쪽", font=F_S, fill=DIM)
    dr.text((gx + gw - 40, gy + 24), "오른쪽", font=F_S, fill=DIM)


def graph(dr, box, t0, t1, tnow, lines, ymin, ymax, yticks=(), unit="", hlines=(), vmarks=(), shade=None, title=None):
    """시간 그래프. lines = [(점들[(t,v)], 색, 굵기, 이름)], 지금 시각까지만 그린다."""
    x0, y0, x1, y1 = box
    dr.rectangle(box, fill=(20, 23, 28), outline=(55, 60, 68))
    if title:
        dr.text((x0 + 10, y0 + 8), title, font=F_L, fill=WHITE)
    px0, px1, py0, py1 = x0 + 52, x1 - 14, y0 + (42 if title else 12), y1 - 28

    def X(t):
        return px0 + (t - t0) / (t1 - t0) * (px1 - px0)

    def Y(v):
        v = max(ymin, min(ymax, v))
        return py1 - (v - ymin) / (ymax - ymin) * (py1 - py0)
    if shade:
        a, b, col, lab = shade
        dr.rectangle([X(max(a, t0)), py0, X(min(b, t1)), py1], fill=col)
        if lab:
            dr.text((X(max(a, t0)) + 6, py0 + 4), lab, font=F_S, fill=GREY)
    for v in yticks:
        dr.line([(px0, Y(v)), (px1, Y(v))], fill=(45, 50, 58))
        dr.text((x0 + 8, Y(v) - 9), f"{v:g}{unit}", font=F_S, fill=DIM)
    for v, col, lab in hlines:
        for xx in range(int(px0), int(px1), 12):
            dr.line([(xx, Y(v)), (min(xx + 6, px1), Y(v))], fill=col, width=2)
        if lab:
            dr.text((px1 - dr.textlength(lab, font=F_S) - 4, Y(v) - 20), lab, font=F_S, fill=col)
    for t, col, lab in vmarks:
        if t0 <= t <= t1 and t <= tnow:
            dr.line([(X(t), py0), (X(t), py1)], fill=col, width=2)
            if lab:
                dr.text((X(t) + 5, py1 - 22), lab, font=F_S, fill=col)
    for pts, col, wd, _ in lines:
        q = [(X(t), Y(v)) for t, v in pts if t0 <= t <= min(t1, tnow)]
        if len(q) > 1:
            dr.line(q, fill=col, width=wd, joint="curve")
    # 범례
    lx = px0
    for _, col, wd, name in lines:
        if name:
            dr.line([(lx, y1 - 12), (lx + 18, y1 - 12)], fill=col, width=4)
            dr.text((lx + 24, y1 - 22), name, font=F_S, fill=GREY)
            lx += 24 + dr.textlength(name, font=F_S) + 20
    if t0 <= tnow <= t1:
        dr.line([(X(tnow), py0), (X(tnow), py1)], fill=(230, 230, 230), width=1)
    return X, Y


def crop_det(f, box, size=(200, 150)):
    """원본(1280x720)에서 검출 상자(640x360 좌표)를 넉넉히 잘라 확대."""
    full = cv2.imread(str(data / f["file"]))
    x1, y1, x2, y2 = [v * 2 for v in box]
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    half = max(x2 - x1, (y2 - y1) * size[0] / size[1]) * 0.75 + 10
    hw, hh = half, half * size[1] / size[0]
    a, b = int(max(0, cx - hw)), int(max(0, cy - hh))
    c, d = int(min(1280, cx + hw)), int(min(720, cy + hh))
    if c - a < 4 or d - b < 4:
        return None
    return to_pil(cv2.resize(full[b:d, a:c], size, interpolation=cv2.INTER_CUBIC))


def arc_points(kappa, length, bv, ox, n=50):
    pts = []
    for j in range(n + 1):
        sj = length * j / n
        if abs(kappa) < 1e-4:
            xa, ya = sj, 0.0
        else:
            xa, ya = math.sin(kappa * sj) / kappa, (1 - math.cos(kappa * sj)) / kappa
        u, v = bv.g2b(xa, ya)
        pts.append((ox + u, HEAD + v))
    return pts


def lidar_pts(t):
    sc = latest(lidar, t)
    return list(zip(sc["x"], sc["y"])) if abs(sc["t"] - t) < 0.5 else []


def blind(dr, x0, bv=BV):
    dr.rectangle([x0, HEAD + (bv.x_max - X_VIS) / bv.res, x0 + PW, HEAD + CH], fill=PANEL)
    dr.text((x0 + 470, HEAD + (bv.x_max - X_VIS) / bv.res + 10), "카메라에 안 보이는 곳", font=F_S, fill=DIM)


def timeline(dr, t, x0=890, x1=1560, y=IY + INFO + 18):
    """아래 띠의 코스 진행 막대: 미션 구간 색 + 지금 위치."""
    def X(tt):
        return x0 + tt / T_END * (x1 - x0)
    dr.rectangle([x0, y, x1, y + 14], fill=(40, 44, 52))
    for mid, a, b, _, _ in SEGS:
        if mid:
            dr.rectangle([X(a), y, X(b), y + 14], fill=MIS[mid]["col"])
    dr.rectangle([X(0), y, X(t), y + 14], outline=None)
    cx = X(t)
    dr.polygon([(cx - 7, y - 9), (cx + 7, y - 9), (cx, y + 1)], fill=WHITE)
    dr.line([(cx, y), (cx, y + 14)], fill=WHITE, width=2)


def footer(dr, t, m, v_now, mname):
    dr.rectangle([0, IY + INFO, W, H], fill=(12, 14, 17))
    for k in range(3):
        dr.rectangle([k * PW + 8, IY + 2, (k + 1) * PW - 8, IY + INFO - 6], outline=(45, 50, 58))
    dr.text((20, IY + INFO + 13), f"rosbag {BAG_NAME}   t = {t:5.2f} s   미션: {mname}   진행 거리 s = {m['s']:.2f} m",
            font=F_M, fill=GREY)
    timeline(dr, t)
    dr.text((W - 300, IY + INFO + 7), f"속도 {v_now:.2f} m/s", font=F_L, fill=WHITE)


def header(dr, titles, accent=None, badge=None):
    for k, (a1, a2) in enumerate(titles):
        x0 = k * PW
        dr.rectangle([x0 + 8, 8, x0 + PW - 8, HEAD - 6], fill=PANEL)
        if accent:
            dr.rectangle([x0 + 8, 8, x0 + 14, HEAD - 6], fill=accent)
        dr.text((x0 + 22, 16), a1, font=F_T, fill=WHITE)
        dr.text((x0 + 122, 22), a2, font=F_M, fill=GREY)
        if k < 2:
            dr.polygon([(x0 + PW - 4, HEAD // 2 - 9), (x0 + PW + 10, HEAD // 2), (x0 + PW - 4, HEAD // 2 + 9)],
                       fill=accent or (120, 200, 255))
    if badge:
        tw = dr.textlength(badge, font=F_L)
        dr.rounded_rectangle([PW - tw - 40, 14, PW - 18, HEAD - 12], radius=8, fill=accent)
        dr.text((PW - tw - 29, 18), badge, font=F_L, fill=(15, 15, 15))


MODE_KO = {0: "정지", 1: "경로 기다림", 2: "Pure Pursuit 추종", 3: "Pure Pursuit (직전 경로 유지)", 4: "경로 끊김 → 정지 (LOST)",
           5: "코너 래치: 정해진 곡률로 회전"}


# ═════════ 평상시 (참고 영상과 같은 3패널) ═════════
def panel_cam_normal(canvas, dr, f, seg, det, ox=0):
    cam = cam_img(f, seg)
    boxes = det_boxes(det)
    for n, sc, (x1, y1, x2, y2) in boxes:
        cv2.rectangle(cam, (int(x1), int(y1)), (int(x2), int(y2)), (235, 235, 235), 2)
    canvas.paste(to_pil(cam), (ox, HEAD))
    for n, sc, (x1, y1, x2, y2) in boxes:
        lab = f"{n} {sc:.2f}"
        tw = dr.textlength(lab, font=F_S)
        lx_ = min(x1, PW - tw - 10)
        dr.rectangle([ox + lx_, HEAD + y1 - 20, ox + lx_ + tw + 8, HEAD + y1], fill=(235, 235, 235))
        dr.text((ox + lx_ + 4, HEAD + y1 - 19), lab, font=F_S, fill=(20, 20, 20))
    return boxes


def mask_thumbs(canvas, dr, seg, ox=0):
    tw_, th_ = 200, 112
    for k, (key, col, name) in enumerate([("da", C_DA, "주행 가능 영역"), ("ll", C_LL, "차선"), ("sl", C_SL, "정지선")]):
        th = np.zeros((360, 640, 3), np.uint8)
        th[seg[key].astype(bool)] = col
        th = cv2.resize(th, (tw_, th_), interpolation=cv2.INTER_AREA)
        x0 = ox + 10 + k * (tw_ + 15)
        y0 = HEAD + 360 + 22
        canvas.paste(Image.fromarray(th), (x0, y0))
        dr.rectangle([x0 - 1, y0 - 1, x0 + tw_, y0 + th_], outline=(70, 75, 84))
        dr.text((x0 + 4, y0 + th_ + 8), name, font=F_M, fill=col)
    dr.text((ox + 10, HEAD + 362), "모델 출력 (분할 마스크 3종)", font=F_S, fill=DIM)


def panel_plan_normal(canvas, dr, p, bev, da, ll, sl, steer, ox_panel=PW, emph_sl=False):
    view = (bev * 0.55).astype(np.uint8)
    put_alpha(view, da, C_DA, 0.45)
    put_alpha(view, ll, C_LL, 0.9)
    put_alpha(view, sl, C_SL, 1.0 if emph_sl else 0.9)
    ox2 = ox_panel + (PW - BW) // 2
    canvas.paste(to_pil(view), (ox2, HEAD))
    blind(dr, ox_panel)
    draw_grid(dr, ox2)
    if p and p["x"]:
        pts = [(ox2 + g2b(x, y_)[0], HEAD + g2b(x, y_)[1]) for x, y_ in zip(p["x"], p["y"])]
        dr.line(pts, fill=C_PATH, width=6, joint="curve")
        for bx, by in zip(p["bx"], p["by"]):
            u, v = g2b(bx, by)
            dr.ellipse([ox2 + u - 6, HEAD + v - 6, ox2 + u + 6, HEAD + v + 6], fill=C_BAND, outline=(0, 0, 0))
            dr.line([(ox2 + g2b(bx, -0.9)[0], HEAD + v), (ox2 + g2b(bx, 0.9)[0], HEAD + v)], fill=(255, 255, 255), width=1)
    car(dr, ox2, steer)
    dr.text((ox_panel + 20, HEAD + 12), "위에서 본 바닥 (BEV)", font=F_L, fill=WHITE)
    return ox2


def panel_ctrl_normal(canvas, dr, p, bev, da, st, steer, ox_panel=2 * PW):
    view3 = (bev * 0.35).astype(np.uint8)
    put_alpha(view3, da, C_DA, 0.20)
    ox3 = ox_panel + (PW - BW) // 2
    canvas.paste(to_pil(view3), (ox3, HEAD))
    blind(dr, ox_panel)
    draw_grid(dr, ox3)
    Ld = st["Ld"] if st["Ld"] > 0 else 0.9
    tgt = None
    pp_on = st["mode"] in (2, 3)
    if p and p["x"]:
        pts3 = [(ox3 + g2b(x, y_)[0], HEAD + g2b(x, y_)[1]) for x, y_ in zip(p["x"], p["y"])]
        dr.line(pts3, fill=C_PATH, width=4, joint="curve")
        if pp_on:
            for x, y_ in zip(p["x"], p["y"]):
                if x > 0.05 and math.hypot(x, y_) >= Ld:
                    tgt = (x, y_)
                    break
            tgt = tgt or (p["x"][-1], p["y"][-1])
    u0, v0 = g2b(0, 0)
    r = Ld / RES
    for k in (range(0, 360, 6) if pp_on else []):
        a0, a1 = math.radians(k), math.radians(k + 3)
        p0 = (ox3 + u0 + r * math.cos(a0), HEAD + v0 + r * math.sin(a0))
        p1 = (ox3 + u0 + r * math.cos(a1), HEAD + v0 + r * math.sin(a1))
        if all(HEAD < q[1] < HEAD + CH and ox_panel < q[0] < ox_panel + PW for q in (p0, p1)):
            dr.line([p0, p1], fill=(170, 175, 185), width=2)
    kpp = 0.0
    if tgt:
        tx, ty = tgt
        kpp = 2 * ty / (tx * tx + ty * ty)
        dr.line(arc_points(kpp, math.hypot(tx, ty) * 1.02, BV, ox3, 60), fill=C_ARC, width=5)
        ut, vt = g2b(tx, ty)
        dr.line([(ox3 + u0, HEAD + v0), (ox3 + ut, HEAD + vt)], fill=(255, 255, 255), width=1)
        dr.ellipse([ox3 + ut - 10, HEAD + vt - 10, ox3 + ut + 10, HEAD + vt + 10], fill=C_TGT, outline=WHITE, width=2)
        dr.text((ox3 + ut + 14, HEAD + vt - 12), "목표점", font=F_M, fill=C_TGT)
    car(dr, ox3, steer)
    if pp_on:
        dr.text((min(ox3 + u0 + r * 0.72 + 6, ox_panel + PW - 120), max(HEAD + v0 - r * 0.70 - 4, HEAD + 40)), f"Ld = {Ld:.2f} m",
                font=F_M, fill=(200, 205, 215))
    dr.text((ox_panel + 20, HEAD + 12), MODE_KO.get(st["mode"], "정지"), font=F_L, fill=WHITE if pp_on else (255, 190, 90))
    if st["mode"] == 5:
        dr.text((ox_panel + 20, HEAD + 42), "곡선에서 경로가 화면 끝에 걸림 → 목표점 대신 고정 곡률", font=F_S, fill=GREY)
    return kpp


def info_ctrl_pp(dr, kpp, steer):
    yb = IY + 10
    x3 = 2 * PW + 22
    dr.text((x3, yb), f"곡률 κ = 2y / Ld² = {kpp:+.2f} 1/m", font=F_M, fill=C_ARC)
    dr.text((x3, yb + 34), "조향 δ = atan(축거 × 이득 × κ) × 배율", font=F_M, fill=GREY)
    dr.text((x3, yb + 62), "(바퀴 각도 = 차에 실제로 보낸 명령)", font=F_S, fill=DIM)
    steer_gauge(dr, x3 + 340, yb + 30, steer)


def render_normal(ctx):
    f, seg, det, p, st, a, od, m = ctx["f"], ctx["seg"], ctx["det"], ctx["p"], ctx["st"], ctx["a"], ctx["od"], ctx["m"]
    canvas = Image.new("RGB", (W, H), BG)
    dr = ImageDraw.Draw(canvas)
    header(dr, [("① 인지", "Perception · 무엇이 보이나"), ("② 판단", "Planning · 어디로 갈까"), ("③ 제어", "Control · 얼마나 꺾을까")])
    boxes = panel_cam_normal(canvas, dr, f, seg, det)
    mask_thumbs(canvas, dr, seg)
    y = IY + 12
    dr.text((20, y), "HybridNets v6 · 카메라 1장 → 마스크 3종 + 객체 상자", font=F_L, fill=WHITE)
    dr.text((20, y + 36), "검출: " + (", ".join(f"{n} {sc:.2f}" for n, sc, _ in boxes) if boxes else "없음"), font=F_M, fill=GREY)
    bev, da, ll, sl = bev_layers(f, seg, BV)
    panel_plan_normal(canvas, dr, p, bev, da, ll, sl, a["steer"])
    yb = IY + 12
    dr.ellipse([PW + 22, yb + 6, PW + 34, yb + 18], fill=C_BAND, outline=(0, 0, 0))
    dr.text((PW + 42, yb), "DA 를 가로 띠로 나눠 띠마다 무게중심", font=F_M, fill=GREY)
    dr.line([(PW + 20, yb + 47), (PW + 36, yb + 47)], fill=C_PATH, width=6)
    dr.text((PW + 42, yb + 36), "→ 이어 붙여 차가 갈 경로", font=F_M, fill=GREY)
    if p:
        dr.text((PW + 440, yb), f"신뢰도 {p['conf']:.2f}", font=F_M, fill=GREY)
        dr.text((PW + 440, yb + 36), f"차로 폭 {p['width']:.2f} m", font=F_M, fill=GREY)
    kpp = panel_ctrl_normal(canvas, dr, p, bev, da, st, a["steer"])
    info_ctrl_pp(dr, kpp, a["steer"])
    footer(dr, ctx["t"], m, abs(od["v"]), "차선 주행")
    return canvas


# ═════════ 미션 화면 ═════════
def mission_frame(ctx, sub):
    mid = ctx["sg"][0]
    col = MIS[mid]["col"]
    canvas = Image.new("RGB", (W, H), BG)
    dr = ImageDraw.Draw(canvas)
    header(dr, [("① 인지", sub[0]), ("② 판단", sub[1]), ("③ 제어", sub[2])], accent=col)
    return canvas, dr, col


def cam_with_mission(canvas, dr, ctx, names, col, det_src=None):
    """① 카메라 + 미션에 쓰는 검출만 미션 색으로, 나머지는 옅게."""
    f, seg = ctx["f"], ctx["seg"]
    det = det_src if det_src is not None else ctx["det"]
    cam = cam_img(f, seg)
    canvas.paste(to_pil(cam), (0, HEAD))
    allb = det_boxes(ctx["det"])
    mine = det_boxes(det, names)
    other = [b for b in allb if b[0] not in names]
    for n, sc, (x1, y1, x2, y2) in other:
        dr.rectangle([x1, HEAD + y1, x2, HEAD + y2], outline=(110, 115, 125), width=1)
    draw_boxes(dr, mine, 0, HEAD, col, 3)
    mi = MIS[ctx["sg"][0]]
    tag = f"MISSION {mi['num']} · {mi['ko']}"
    tw = dr.textlength(tag, font=F_L)
    dr.rounded_rectangle([10, HEAD + 10, 30 + tw, HEAD + 44], radius=8, fill=(0, 0, 0))
    dr.rounded_rectangle([10, HEAD + 10, 30 + tw, HEAD + 44], radius=8, outline=col, width=2)
    dr.text((20, HEAD + 14), tag, font=F_L, fill=col)
    tm = ctx["t"] - ctx["sg"][1]
    dr.text((PW - 150, HEAD + 16), f"구간 {tm:4.1f} s", font=F_M, fill=WHITE)
    return mine


def inset_crop(canvas, dr, ctx, box, label, col, sub_lines=()):
    """① 아래: 검출 상자 확대 + 설명."""
    y0 = HEAD + 372
    dr.text((10, y0 - 8), "미션이 보는 것 (원본 해상도 확대)", font=F_S, fill=DIM)
    if box:
        im = crop_det(ctx["f"], box[2], (230, 150))
        if im:
            canvas.paste(im, (10, y0 + 14))
            dr.rectangle([9, y0 + 13, 240, y0 + 164], outline=col, width=2)
    else:
        dr.rectangle([9, y0 + 13, 240, y0 + 164], outline=(55, 60, 68))
        dr.text((60, y0 + 78), "검출 없음", font=F_M, fill=DIM)
    dr.text((260, y0 + 16), label, font=F_L, fill=col)
    for k, s in enumerate(sub_lines):
        dr.text((260, y0 + 52 + k * 30), s, font=F_M, fill=GREY)


def best(boxes):
    return max(boxes, key=lambda b: b[1]) if boxes else None


def info3(dr, lines_by_panel):
    for k, lines in enumerate(lines_by_panel):
        y = IY + 12
        for j, (txt, font, colr) in enumerate(lines):
            dr.text((k * PW + 20, y), txt, font=font, fill=colr)
            y += 36 if j == 0 else 30


def speed_lines(t0, t1):
    return [(series(odom, "v", t0, t1), C_SPEED, 3, "실제 속도"), (series(ack, "v", t0, t1), C_CMD, 2, "명령 속도")]


def m_bump(ctx):
    sg, t = ctx["sg"], ctx["t"]
    canvas, dr, col = mission_frame(ctx, ("Perception · 방지턱 표지", "Planning · 넘었나?", "Control · 천천히"))
    mine = cam_with_mission(canvas, dr, ctx, {"bump"}, col)
    inset_crop(canvas, dr, ctx, best(mine), "방지턱 표지판", col,
               ("검출은 참고만: 진입은 " + ("출발선부터" if sg[3] == "distance" else "흰 선을 보고"),
                (f"잰 거리(s = {sg[4]:.2f} m)로 정한다" if sg[3] == "distance" else f"정한다 (s = {sg[4]:.2f} m)")))
    t0, t1 = sg[1] - 1.0, sg[2] + 0.8
    pts = [(p["t"], p["p"] - BUMP_BASE) for p in PITCH_LOG if t0 <= p["t"] <= t1]
    graph(dr, (PW + 10, HEAD + 6, 2 * PW - 10, HEAD + CH - 6), t0, t1, t,
          [(pts, col, 3, "IMU 기울기 (기준 대비)")], -4.5, 3.5, yticks=(-4, -2, 0, 2), unit="°",
          hlines=((-1.0, C_CAP, "판단 문턱 -1.0°"),),
          vmarks=((T_BUMP_HIT, (255, 230, 120), "앞바퀴 올라탐"), (T_BUMP_DONE, (120, 255, 160), "통과 (3 s 뒤)")),
          shade=(sg[1], sg[2], (40, 34, 24), "방지턱 구간"), title="IMU 피치 [°]  · 앞바퀴가 올라타면 -쪽으로")
    graph(dr, (2 * PW + 10, HEAD + 6, 3 * PW - 10, HEAD + 360), t0, t1, t, speed_lines(t0, t1), 0, 1.2,
          yticks=(0, 0.4, 0.8, 1.2), hlines=((0.2, C_CAP, "서행 상한 0.2 m/s"),), shade=(sg[1], sg[2], (40, 34, 24), None),
          title="속도 [m/s]")
    slow_on = latest(D["/ar/control/slow"], t)["v"] > 0.5
    dr.text((2 * PW + 20, HEAD + 380), "/ar/control/slow", font=F_M, fill=GREY)
    dr.rounded_rectangle([2 * PW + 200, HEAD + 376, 2 * PW + 300, HEAD + 404], radius=6, fill=(C_CAP if slow_on else (60, 64, 72)))
    dr.text((2 * PW + 222, HEAD + 378), "ON" if slow_on else "OFF", font=F_L, fill=WHITE)
    steer_gauge(dr, 2 * PW + 330, HEAD + 420, ctx["a"]["steer"])
    dr.text((2 * PW + 20, HEAD + 430), "조향은 평소처럼", font=F_M, fill=GREY)
    dr.text((2 * PW + 20, HEAD + 458), "차선 Pure Pursuit", font=F_M, fill=GREY)
    phase = "앞바퀴 올라탐 → 3 s 기다리는 중" if T_BUMP_HIT <= t < T_BUMP_DONE else ("통과 확인 → 서행 해제" if t >= T_BUMP_DONE else "기울기 기준 잡는 중")
    info3(dr, [[("검출 상자 + 출발선부터 거리 s", F_L, WHITE), (f"진입: s = {sg[4]:.2f} m ({WHY_KO.get(sg[3], sg[3])})", F_M, GREY)],
               [("기울기가 기준보다 1° 넘게 내려가면 올라탄 것", F_L, WHITE), (phase, F_M, col)],
               [("속도만 0.2 m/s 로 자른다", F_L, WHITE), (f"명령 {ctx['a']['v']:.2f} m/s", F_M, GREY)]])
    return canvas, dr


def m_slow(ctx):
    sg, t = ctx["sg"], ctx["t"]
    canvas, dr, col = mission_frame(ctx, ("Perception · 서행 표지 · 흰 선", "Planning · 흰 선까지 거리", "Control · 0.2 m/s"))
    mine = cam_with_mission(canvas, dr, ctx, {"slow"}, col)
    m_, _ = log_after(r"선 ([\d.]+) m 앞에서 미리 진입", sg[1] - 0.5, sg[1] + 0.5)
    why = (f"흰 시작선(노랑)을 {float(m_.group(1)):.2f} m 앞에서", "보고 미리 진입했다") if m_ else (WHY_KO.get(sg[3], sg[3]), "")
    inset_crop(canvas, dr, ctx, best(mine), "서행 표지판", col, why)
    bev, da, ll, sl = bev_layers(ctx["f"], ctx["seg"], BV)
    ox2 = panel_plan_normal(canvas, dr, ctx["p"], bev, da, ll, sl, ctx["a"]["steer"], emph_sl=True)
    sla = latest(D["/ar/perception/start_line_ahead"], t)
    if 0 < sla["v"] < 1.6 and abs(sla["t"] - t) < 0.3:
        dr.text((PW + 380, HEAD + 12), f"흰 선까지 {sla['v']:.2f} m", font=F_L, fill=C_SL)
    t0, t1 = sg[1] - 1.0, sg[2] + 0.8
    graph(dr, (2 * PW + 10, HEAD + 6, 3 * PW - 10, HEAD + 400), t0, t1, t, speed_lines(t0, t1), 0, 1.2,
          yticks=(0, 0.4, 0.8, 1.2), hlines=((0.2, C_CAP, "서행 상한 0.2 m/s"),), shade=(sg[1], sg[2], (44, 42, 22), "서행 유도 구간"),
          title="속도 [m/s]")
    steer_gauge(dr, 2 * PW + 330, HEAD + 460, ctx["a"]["steer"])
    dr.text((2 * PW + 20, HEAD + 440), "조향은 차선 Pure Pursuit", font=F_M, fill=GREY)
    dr.text((2 * PW + 20, HEAD + 470), "속도만 상한 0.2 m/s", font=F_M, fill=GREY)
    info3(dr, [[("흰 가로선 마스크 = 서행 유도선·정지선", F_L, WHITE), ("HybridNets v6 세 번째 마스크", F_M, GREY)],
               [("노란 띠 = 바닥의 흰 가로선", F_L, WHITE), ("경로는 평소처럼 DA 무게중심", F_M, GREY)],
               [("서행 0.2 m/s 유지", F_L, WHITE), (f"실제 {abs(ctx['od']['v']):.2f} m/s", F_M, GREY)]])
    return canvas, dr


def m_ped(ctx):
    sg, t = ctx["sg"], ctx["t"]
    canvas, dr, col = mission_frame(ctx, ("Perception · 보행자 표지 · 정지선", "Planning · 어디서 멈출까", "Control · 감속 → 정지"))
    mine = cam_with_mission(canvas, dr, ctx, {"pedestrian"}, col)
    lim = latest(D["/ar/speed_limit/pedestrian"], t)["v"]
    inset_crop(canvas, dr, ctx, best(mine), "보행자 표지판", col, ("정지선 = 0.45~0.70 m 뒤에", "짝 선이 있는 가장 가까운 흰 선"))
    bev, da, ll, sl = bev_layers(ctx["f"], ctx["seg"], BV)
    panel_plan_normal(canvas, dr, ctx["p"], bev, da, ll, sl, ctx["a"]["steer"], emph_sl=True)
    # 단계 상자
    if t < T_PED_ZERO:
        ph = 0
    elif t < T_PED_STOP:
        ph = 1
    elif t < T_PED_DONE:
        ph = 2
    else:
        ph = 3
    names = ["감속", "정지", "대기 3.5 s", "출발"]
    bx0, by0, bw_ = PW + 20, IY + 40, 140
    for k, nm in enumerate(names):
        x = bx0 + k * (bw_ + 14)
        on = k == ph
        if on and k == 2:
            nm = f"대기 {t - T_PED_STOP:3.1f} s"
        dr.rounded_rectangle([x, by0, x + bw_, by0 + 46], radius=10, fill=(col if on else (36, 40, 48)), outline=(80, 86, 96))
        dr.text((x + bw_ / 2 - dr.textlength(nm, font=F_L) / 2, by0 + 10), nm, font=F_L, fill=((15, 15, 15) if on else GREY))
        if k < 3:
            dr.text((x + bw_ + 1, by0 + 9), "›", font=F_L, fill=DIM)
    t0, t1 = sg[1] - 1.0, sg[2] + 1.0
    graph(dr, (2 * PW + 10, HEAD + 6, 3 * PW - 10, HEAD + 420), t0, t1, t,
          [(series(D["/ar/speed_limit/pedestrian"], "v", t0, t1), C_CAP, 3, "속도 상한"), *speed_lines(t0, t1)], 0, 0.8,
          yticks=(0, 0.2, 0.4, 0.6, 0.8),
          vmarks=((T_PED_STOP, (255, 230, 120), "완전정지"), (T_PED_DONE, (120, 255, 160), "출발")),
          shade=(sg[1], sg[2], (46, 28, 34), None), title="정지선까지 남은 거리로 속도 상한")
    steer_gauge(dr, 2 * PW + 330, HEAD + 480, ctx["a"]["steer"])
    dr.text((2 * PW + 20, HEAD + 455), "조향 = 차선 Pure Pursuit", font=F_M, fill=GREY)
    dr.text((2 * PW + 20, HEAD + 485), f"상한 {min(lim, 9):.2f} m/s", font=F_L, fill=C_CAP)
    info3(dr, [[("보행자 표지 + 흰 가로선 (정지선)", F_L, WHITE), ("규정: 앞바퀴 정지선 ±5 cm 완전정지", F_M, GREY)],
               [("정지 → 3.5 s 대기 → 출발 (마지막 0.4 m 는 odom)", F_M, WHITE)],
               [("상한 = √(v² + 2·a·남은 거리)", F_L, WHITE), (f"실제 {abs(ctx['od']['v']):.2f} m/s", F_M, GREY)]])
    return canvas, dr


def lidar_view(canvas, dr, ctx, ox_panel, dim=0.35):
    bev, da, ll, sl = bev_layers(ctx["f"], ctx["seg"], BL)
    view = (bev * dim).astype(np.uint8)
    put_alpha(view, da, C_DA, 0.18)
    put_alpha(view, ll, C_LL, 0.5)
    ox = ox_panel + (PW - BL.bw) // 2
    canvas.paste(to_pil(view), (ox, HEAD))
    draw_grid(dr, ox, BL, 0.5)
    return ox


def draw_lidar(dr, ox, t, col=(255, 230, 90), r=3):
    for x, y in lidar_pts(t):
        if BL.x_min < x < BL.x_max and abs(y) < BL.y_half:
            u, v = BL.g2b(x, y)
            dr.ellipse([ox + u - r, HEAD + v - r, ox + u + r, HEAD + v + r], fill=col)


sys.path.insert(0, str(Path(__file__).resolve().parent))
from three_lane_view import ThreeLane, draw_follow, draw_overview, LANE_W  # noqa: E402
from park_view import ParkView  # noqa: E402

TL = ThreeLane(D, LOG, T0E, G2P) if any(sg[0] == 7 for sg in SEGS) else None
if TL is not None and not TL.ok:
    TL = None
PV = ParkView(D, LOG, T0E) if any(sg[0] == 4 for sg in SEGS) else None
if PV is not None and not PV.ok:
    PV = None
C_PICK, C_GHOST, C_TRAIL = (255, 70, 200), (150, 120, 200), (40, 200, 255)


def sd_poly(M, pts, ox, oy):
    return [(ox + M(s_, d_)[0], oy + M(s_, d_)[1]) for s_, d_ in pts]


def draw_lanes(dr, M, ox, oy, s_lo, s_hi, t, wide=True):
    c = TL.c_d
    ss = np.arange(max(s_lo, -0.6), min(s_hi, TL.island_s + 3.4), 0.04)
    # 도로 바깥선 (입구 좁음 → 3차로)
    for side in (1, -1):
        pts = [(s_, c + side * TL.half_road(s_)) for s_ in ss]
        if len(pts) > 1:
            dr.line(sd_poly(M, pts, ox, oy), fill=(235, 200, 70), width=3 if wide else 2)
    # 차로 사이 점선
    for off in (LANE_W / 2, -LANE_W / 2):
        for k in range(0, len(ss) - 1, 4):
            s0_, s1_ = ss[k], ss[min(k + 2, len(ss) - 1)]
            if s0_ < TL.entry_s + 0.5:
                continue
            dr.line(sd_poly(M, [(s0_, c + off), (s1_, c + off)], ox, oy), fill=(225, 225, 225), width=2 if wide else 1)
    # 시작선
    dr.line(sd_poly(M, [(TL.entry_s, c - 0.28), (TL.entry_s, c + 0.28)], ox, oy), fill=(250, 250, 250), width=4 if wide else 2)


def draw_island(dr, M, ox, oy, t, wide=True):
    poly = sd_poly(M, TL.island_poly(t), ox, oy)
    dr.polygon(poly, fill=(120, 70, 30), outline=(255, 160, 60))
    if wide:
        s0 = TL.island_s + 0.5
        lab = "섬 (가상 장애물)" + (" + 반대쪽 차로 막음" if TL.L["fork_t"] and t >= TL.L["fork_t"] else "")
        u, v = M(s0, TL.c_d)
        dr.text((ox + u - dr.textlength(lab, font=F_S) / 2, oy + v), lab, font=F_S, fill=(255, 200, 140))


def car_sd_poly(car):
    s_, d_, a_ = car
    c, sn = math.cos(a_), math.sin(a_)
    return [(s_ + c * x - sn * y, d_ + sn * x + c * y) for x, y in [(0.26, 0.11), (0.26, -0.11), (-0.06, -0.11), (-0.06, 0.11)]]


def m_three(ctx):
    sg, t = ctx["sg"], ctx["t"]
    canvas, dr, col = mission_frame(ctx, ("Perception · 표지판 · 장애물", "Planning · 지도 위에서 경로 고르기", "Control · 고른 경로 따라가기"))
    fs = by_stamp(fsig, ctx["f"]["stamp"], 0.08)
    mine = cam_with_mission(canvas, dr, ctx, {"sign_A", "sign_B"}, col, det_src=fs or {"d": []})
    so = parse_so(latest(sobs, t)["v"])
    fdir, na, nb = so["fork"]
    if TL.L["fork_t"] and t >= TL.L["fork_t"]:
        fdir, (na, nb) = TL.L["fork_dir"], TL.L["fork_votes"]
        flab = f"→ 갈림길 {'왼쪽' if fdir == 'L' else '오른쪽'} 확정 (t = {TL.L['fork_t']:.1f} s)"
    else:
        flab = f"표지판 세는 중 (먼저 6표 되는 쪽)"
    inset_crop(canvas, dr, ctx, best(mine), "갈림길 표지판 (분류기 확인)", col, (f"표지판 A {na}표 · B {nb}표", flab))
    car = TL.car_sd(t)
    plan = TL.plan_at(t)
    # ② 확대 지도
    w2, h2 = PW - 20, CH - 12
    img, M, (s_lo, s_hi, d_lo, d_hi), _ = draw_follow(TL, t, (w2, h2), ctx["a"]["steer"])
    PX2, PY2 = PW + 10, HEAD + 6
    sub2 = to_pil(img)
    d2 = ImageDraw.Draw(sub2)
    ox, oy = 0, 0
    draw_lanes(d2, M, ox, oy, s_lo, s_hi, t)
    draw_island(d2, M, ox, oy, t)
    for k, gpath in enumerate(TL.ghosts):
        pts = [q for q in gpath if s_lo - 0.2 <= q[0] <= s_hi + 0.2]
        if len(pts) > 1:
            d2.line(sd_poly(M, pts, ox, oy), fill=C_GHOST, width=2)
    if len(TL.trail) > 1:
        d2.line(sd_poly(M, TL.trail[-400:], ox, oy), fill=C_TRAIL, width=3)
    if TL.cur_path:
        pts = [q for q in TL.cur_path if q[0] <= s_hi + 0.3]
        if len(pts) > 1:
            d2.line(sd_poly(M, pts, ox, oy), fill=C_PICK, width=6)
    if plan:
        for pa, pb, pd in plan["passes"]:
            if pb < s_lo or pa > s_hi:
                continue
            d2.line(sd_poly(M, [(max(pa, s_lo), pd), (min(pb, s_hi + 0.1), pd)], ox, oy), fill=(255, 255, 255), width=3)
            u, v = M(pa, pd)
            d2.ellipse([ox + u - 5, oy + v - 5, ox + u + 5, oy + v + 5], fill=(255, 255, 255))
    # 현재 스캔 라이다
    sc = latest(lidar, t)
    if abs(sc["t"] - t) < 0.3:
        for q in TL.scan_sd(sc):
            if s_lo < q[0] < s_hi and d_lo < q[1] < d_hi:
                u, v = M(q[0], q[1])
                d2.ellipse([ox + u - 2, oy + v - 2, ox + u + 2, oy + v + 2], fill=(200, 255, 120))
    # Pure Pursuit 목표점·예상 궤적 (명령 조향)
    cmd = latest(D["/ar/cmd/three_lane"], t)
    tgt = TL.target(car, TL.cur_path)
    k_cmd = math.tan(cmd["steer"]) / 0.20
    arc = []
    for j in range(31):
        sj = 0.9 * j / 30
        xa, ya = (sj, 0.0) if abs(k_cmd) < 1e-4 else (math.sin(k_cmd * sj) / k_cmd, (1 - math.cos(k_cmd * sj)) / k_cmd)
        B = TL.B(car)
        arc.append((B[0, 0] * xa + B[0, 1] * ya + B[0, 2], B[1, 0] * xa + B[1, 1] * ya + B[1, 2]))
    d2.line(sd_poly(M, arc, ox, oy), fill=C_ARC, width=3)
    d2.polygon(sd_poly(M, car_sd_poly(car), ox, oy), fill=(70, 76, 86), outline=WHITE)
    if tgt:
        u, v = M(*tgt)
        d2.ellipse([ox + u - 8, oy + v - 8, ox + u + 8, oy + v + 8], fill=C_TGT, outline=WHITE, width=2)
    for nm, off in (("L", LANE_W), ("C", 0.0), ("R", -LANE_W)):
        u, _ = M(s_hi, TL.c_d + off)
        d2.text((ox + u - 6, oy + 6), nm, font=F_L, fill=GREY)
    d2.rectangle([ox + 8, oy + h2 - 34, ox + 470, oy + h2 - 6], fill=(10, 10, 12))
    d2.text((ox + 14, oy + h2 - 32), "분홍 = 고른 경로 · 흰 막대 = 줄 옆 통과점 · 연두 = 라이다", font=F_S, fill=GREY)
    canvas.paste(sub2, (PX2, PY2))
    dr.rectangle([PX2, PY2, PX2 + w2, PY2 + h2], outline=(55, 60, 68))
    # ③ 전체 지도 + 판단 기록
    w3, h3 = 210, CH - 12
    img3, M3 = draw_overview(TL, t, (w3, h3))
    P3X, P3Y = 2 * PW + 10, HEAD + 6
    sub3 = to_pil(img3)
    d3 = ImageDraw.Draw(sub3)
    o3x, o3y = 0, 0
    draw_lanes(d3, M3, o3x, o3y, -0.6, 8.6, t, wide=False)
    draw_island(d3, M3, o3x, o3y, t, wide=False)
    if TL.cur_path:
        d3.line(sd_poly(M3, TL.cur_path, o3x, o3y), fill=C_PICK, width=3)
    if len(TL.trail) > 1:
        d3.line(sd_poly(M3, TL.trail, o3x, o3y), fill=C_TRAIL, width=2)
    d3.polygon(sd_poly(M3, car_sd_poly(car), o3x, o3y), fill=WHITE)
    canvas.paste(sub3, (P3X, P3Y))
    dr.rectangle([P3X, P3Y, P3X + w3, P3Y + h3], outline=(55, 60, 68))
    o3x, o3y = P3X, P3Y
    tx = o3x + w3 + 16
    dr.text((tx, HEAD + 12), "3차선 구간 전체 지도", font=F_L, fill=WHITE)
    if plan:
        lock = plan["lock"]
        dr.rounded_rectangle([tx, HEAD + 48, tx + 170, HEAD + 80], radius=8, fill=(col if lock else (60, 64, 72)))
        dr.text((tx + 12, HEAD + 52), "PATH LOCK" if lock else "다시 고르는 중", font=F_L, fill=(15, 15, 15) if lock else WHITE)
        dr.text((tx, HEAD + 96), f"앞 장애물 줄 {plan['rows']}개", font=F_M, fill=WHITE)
        dr.text((tx, HEAD + 126), f"견준 경로 {plan['total']}개", font=F_M, fill=WHITE)
        dr.text((tx, HEAD + 156), f"그중 안 닿는 것 {max(plan['clean'], 0)}개", font=F_M, fill=(120, 255, 160) if plan["clean"] > 0 else (255, 120, 100))
        dr.text((tx, HEAD + 186), f"고른 경로 비용 {plan['cost']:.1f}", font=F_M, fill=WHITE)
        if plan["hit"]:
            dr.text((tx, HEAD + 216), "닿거나 급한 경로뿐", font=F_M, fill=(255, 150, 100))
            dr.text((tx, HEAD + 242), "→ 가장 덜 닿는 쪽", font=F_M, fill=(255, 150, 100))
        dr.text((tx, HEAD + 276), "통과점 (s 구간, d)", font=F_S, fill=DIM)
        for k, (pa, pb, pd) in enumerate(plan["passes"][:6]):
            dr.text((tx, HEAD + 298 + k * 22), f"s {pa:.2f}~{pb:.2f}  d {pd:+.2f}", font=F_S, fill=GREY)
    else:
        dr.text((tx, HEAD + 60), "지도 축 정하는 중", font=F_M, fill=GREY)
    steer_gauge(dr, tx, HEAD + 470, cmd["steer"], 200, title=False)
    dr.text((tx, HEAD + 436), f"/ar/cmd/three_lane {cmd['v']:.2f} m/s", font=F_S, fill=GREY)
    info3(dr, [[("표지판은 크롭 분류기로 A/B 다시 확인", F_L, WHITE), ("검출: " + (", ".join(f"{n} {s_:.2f}" for n, s_, _ in mine) or "없음"), F_M, GREY)],
               [("카메라·라이다를 고정 지도에 쌓고 경로를 고른다", F_L, WHITE),
                ("줄마다 통과점 → 5차 곡선, 닿는 길이·여유로 비용", F_M, GREY)],
               [("고른 경로를 Pure Pursuit (Ld 0.4 m) 로 추종", F_L, WHITE), ("노랑 = 명령 조향의 예상 궤적, 분홍 점 = 목표점", F_M, GREY)]])
    return canvas, dr


def m_fork(ctx):
    sg, t = ctx["sg"], ctx["t"]
    canvas, dr, col = mission_frame(ctx, ("Perception · 갈림길", "Planning · 왼쪽 길 경로", "Control · 차선 추종"))
    cam_with_mission(canvas, dr, ctx, set(), col)
    so = parse_so(latest(sobs, t)["v"])
    fdir, na, nb = so["fork"]
    y0 = HEAD + 372
    dr.text((10, y0 - 8), "방향은 3차선 구간에서 이미 정함", font=F_S, fill=DIM)
    dr.rounded_rectangle([10, y0 + 14, 620, y0 + 164], radius=12, fill=(24, 34, 36), outline=col, width=2)
    dr.text((30, y0 + 30), f"표지판 A {na}표 · B {nb}표", font=F_XL, fill=WHITE)
    dr.text((30, y0 + 80), "→ " + {"L": "왼쪽", "R": "오른쪽"}.get(fdir, "?") + " 갈림길로", font=F_XXL, fill=col)
    bev, da, ll, sl = bev_layers(ctx["f"], ctx["seg"], BV)
    panel_plan_normal(canvas, dr, ctx["p"], bev, da, ll, sl, ctx["a"]["steer"])
    kpp = panel_ctrl_normal(canvas, dr, ctx["p"], bev, da, ctx["st"], ctx["a"]["steer"])
    info3(dr, [[("3차선 노드가 왼쪽 길로 데려다 놓음", F_L, WHITE), ("갈림길 안에서는 차선만 보면 된다", F_M, GREY)],
               [("경로 = DA 띠 무게중심 (평소와 같음)", F_L, WHITE), (f"신뢰도 {ctx['p']['conf']:.2f}" if ctx["p"] else "", F_M, GREY)],
               [("", F_L, WHITE)]])
    info_ctrl_pp(dr, kpp, ctx["a"]["steer"])
    return canvas, dr


def m_cones(ctx):
    sg, t = ctx["sg"], ctx["t"]
    canvas, dr, col = mission_frame(ctx, ("Perception · 라이다 점", "Planning · 콘 사이 가운데", "Control · Pure Pursuit"))
    cam_with_mission(canvas, dr, ctx, set(), col)
    mask_thumbs(canvas, dr, ctx["seg"])
    ox = lidar_view(canvas, dr, ctx, PW, 0.3)
    # 노란 상자 (cones.yaml points: x_max 1.2, y ±0.5)
    c = [BL.g2b(1.2, 0.5), BL.g2b(1.2, -0.5), BL.g2b(0.0, -0.5), BL.g2b(0.0, 0.5)]
    dr.polygon([(ox + u, HEAD + v) for u, v in c], outline=(255, 220, 60), width=3)
    pts = lidar_pts(t)
    inside = [(x, y) for x, y in pts if 0 < x < 1.2 and abs(y) < 0.5]
    for x, y in pts:
        if BL.x_min < x < BL.x_max and abs(y) < BL.y_half:
            u, v = BL.g2b(x, y)
            on = 0 < x < 1.2 and abs(y) < 0.5
            r = 4 if on else 2
            dr.ellipse([ox + u - r, HEAD + v - r, ox + u + r, HEAD + v + r], fill=(255, 255, 255) if on else (120, 125, 135))
    car(dr, ox, ctx["a"]["steer"], BL)
    dr.rectangle([PW + 10, HEAD + 6, 2 * PW - 10, HEAD + 40], fill=(10, 10, 12))
    dr.text((PW + 20, HEAD + 12), "노란 상자 = 라바콘 노드가 쓰는 범위", font=F_L, fill=(255, 220, 60))
    ox3 = lidar_view(canvas, dr, ctx, 2 * PW, 0.25)
    for x, y in inside:
        u, v = BL.g2b(x, y)
        dr.ellipse([ox3 + u - 3, HEAD + v - 3, ox3 + u + 3, HEAD + v + 3], fill=(230, 230, 230))
    cmd = latest(D["/ar/cmd/cones"], t)
    k_cmd = math.tan(cmd["steer"]) / 0.20
    dr.line(arc_points(k_cmd, 1.2, BL, ox3), fill=C_ARC, width=6)
    u0, v0 = BL.g2b(0, 0)
    r = 0.4 / BL.res
    for k in range(0, 360, 6):
        a0, a1 = math.radians(k), math.radians(k + 3)
        p0 = (ox3 + u0 + r * math.cos(a0), HEAD + v0 + r * math.sin(a0))
        p1 = (ox3 + u0 + r * math.cos(a1), HEAD + v0 + r * math.sin(a1))
        if all(HEAD < q[1] < HEAD + CH for q in (p0, p1)):
            dr.line([p0, p1], fill=(170, 175, 185), width=2)
    dr.text((ox3 + u0 + r * 0.7 + 6, HEAD + v0 - r * 0.7 - 20), "Ld 0.4 m", font=F_M, fill=(200, 205, 215))
    car(dr, ox3, cmd["steer"], BL)
    dr.rectangle([2 * PW + 10, HEAD + 6, 3 * PW - 10, HEAD + 40], fill=(10, 10, 12))
    dr.text((2 * PW + 20, HEAD + 12), "명령 조향으로 그린 예상 궤적", font=F_L, fill=C_ARC)
    info3(dr, [[("콘은 라이다로 본다 (카메라는 참고)", F_L, WHITE), (f"상자 안 라이다 점 {len(inside)}개", F_M, GREY)],
               [("점 → 덩어리(콘) → 마주보는 콘쌍의 가운데", F_L, WHITE), ("흰 점 = 상자 안, 회색 = 버린 점", F_M, GREY)],
               [(f"/ar/cmd/cones  {cmd['v']:.2f} m/s", F_L, WHITE), ("요(yaw)는 IMU 자이로 적분", F_M, GREY)]])
    steer_gauge(dr, 2 * PW + 360, IY + 46, cmd["steer"], 240, title=False)
    return canvas, dr


def m_light(ctx):
    sg, t = ctx["sg"], ctx["t"]
    canvas, dr, col = mission_frame(ctx, ("Perception · 신호등 · 불빛", "Planning · 초록인가?", "Control · 정지선 정지"))
    mine = cam_with_mission(canvas, dr, ctx, {"traffic_light", "light_green", "light_red", "light_yellow"}, col)
    body = best([b for b in mine if b[0] == "traffic_light"])
    go = t >= T_GO
    inset_crop(canvas, dr, ctx, body, "신호등 몸체 + 안의 불빛", col,
               ("몸체 상자 안 불빛만 센다", "(옆 광고 모니터의 원은 무시)"))
    t0, t1 = sg[1] - 0.5, T_END
    gr = [(tt, (green_ratio(tt)[0] or 0) * 100) for tt in np.arange(t0, t1, 0.1)]
    graph(dr, (PW + 10, HEAD + 6, 2 * PW - 10, HEAD + 360), t0, t1, t, [(gr, (110, 230, 110), 3, "최근 0.5 s 초록 비율")], 0, 100,
          yticks=(0, 50, 100), unit="%", hlines=((70, (255, 230, 120), "GO 문턱 70 %"),),
          vmarks=((T_GO, (110, 230, 110), "GO"),), title="초록불 판정 (traffic_light_node 규칙)")
    dr.rounded_rectangle([PW + 150, HEAD + 390, 2 * PW - 150, HEAD + 500], radius=16,
                         fill=((40, 140, 60) if go else (60, 64, 72)))
    lab = "GO" if go else "판정 중"
    dr.text((PW + PW / 2 - dr.textlength(lab, font=F_HUGE) / 2, HEAD + 405), lab, font=F_HUGE, fill=WHITE)
    graph(dr, (2 * PW + 10, HEAD + 6, 3 * PW - 10, HEAD + 400), t0, t1, t,
          [(series(D["/ar/speed_limit/traffic_light"], "v", t0, t1), C_CAP, 3, "정지선 상한"), *speed_lines(t0, t1)], 0, 0.8,
          yticks=(0, 0.2, 0.4, 0.6, 0.8), vmarks=((T_GO, (110, 230, 110), "GO"),), title="속도 [m/s]")
    st = ctx["st"]
    dr.text((2 * PW + 20, HEAD + 420), "차선 추종 상태", font=F_M, fill=GREY)
    dr.text((2 * PW + 20, HEAD + 450), MODE_KO.get(st["mode"], "?"), font=F_L, fill=((255, 120, 100) if st["mode"] == 4 else WHITE))
    if st["mode"] == 4:
        dr.text((2 * PW + 20, HEAD + 484), "차선 경로가 끊겨 멈춤", font=F_S, fill=GREY)
    r, n = green_ratio(t)
    info3(dr, [[("HybridNets 검출: 몸체 + 불빛 색", F_L, WHITE), ("검출: " + (", ".join(f"{n_} {s:.2f}" for n_, s, _ in mine) or "없음"), F_M, GREY)],
               [("초록 70 % 이상(창 8장 이상) → GO", F_L, WHITE), (f"지금 초록 {0 if r is None else r * 100:.0f} % / {n}장", F_M, GREY)],
               [("정지선 앞 감속 · GO 뒤 출발", F_L, WHITE), (f"실제 {abs(ctx['od']['v']):.2f} m/s", F_M, GREY)]])
    return canvas, dr


def m_park(ctx):
    canvas = Image.new("RGB", (W, H), BG)
    dr = ImageDraw.Draw(canvas)
    PV.render(canvas, dr, ctx, dict(HEAD=HEAD, CH=CH, PW=PW, IY=IY, INFO=INFO),
              dict(WHITE=WHITE, GREY=GREY, DIM=DIM, F_S=F_S, F_M=F_M, F_L=F_L, C_DA=C_DA, C_LL=C_LL, C_SL=C_SL, C_ARC=C_ARC,
                   C_SPEED=C_SPEED, C_CMD=C_CMD, header=header, put_alpha=put_alpha, to_pil=to_pil, data=data, graph=graph,
                   series=series, steer_gauge=steer_gauge, info3=info3))
    return canvas, dr


MISSION_RENDER = {5: m_bump, 6: m_slow, 3: m_ped, 7: m_three, 2: m_fork, 8: m_cones, 1: m_light, 4: m_park}


# ═════════ 프레임 준비 (경로 이어받기는 순서대로 미리) ═════════
def build_jobs():
    jobs, last = [], None
    for i, f in enumerate(IMGS):
        p = by_stamp(paths, f["stamp"], 0.04) or last
        last = p
        jobs.append((i, p))
    return jobs


def render_one(job):
    i, p = job
    f = IMGS[i]
    t = f["t"]
    ctx = dict(f=f, t=t, p=p, seg=np.load(data / "seg" / (Path(f["file"]).stem + ".npz")),
               det=by_stamp(dets, f["stamp"]), st=latest(stat, t + 0.08), a=latest(ack, t + 0.08), od=latest(odom, t),
               m=latest(ms, t), sg=seg_at(t))
    mid = ctx["sg"][0]
    if mid == 7 and TL is None or mid == 4 and PV is None or mid not in MISSION_RENDER:
        mid = 0
    if mid == 0:
        canvas = render_normal(ctx)
    else:
        canvas, dr = MISSION_RENDER[mid](ctx)
        footer(dr, t, ctx["m"], abs(ctx["od"]["v"]), MIS[mid]["ko"])
    canvas.save(out / f"raw_{i:05d}.png")
    return i


def is_m7(i):
    return TL is not None and seg_at(IMGS[i]["t"])[0] == 7


def run_m7(jobs, render_set=None):
    """3차선 프레임: 지도를 쌓아야 하므로 이 프로세스에서 순서대로."""
    for j in jobs:
        i = j[0]
        if not is_m7(i):
            continue
        TL.step(IMGS[i]["t"], cv2.imread(str(data / IMGS[i]["file"])))
        if render_set is None or i in render_set:
            render_one(j)


if __name__ == "__main__":
    only = sys.argv[4] if len(sys.argv) > 4 else None
    jobs = build_jobs()
    all_jobs = jobs
    if only == "meta":   # 프레임은 그대로 두고 segs.json 만
        jobs = []
    elif only and only.startswith("range:"):
        a_, b_ = map(float, only[6:].split(","))
        jobs = [j for j in jobs if a_ <= IMGS[j[0]]["t"] <= b_]
        with Pool(WORKERS) as pool:
            list(pool.imap_unordered(render_one, [j for j in jobs if not is_m7(j[0])], chunksize=8))
        run_m7(all_jobs, {j[0] for j in jobs})
        print("range done", len(jobs))
        sys.exit()
    if only and only != "meta":   # 미리보기: "t1,t2,..." 초
        ts_ = [float(x) for x in only.split(",")]
        jobs = [min(jobs, key=lambda j: abs(IMGS[j[0]]["t"] - tt)) for tt in ts_]
        for j in jobs:
            if not is_m7(j[0]):
                render_one(j)
        run_m7(all_jobs, {j[0] for j in jobs})
        print("preview", [j[0] for j in jobs])
        sys.exit()
    if jobs:
      with Pool(WORKERS) as pool:
        for k, _ in enumerate(pool.imap_unordered(render_one, [j for j in jobs if not is_m7(j[0])], chunksize=8)):
            if k % 200 == 0:
                print("frame", k, flush=True)
        run_m7(jobs)
    summ = dict(name=BAG_NAME, dur=IMGS[-1]["t"], last_mode=stat[-1]["mode"] if stat else None,
                park=(PV.summary() if PV else None), last_mid=SEGS[-1][0],
                t_cut=((PV.t_done + 2.5) if PV and PV.t_done is not None else None))
    json.dump({"segs": SEGS, "times": [f["t"] for f in IMGS], "summary": summ}, open(out / "segs.json", "w"))
    print("done", len(jobs))
