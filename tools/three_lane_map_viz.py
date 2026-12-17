#!/usr/bin/env python3
"""미션 7(3차선) bag 지도 영상: 왼쪽 = 입력 카메라 영상, 오른쪽 = 위에서 본 지도. 차에는 아무것도 보내지 않는다.

bag 에 녹화된 것만 그린다 (다시 추론·계산하지 않는다. 노드를 띄우지 않고 GPU 도 쓰지 않는다):
  경로·경로 후보·장애물 상자·섬·표지판 쌓임·라이다 점·차 위치 = 3차선 노드의 분석용 출력 /ar/static_obstacle/viz_geom
    (주행 때 차가 실제로 한 판단. 11-19 부터 녹화된다),
  카메라 영상, 표지판 검출(/ar/perception/fork_signs), 상태 글(/ar/static_obstacle/status), 조향(/limo/ack_cmd) = 녹화된 그대로.
  바닥 그림만 이 도구가 만든다: 녹화된 카메라 영상을 녹화된 바닥 변환(viz_geom 안의 bev)으로 펴서 이어 붙인 것.
viz_geom 이 없는 옛 bag 은 그릴 수 없다 (그때 판단이 남아 있지 않다. 다시 계산하면 실제와 다르게 고를 수 있어 하지 않는다:
  arall_1119_105254 를 다시 돌렸더니 첫 장애물에서 실제와 반대쪽을 골랐다). DA·차선 마스크는 bag 에 없으므로 그것을 보려면
  three_lane_viz.py (인지를 다시 돌린다).

  실행: source ~/autorace2026/install/setup.bash
        python3 tools/three_lane_map_viz.py ~/bags/ar7_1119_... [--pre 3] [--post 2] [-o out.mp4]

결과: <bag>_3lane_map.mp4 (bag 폴더 옆)
화면: 왼쪽 위 = 입력 카메라 영상 (+ 녹화된 갈림길 표지판 검출 상자), 왼쪽 아래 = 3차선 구간 전체 지도 + 상태 글 (표지판 쌓임 포함),
      오른쪽 = 차를 따라가는 확대 지도 (도로 방향이 위).
지도: 바닥 = 카메라 영상을 바닥에 펴서 이어 붙인 것 (지나가며 채워진다),
      노란 점 = 라이다가 찍은 점 (쌓임), 연두 점 = 지금 스캔의 라이다 점, 빨간 상자 = 확정한 장애물, 회색 상자 = 확인 중,
      초록·빨강 가는 선 = 이번 계획에서 견준 경로 후보 (빨강 = 닿는 것), 흰 점 = 통과점 후보,
      노랑 = 갈림길 표지판 (하늘색 점선 = 카메라가 본 방향, 고리 = 라이다 후보가 쌓이는 중, 채운 원 = 확정), 회색 점선 = 표지판으로 바로잡기 전 중심선,
      분홍 굵은 선 = 지금 고른 경로, 번호 붙은 옅은 선 = 바뀌기 전 경로 (옆으로 8cm 넘게 바뀔 때마다 하나씩 남는다. 최근 5개만 또렷하게),
      하늘색 = 차가 지나온 길, 주황 = 섬(갈림길 가운데, 가상 장애물).
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import three_lane_viz as base  # noqa: E402

GEOM_TOPIC = "/ar/static_obstacle/viz_geom"
W, H = 1920, 1080
HALF = W // 2
PPM = 250.0            # 지도 원본 해상도 [px/m]
DH = 1.6               # 지도 좌우 반폭 [m]
FOLLOW_PPM = 300.0     # 오른쪽 확대 지도 [px/m]
CAM_Y, CAM_H = 36, 540
GHOST_COLORS = [(255, 200, 80), (120, 220, 120), (90, 170, 255), (220, 140, 255), (120, 230, 230), (190, 190, 110)]

# ── 지도 ─────────────────────────────────────────────────────────────

class MapCanvas:
    """고정 계획 좌표(s = 도로 방향, d = 왼쪽 +) 지도. row 0 = 먼 쪽(s1), col 0 = 왼쪽(+DH)."""

    def __init__(self, s0, s1):
        self.s0, self.s1 = s0, s1
        self.w, self.h = int(round(2 * DH * PPM)), int(round((s1 - s0) * PPM))
        self.mosaic = np.full((self.h, self.w, 3), 26, np.uint8)
        self.best = np.full((self.h, self.w), np.inf, np.float32)   # 그 칸을 가장 가까이서 본 거리
        self.hits = np.zeros((self.h, self.w), np.uint8)            # 라이다 점이 찍힌 횟수
        self.C = np.array([[0.0, -PPM, DH * PPM], [-PPM, 0.0, s1 * PPM], [0.0, 0.0, 1.0]])
        rr, cc = np.mgrid[0:self.h, 0:self.w].astype(np.float32)
        self.grid_s, self.grid_d = s1 - rr / PPM, DH - cc / PPM

    def px(self, s, d):
        return int(round((DH - d) * PPM)), int(round((self.s1 - s) * PPM))

    def pts(self, sd):
        return np.array([self.px(s, d) for s, d in sd], np.int32).reshape(-1, 1, 2)

    def add_camera(self, img, A, G, car):
        """카메라 영상을 바닥에 펴서 붙인다. 같은 칸은 더 가까이서 본 것이 이긴다 (멀수록 늘어져 흐리다)."""
        s, d, a = car
        B = np.array([[np.cos(a), -np.sin(a), s], [np.sin(a), np.cos(a), d], [0.0, 0.0, 1.0]])
        CB = self.C @ B
        roi = np.array([[0.30, 0.75], [1.9, 1.1], [1.9, -1.1], [0.30, -0.75]])
        poly = (CB @ np.c_[roi, np.ones(4)].T).T
        poly = (poly[:, :2] / poly[:, 2:]).astype(np.int32)
        x0, y0 = np.maximum(poly.min(0) - 2, 0)
        x1, y1 = np.minimum(poly.max(0) + 2, [self.w, self.h])
        if x1 <= x0 or y1 <= y0:
            return
        T = np.array([[1.0, 0.0, -x0], [0.0, 1.0, -y0], [0.0, 0.0, 1.0]])
        Hm = T @ CB @ G @ A
        size = (int(x1 - x0), int(y1 - y0))
        warped = cv2.warpPerspective(img, Hm, size, flags=cv2.INTER_LINEAR)
        inside = cv2.warpPerspective(np.full(img.shape[:2], 255, np.uint8), Hm, size, flags=cv2.INTER_NEAREST)
        mask = np.zeros(size[::-1], np.uint8)
        cv2.fillPoly(mask, [(poly - [x0, y0]).reshape(-1, 1, 2)], 255)
        dist = np.hypot(self.grid_s[y0:y1, x0:x1] - s, self.grid_d[y0:y1, x0:x1] - d)
        best = self.best[y0:y1, x0:x1]
        take = (mask > 0) & (inside > 0) & (dist < best - 0.02)
        self.mosaic[y0:y1, x0:x1][take] = warped[take]
        best[take] = dist[take]

    def add_lidar(self, pts_base, car):
        if not len(pts_base):
            return
        s, d, a = car
        p = np.asarray(pts_base)
        ps = s + np.cos(a) * p[:, 0] - np.sin(a) * p[:, 1]
        pd = d + np.sin(a) * p[:, 0] + np.cos(a) * p[:, 1]
        c = np.round((DH - pd) * PPM).astype(int)
        r = np.round((self.s1 - ps) * PPM).astype(int)
        ok = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        frame = np.zeros_like(self.hits)
        frame[r[ok], c[ok]] = 1
        self.hits = cv2.add(self.hits, cv2.dilate(frame, np.ones((3, 3), np.uint8)))


def half_road(cfg, s):
    full = 0.5 * cfg["lane_count"] * cfg["lane_width"]
    if cfg["entry_s"] > 0.0:
        u = s - cfg["entry_s"]
        if u < 0.0:
            return cfg["entry_half"]
        if u < cfg["taper_s1"]:
            if u < cfg["taper_s0"]:
                return cfg["entry_half"]
            return cfg["entry_half"] + (full - cfg["entry_half"]) * (u - cfg["taper_s0"]) / (cfg["taper_s1"] - cfg["taper_s0"])
    return full


def path_changed(old, new, tol=0.08):
    """두 경로 (s, d 배열)가 겹치는 구간에서 옆으로 tol 넘게 다르면 바뀐 것."""
    lo, hi = max(old[0, 0], new[0, 0]), min(old[-1, 0], new[-1, 0])
    if hi - lo < 0.15:
        return False
    s = np.arange(lo, hi, 0.05)
    return float(np.max(np.abs(np.interp(s, old[:, 0], old[:, 1]) - np.interp(s, new[:, 0], new[:, 1])))) > tol


def dashed(img, mc, sd, col, thick=2, on=4):
    """(s, d) 점들을 따라 점선."""
    sd = list(sd)
    for i in range(0, len(sd) - 1, 2 * on):
        cv2.polylines(img, [mc.pts(sd[i:i + on + 1])], False, col, thick, cv2.LINE_AA)


def draw_map(mc, g, cfg, car, trail, ghosts, cur_path, n_path):
    """지도 원본 해상도 그림 한 장."""
    img = (mc.mosaic * 0.8).astype(np.uint8)
    # 라이다 점 (두 번 넘게 찍힌 칸)
    img[mc.hits >= 2] = (60, 230, 255)
    if g and car is not None:   # 이번 스캔의 라이다 점 (카메라 바닥 그림과 맞는지 보는 용도)
        s, d, a = car
        for x, y in g["pts"]:
            cv2.circle(img, mc.px(s + np.cos(a) * x - np.sin(a) * y, d + np.sin(a) * x + np.cos(a) * y), 4, (80, 255, 120),
                       cv2.FILLED, cv2.LINE_AA)
    if g:
        cfg = g.get("cfg", cfg)   # 섬 위치는 그때그때 값 (표지판으로 다시 잡히면 옮겨진다)
    center = g.get("center") if g else None
    sign = g.get("sign") if g else None
    if center:
        if g.get("center0") and sign and sign["anch"]:   # 표지판으로 바로잡기 전 중심선·섬 시작
            c0 = g["center0"]
            ss0 = np.arange(mc.s0, mc.s1, 0.05)
            dashed(img, mc, zip(ss0, c0[0] * ss0 + c0[1]), (150, 150, 150), 2)
            dr = c0[0] * sign["ref"] + c0[1]
            cv2.line(img, mc.px(sign["ref"], dr + 0.45), mc.px(sign["ref"], dr - 0.45), (150, 150, 150), 2, cv2.LINE_AA)
        ss = np.arange(mc.s0, mc.s1, 0.05)
        dc = center[0] * ss + center[1]
        hr = np.array([half_road(cfg, s) for s in ss])
        for side in (1, -1):   # 도로 끝 (노드가 믿는 위치)
            cv2.polylines(img, [mc.pts(zip(ss, dc + side * hr))], False, (255, 255, 255), 2, cv2.LINE_AA)
        if cfg["island_s"] > 0.0:   # 섬
            w, s_i, tip = cfg["lane_width"], cfg["island_s"], max(0.0, cfg["island_tip_len"])
            c_i = center[0] * s_i + center[1]
            fork = g.get("fork", 0)
            left = c_i + w / 2 + (w if fork < 0 else 0.0)
            right = c_i - w / 2 - (w if fork > 0 else 0.0)
            poly = [(s_i, c_i), (s_i + tip, left), (mc.s1, left), (mc.s1, right), (s_i + tip, right)]
            ov = img.copy()
            cv2.fillPoly(ov, [mc.pts(poly)], (0, 140, 255))
            img = cv2.addWeighted(ov, 0.35, img, 0.65, 0)
            cv2.polylines(img, [mc.pts(poly)], True, (0, 140, 255), 3, cv2.LINE_AA)
    # 지나온 길
    if len(trail) >= 2:
        cv2.polylines(img, [mc.pts(trail)], False, (255, 220, 60), 3, cv2.LINE_AA)
    # 바뀌기 전 경로들
    for k, (_, p) in enumerate(ghosts):
        col = GHOST_COLORS[k % len(GHOST_COLORS)]
        if k < len(ghosts) - 5:   # 오래된 것은 가늘고 어둡게 (최근 5개만 또렷하게)
            cv2.polylines(img, [mc.pts(p)], False, tuple(int(c * 0.55) for c in col), 1, cv2.LINE_AA)
            continue
        cv2.polylines(img, [mc.pts(p)], False, col, 3, cv2.LINE_AA)
        x, y = mc.px(p[0, 0], p[0, 1])
        cv2.circle(img, (x, y), 15, col, cv2.FILLED)
        cv2.putText(img, str(k + 1), (x - (7 if k < 9 else 13), y + 7), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 2, cv2.LINE_AA)
    # 장애물 상자
    for b in (g["boxes"] if g else []):
        poly = mc.pts([(b[0], b[2]), (b[1], b[2]), (b[1], b[3]), (b[0], b[3])])
        if b[4]:
            cv2.polylines(img, [poly], True, (0, 0, 0), 7, cv2.LINE_AA)
            cv2.polylines(img, [poly], True, (40, 40, 255), 4, cv2.LINE_AA)
        else:
            cv2.polylines(img, [poly], True, (170, 170, 170), 2, cv2.LINE_AA)
    # 경로 후보: 이번 계획에서 견준 구간들 (초록 = 안 닿음, 빨강 = 닿거나 줄 옆에서 못 끝남), 흰 점 = 통과점 후보
    cands = g.get("cands") if g and g.get("plan") else None
    if cands:
        ov = img.copy()
        for sg in sorted(cands["segs"], key=lambda e: -e["b"]):
            cv2.polylines(ov, [mc.pts(sg["p"])], False, (70, 70, 235) if sg["b"] > 0 else (110, 235, 110), 2, cv2.LINE_AA)
        img = cv2.addWeighted(ov, 0.6, img, 0.4, 0)
        for sa, sb, d in cands["nodes"]:
            cv2.circle(img, mc.px(0.5 * (sa + sb), d), 5, (255, 255, 255), cv2.FILLED, cv2.LINE_AA)
            cv2.circle(img, mc.px(0.5 * (sa + sb), d), 5, (0, 0, 0), 1, cv2.LINE_AA)
    # 표지판: 카메라가 본 방향(점선), 라이다 후보 덩어리(스캔이 쌓일수록 고리가 늘어남), 확정한 자리
    if sign:
        if sign.get("ray"):
            rs, rd, rdir = sign["ray"]
            ll = np.arange(0.0, 4.0, 0.05)
            dashed(img, mc, zip(rs + ll * np.cos(rdir), rd + ll * np.sin(rdir)), (255, 255, 0), 2, 3)
        if sign.get("cand") and not sign["anch"]:
            x, y = mc.px(*sign["cand"])
            for k in range(min(sign["scans"], sign["min"])):
                cv2.circle(img, (x, y), 12 + 8 * k, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(img, f"{sign['scans']}/{sign['min']}" + (" cam" if sign["cam"] else ""), (x + 40, y + 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
        if sign.get("sgn"):
            x, y = mc.px(*sign["sgn"])
            cv2.circle(img, (x, y), 16, (0, 0, 0), cv2.FILLED, cv2.LINE_AA)
            cv2.circle(img, (x, y), 13, (0, 255, 255), cv2.FILLED, cv2.LINE_AA)
            cv2.putText(img, f"SIGN {sign['shift']:+.2f} m", (x + 24, y + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2,
                        cv2.LINE_AA)
    # 지금 경로와 통과점
    if cur_path is not None:
        cv2.polylines(img, [mc.pts(cur_path)], False, (0, 0, 0), 9, cv2.LINE_AA)
        cv2.polylines(img, [mc.pts(cur_path)], False, (255, 0, 255), 5, cv2.LINE_AA)
        for s0, s1, d in g["plan"]["pass"]:
            cv2.drawMarker(img, mc.px(0.5 * (s0 + s1), d), (255, 255, 255), cv2.MARKER_DIAMOND, 22, 3)
        x, y = mc.px(cur_path[0, 0], cur_path[0, 1])
        cv2.circle(img, (x, y), 15, (255, 0, 255), cv2.FILLED)
        cv2.putText(img, str(n_path), (x - (7 if n_path < 10 else 13), y + 7), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                    (255, 255, 255), 2, cv2.LINE_AA)
    # 차
    if car is not None:
        s, d, a = car
        body = [(cfg["body_front"], cfg["half_width"]), (cfg["body_front"], -cfg["half_width"]),
                (-cfg["body_rear"], -cfg["half_width"]), (-cfg["body_rear"], cfg["half_width"])]
        poly = mc.pts([(s + np.cos(a) * x - np.sin(a) * y, d + np.sin(a) * x + np.cos(a) * y) for x, y in body])
        cv2.fillPoly(img, [poly], (255, 220, 60))
        cv2.polylines(img, [poly], True, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.line(img, mc.px(s, d), mc.px(s + 0.26 * np.cos(a), d + 0.26 * np.sin(a)), (0, 0, 0), 3, cv2.LINE_AA)
    return img


def compose(bag, got, rec, win, out_path, fps=10.0):
    tx = base.Text()
    t0, t1, t_in, t_out = win
    geom = sorted((g for g in got["geom"]), key=lambda g: g["t"])
    framed = [g for g in geom if "frame" in g]
    bevs = [g["bev"] for g in geom if "bev" in g]
    if not framed or not bevs:
        raise SystemExit("녹화된 판단에 계획 좌표(Frenet)나 바닥 변환(bev)이 없습니다: 3차선 노드가 차선을 잡기 전에 끝난 주행")
    ox, oy, th = framed[-1]["frame"]
    cfg = framed[-1]["cfg"]
    gt = np.array([g["t"] for g in geom])
    px, py = np.array([g["pose"][0] for g in geom]) - ox, np.array([g["pose"][1] for g in geom]) - oy
    car_s, car_d = px * np.cos(th) + py * np.sin(th), -px * np.sin(th) + py * np.cos(th)
    car_a = np.unwrap(np.array([g["pose"][2] for g in geom]) - th)
    car_a -= 2 * np.pi * np.round(car_a[len(car_a) // 2] / (2 * np.pi))

    def car_at(t):
        return float(np.interp(t, gt, car_s)), float(np.interp(t, gt, car_d)), float(np.interp(t, gt, car_a))

    in_win = (gt >= t0) & (gt <= t1)
    s_lo = float(car_s[in_win].min()) - 0.8
    s_hi = max(float(car_s[in_win].max()) + 2.2, cfg["island_s"] + 0.9 if cfg["island_s"] > 0 else 0.0)
    s_hi = min(s_hi, s_lo + 14.0)
    mc = MapCanvas(s_lo, s_hi)

    bev = bevs[-1]
    G = np.array(bev["ground_h"]).reshape(3, 3)
    cams = [(t, m) for t, m in rec["/camera/color/image_raw/compressed"] if t0 - 0.5 <= t <= t1]
    ack = [(t, m.speed, m.steering_angle) for t, m in rec["/limo/ack_cmd"]]
    status = sorted(got["status"], key=lambda e: e[0])
    name = os.path.basename(os.path.normpath(bag))

    # 왼쪽 아래 전체 지도 크기 (도로 방향이 오른쪽)
    ov_scale = min(HALF / mc.h, 200.0 / mc.w)   # 글 자리를 남기려고 높이 200 px 까지만
    ov_w, ov_h = int(round(mc.h * ov_scale)), int(round(mc.w * ov_scale))
    ov_x = (HALF - ov_w) // 2
    ov_y = CAM_Y + CAM_H + 30
    txt_y = ov_y + ov_h + 8

    # 바뀌지 않는 글 (범례·설명)
    static = np.full((H, W, 3), 18, np.uint8)
    tx.put(static, (10, CAM_Y + CAM_H + 4), "3차선 구간 전체 지도 (오른쪽이 진행 방향, 흰 테두리 = 오른쪽 확대 범위)", 15, (170, 170, 170))
    leg_y = H - 102
    for k, (col, label) in enumerate([((255, 0, 255), "지금 고른 경로"), ((120, 220, 120), "바뀌기 전 경로 (번호 = 순서)"),
                                      ((40, 40, 255), "확정한 장애물"), ((170, 170, 170), "확인 중인 장애물"),
                                      ((60, 230, 255), "라이다가 찍은 점"), ((255, 220, 60), "차·지나온 길"),
                                      ((0, 140, 255), "섬 (갈림길 가운데)"), ((255, 255, 255), "도로 끝·통과점 후보"),
                                      ((110, 235, 110), "경로 후보 (안 닿음)"), ((70, 70, 235), "경로 후보 (닿음)"),
                                      ((80, 255, 120), "지금 스캔 라이다 점"), ((0, 255, 255), "표지판 (라이다·카메라 방향)")]):
        x, y = 12 + (k % 4) * 236, leg_y + (k // 4) * 24
        cv2.rectangle(static, (x, y + 4), (x + 22, y + 16), col, cv2.FILLED)
        tx.put(static, (x + 28, y), label, 15, (220, 220, 220))
    tx.put(static, (12, H - 26), "경로·후보·장애물·표지판 = 주행 때 차가 실제로 판단한 것 (bag 에 녹화된 그대로)", 15, (150, 150, 150))
    tx.put(static, (HALF + 12, 6), "위에서 본 지도 (위가 진행 방향, 차를 따라감)", 18, (255, 255, 255))

    vw = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    ci = gi = 0
    last_cam_t = -1.0
    cam_img = None
    A = None
    trail, ghosts, events = [], [], []
    cur_path, cur_g, n_path = None, None, 0
    n = 0
    for k in range(int((t1 - t0) * fps) + 1):
        t = t0 + k / fps
        # 카메라: 바닥 지도에 붙이고, 가장 최근 것을 왼쪽에 보여 준다
        while ci < len(cams) and cams[ci][0] <= t:
            tc, m = cams[ci]
            ci += 1
            if tc - last_cam_t < 0.09 and ci < len(cams) and cams[ci][0] <= t:
                continue
            cam_img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
            if A is None:
                sc = bev["mask_w"] / cam_img.shape[1]
                nh = int(round(cam_img.shape[0] * sc))
                top = (nh - bev["mask_h"]) // 2 if nh >= bev["mask_h"] else -((bev["mask_h"] - nh) // 2)
                A = np.array([[sc, 0.0, 0.0], [0.0, sc, -top], [0.0, 0.0, 1.0]])
            if gt[0] <= tc <= gt[-1]:
                mc.add_camera(cam_img, A, G, car_at(tc))
                last_cam_t = tc
        # 3차선 노드 출력: 라이다 점을 쌓고, 경로가 바뀌었는지 본다
        while gi < len(geom) and geom[gi]["t"] <= t:
            g = geom[gi]
            car = (car_s[gi], car_d[gi], car_a[gi])
            gi += 1
            if g["t"] < t0 - 0.5:
                continue
            trail.append(car[:2])
            mc.add_lidar(g["pts"], car)
            plan = g.get("plan")
            new = np.array(plan["path"]) if plan and plan["ok"] and len(plan["path"]) >= 2 else None
            if new is not None:
                if cur_path is None:
                    n_path += 1
                    events.append((g["t"], n_path))
                elif path_changed(cur_path, new):
                    ghosts.append((g["t"], cur_path))
                    n_path += 1
                    events.append((g["t"], n_path))
                cur_path = new
            cur_g = g
        car = car_at(t) if gt[0] <= t <= gt[-1] else None
        full = draw_map(mc, cur_g, cfg, car, trail, ghosts, cur_path if cur_g and cur_g.get("plan") and cur_g["plan"]["ok"] else None,
                        n_path)

        frame = static.copy()
        # 오른쪽: 차를 따라가는 확대 지도 (차는 아래에서 22 % 높이)
        kf = FOLLOW_PPM / PPM
        cx, cy = mc.px(car[0] if car else car_s[0], 0.0)
        M = np.array([[kf, 0.0, HALF / 2 - kf * cx], [0.0, kf, (H - 36) * 0.78 - kf * cy]])
        frame[36:, HALF:] = cv2.warpAffine(full, M, (HALF, H - 36), flags=cv2.INTER_LINEAR, borderValue=(18, 18, 18))
        # 왼쪽 아래: 전체 지도. 확대 범위 테두리
        x_l, x_r = cx - HALF / 2 / kf, cx + HALF / 2 / kf
        y_t, y_b = cy - (H - 36) * 0.78 / kf, cy + (H - 36) * 0.22 / kf
        cv2.rectangle(full, (int(max(x_l, 0)), int(max(y_t, 0))), (int(min(x_r, mc.w - 1)), int(min(y_b, mc.h - 1))),
                      (255, 255, 255), 5)
        over = cv2.resize(cv2.rotate(full, cv2.ROTATE_90_CLOCKWISE), (ov_w, ov_h), interpolation=cv2.INTER_AREA)
        frame[ov_y:ov_y + ov_h, ov_x:ov_x + ov_w] = over
        # 왼쪽 위: 입력 카메라 영상
        if cam_img is not None:
            sc = min(HALF / cam_img.shape[1], CAM_H / cam_img.shape[0])
            small = cv2.resize(cam_img, (int(cam_img.shape[1] * sc), int(cam_img.shape[0] * sc)), interpolation=cv2.INTER_AREA)
            x0 = (HALF - small.shape[1]) // 2
            det = base.latest(rec.get("/ar/perception/fork_signs", []), t)
            if det and t - det[0] < 0.3 and det[1].image_width > 0:   # 갈림길 표지판 검출 (녹화된 것)
                k = small.shape[1] / det[1].image_width
                for dd in det[1].detections:
                    if dd.class_name not in ("sign_A", "sign_B"):
                        continue
                    cv2.rectangle(small, (int(dd.x1 * k), int(dd.y1 * k)), (int(dd.x2 * k), int(dd.y2 * k)), (0, 255, 255), 2)
                    cv2.putText(small, f"{dd.class_name[-1]} {dd.score:.2f}", (int(dd.x1 * k), max(14, int(dd.y1 * k) - 6)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
            frame[CAM_Y:CAM_Y + small.shape[0], x0:x0 + small.shape[1]] = small
        cv2.line(frame, (HALF, 0), (HALF, H), (90, 90, 90), 2)

        # 바뀌는 글
        mission = base.latest(rec["/ar/mission_state"], t)
        mid = mission[1].mission_id if mission else 0
        head = frame[0:CAM_Y, :HALF]
        tx.put(head, (10, 6), f"{name}   입력 카메라 영상   bag {t - rec['/ar/mission_state'][0][0]:.1f} s   "
               f"{base.MISSION_NAME.get(mid, mid)}" + (f" (구간 {t - t_in:.1f} s)" if mid == 7 else ""), 18, (255, 255, 255))
        panel = frame[txt_y:leg_y - 6, :HALF]
        a = base.latest(ack, t)
        st = base.latest(status, t)
        plan_txt = st[1].split(" | ")[-1] if st and ("PATH" in st[1] or "STOP" in st[1]) else "경로 없음 (아직 계산 전)"
        boxes = cur_g["boxes"] if cur_g else []
        y = tx.put(panel, (12, 0), "실제 차: " + (f"속도 {a[1]:.2f} m/s, 조향 {a[2]:+.2f} rad" if a else "-") +
                   f"   |   장애물 상자 {sum(1 for b in boxes if b[4])}개 확정, {sum(1 for b in boxes if not b[4])}개 확인 중", 16,
                   (230, 230, 230))
        ev = "  ".join(f"{i}번 {te - t_in:+.1f}s" for te, i in events[-7:])
        y = tx.put(panel, (12, y), f"경로를 새로 고른 횟수 {n_path}번" + (f"   ({ev})" if ev else ""), 16, (255, 120, 255))
        for line in tx.wrap(plan_txt, 14, HALF - 24)[:2]:
            y = tx.put(panel, (12, y), line, 14, (170, 170, 170))
        sg = cur_g.get("sign") if cur_g else None
        if sg:
            def bar(n, need):
                n = min(n, need)
                return "■" * n + "□" * (need - n)
            fk = cur_g.get("fork", 0)
            y = tx.put(panel, (12, y), f"갈림길 표지판 쌓임 (카메라):  왼쪽 {bar(sg['l'], sg['need'])} {sg['l']}/{sg['need']}    "
                       f"오른쪽 {bar(sg['r'], sg['need'])} {sg['r']}/{sg['need']}    방향: "
                       + ("왼쪽 확정" if fk > 0 else "오른쪽 확정" if fk < 0 else "아직 모름"), 16, (0, 255, 255))
            if sg["anch"]:
                s2 = f"확정 → 섬 위치를 앞뒤로 {sg['shift']:+.2f} m 다시 잡음"
            elif sg["scans"] > 0:
                s2 = f"후보 {bar(sg['scans'], sg['min'])} {sg['scans']}/{sg['min']} 스캔, 카메라가 같은 방향에서 봄: {'예' if sg['cam'] else '아니오'}"
            else:
                s2 = "후보 없음 (도면 거리대로)"
            y = tx.put(panel, (12, y), "섬 표지판 쌓임 (라이다):  " + s2, 16, (0, 255, 255))
        vw.write(frame)
        n += 1
    vw.release()
    return n, n_path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--pre", type=float, default=3.0, help="미션 7 시작 전 몇 초부터")
    ap.add_argument("--post", type=float, default=2.0, help="미션 7 끝 뒤 몇 초까지")
    ap.add_argument("-o", "--out", default="")
    a = ap.parse_args()
    bag = os.path.abspath(os.path.expanduser(a.bag)).rstrip("/")
    out = a.out or bag + "_3lane_map.mp4"
    rec = base.read_bag(bag, ["/camera/color/image_raw/compressed", "/limo/ack_cmd", "/ar/mission_state",
                              "/ar/perception/fork_signs", GEOM_TOPIC, "/ar/static_obstacle/status"])
    if not rec[GEOM_TOPIC]:
        raise SystemExit(f"이 bag 에는 3차선 노드의 판단 기록({GEOM_TOPIC})이 없습니다.\n"
                         "11-19 이후 코드로 녹화한 bag (gorec / rec) 만 그릴 수 있습니다. 다시 계산해서 그리지는 않습니다.")
    win = base.mission7_window(rec["/ar/mission_state"], a.pre, a.post)
    got = {"geom": [json.loads(m.data) for _, m in rec[GEOM_TOPIC]],
           "status": [(t, m.data) for t, m in rec["/ar/static_obstacle/status"]]}
    print(f"bag 에 녹화된 판단 {len(got['geom'])}개", flush=True)
    n, n_path = compose(bag, got, rec, win, out)
    print(f"영상: {out} ({n} 프레임, 경로를 새로 고른 횟수 {n_path})")


if __name__ == "__main__":
    sys.exit(main())
