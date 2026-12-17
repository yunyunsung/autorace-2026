#!/usr/bin/env python3
"""ar_lane_planner 테스트 기준값 생성. 옛 Python 경로 생성(autorace_control/lane.py)을 정답으로 쓴다.

합성 DA 마스크(PNG)와 그 마스크에 대한 Python 결과(reference_cases.hpp)를 test/data 에 만든다.
  python3 ar_lane_planner/test/make_fixtures.py
"""
import math
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "autorace_control"))
from autorace_control.geometry import BEV, Pose2D, mask_intrinsics, pinhole_ground_homography  # noqa: E402
from autorace_control.lane import LaneEstimator  # noqa: E402

cfg = yaml.safe_load(open(os.path.join(HERE, "..", "config", "lane_planner.yaml")))["/**"]["ros__parameters"]
# 카메라 장착값은 공통 파일 (#28)
cfg.update(yaml.safe_load(open(os.path.join(REPO, "ar_bringup", "config", "vehicle.yaml")))["/**"]["ros__parameters"])
K = (902.07, 902.07, 648.33, 317.78, 1280, 720)       # LIMO Dabai DC1 1280x720 실측
W_IMG, H_IMG = 640, 360
fx, fy, cx, cy = mask_intrinsics(K, W_IMG, H_IMG)
H = pinhole_ground_homography(fx, fy, cx, cy, cfg["cam_x"], cfg["cam_y"], cfg["cam_height"], math.radians(cfg["cam_pitch_deg_topic"]))
bev = BEV(H, cfg["bev_x_min"], cfg["bev_x_max"], cfg["bev_y_half"], cfg["bev_res"])
P = dict(W=cfg["lane_width"], width_alpha=cfg["width_alpha"], jump_max=cfg["jump_max"], conf_pred_min=cfg["conf_pred_min"],
         conf_strong=cfg["conf_strong"], conf_ring=cfg["conf_ring"], ring_below=cfg["ring_below"], ring_r0=cfg["ring_r0"],
         ring_dr=cfg["ring_dr"], ring_min_area=cfg["ring_min_area"], ring_touch=cfg["ring_touch"])
import autorace_control.lane as L  # noqa: E402
L._BAND_N, L._BAND_CROP, L._BAND_MIN = cfg["band_n"], cfg["band_crop"], cfg["band_min"]
L._FIT_TOL, L._BAND_MIN_FILL, L._COMP_MIN_AREA = cfg["fit_tol"], cfg["band_min_fill"], cfg["comp_min_area"]

uu, vv = np.meshgrid(np.arange(W_IMG), np.arange(H_IMG))
G = H @ np.stack([uu.ravel(), vv.ravel(), np.ones(uu.size)])
GX, GY, OK = G[0] / G[2], G[1] / G[2], G[2] > 0


def lane_mask(center, half=0.26, x_lo=-1.0, x_hi=9.0):
    m = OK & (np.abs(GY - center(GX)) < half) & (GX >= x_lo) & (GX <= x_hi)
    return (m.reshape(H_IMG, W_IMG) * 255).astype(np.uint8)


def world_lane_mask(center, pose, half=0.26, x_hi=9.0):
    """world 에 고정된 차로(center: world x → y)를 pose 에서 본 마스크. x_hi: 차 기준 이보다 먼 da 는 지움 (인식 약화)"""
    c, s_ = math.cos(pose.yaw), math.sin(pose.yaw)
    wx, wy = pose.x + c * GX - s_ * GY, pose.y + s_ * GX + c * GY
    m = OK & (np.abs(wy - center(wx)) < half) & (GX <= x_hi)
    return (m.reshape(H_IMG, W_IMG) * 255).astype(np.uint8)


CASES = {
    "straight": [lane_mask(lambda x: 0 * x)],
    "offset": [lane_mask(lambda x: -0.08 + 0.05 * x)],
    "right_curve": [lane_mask(lambda x: -0.6 * x * x)],
    "left_curve": [lane_mask(lambda x: 0.5 * x * x)],
    "ring": [lane_mask(lambda x: -0.9 * x + 0.3, x_hi=0.80)],
    "empty": [np.zeros((H_IMG, W_IMG), np.uint8)],
    "sequence": [lane_mask(lambda x: 0 * x), lane_mask(lambda x: 0.18 + 0 * x, x_lo=0.9)],
}
# odom 이 있는 연속 프레임: world 에 고정된 직선 차로를 보던 차가 크게 돈 뒤, 먼 쪽 da 가 끊긴 프레임을 본다.
# 근거가 약해(신뢰도 < conf_strong) 직전 경로와 비교하는데, 직전 경로를 차 이동만큼 보정해야 같은 차로로 본다.
# 보정하지 않으면 25cm 넘게 다른 경로로 보여 감점(× 0.3) → 고리 폴백이 된다.
_straight = lambda x: 0.0 * x
ODOM_CASES = {"sequence_odom": [
    (world_lane_mask(_straight, Pose2D(0.0, 0.0, 0.0)), Pose2D(0.0, 0.0, 0.0)),
    (world_lane_mask(_straight, Pose2D(0.05, 0.0, -0.25), x_hi=1.0), Pose2D(0.05, 0.0, -0.25)),
]}
XS = (0.3, 0.7, 1.0, 1.3)
out = ["// make_fixtures.py 가 만든 파일. 직접 고치지 않는다.", "#pragma once", "#include <vector>", "",
       "struct RefFrame { const char* png; int source; double conf; double width; std::vector<double> pts; std::vector<double> y_at;",
       "  bool has_pose = false; double px = 0, py = 0, pyaw = 0; };",
       "struct RefCase { const char* name; std::vector<RefFrame> frames; };", "",
       f"static const std::vector<double> kRefXs = {{{', '.join(map(str, XS))}}};", "",
       "static const std::vector<RefCase> kRefCases = {"]
ALL = {k: [(m, None) for m in v] for k, v in CASES.items()}
ALL.update(ODOM_CASES)
for name, frames_in in ALL.items():
    est = LaneEstimator(P, bev)
    frames = []
    for i, (m, pose) in enumerate(frames_in):
        png = f"{name}_{i}.png"
        cv2.imwrite(os.path.join(HERE, "data", png), m)
        r = est.extract(m > 0, None, pose)
        pts = [v for p in np.asarray(r.points).reshape(-1, 3) for v in (p[0], p[1], p[2])]
        ys = [float(r.y(x)) for x in XS]
        pz = f", true, {pose.x}, {pose.y}, {pose.yaw}" if pose is not None else ""
        frames.append(f'    {{"{png}", {int(r.source)}, {r.conf:.9f}, {r.width:.9f}, {{{", ".join(f"{v:.9f}" for v in pts)}}}, '
                      f'{{{", ".join(f"{v:.9f}" for v in ys)}}}{pz}}}')
        print(f"{name}[{i}] src={r.source} conf={r.conf:.3f} width={r.width:.3f} pts={len(pts)//3} y={['%.3f' % v for v in ys]}")
    out.append(f'  {{"{name}", {{\n' + ",\n".join(frames) + "}},")
out.append("};")
open(os.path.join(HERE, "reference_cases.hpp"), "w").write("\n".join(out) + "\n")
