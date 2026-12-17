#!/usr/bin/env python3
"""주행 bag 에서 라인 이탈 후보 구간을 찾아, 그때 da/ll 이 어떻게 잡혔는지 이미지로 남긴다. 차에는 아무것도 보내지 않는다.

  source ~/autorace2026/install/setup.bash
  ~/miniconda3/envs/dl_env/bin/python tools/bag_departures.py <bag> --model hybridnets

이탈 판정: bag 에는 차의 실제 위치가 없으므로 마스크로 추정한다. 주행 중 BEV 근거리(0.50~0.70m)에서
ll 이 차폭(±0.10m) 안으로 들어온 상태가 이어지면 후보로 본다. 실제 이탈과 다를 수 있다. 바퀴는 카메라 시야보다 뒤에 있다.

결과 (<bag>_departures_<모델>/)
  overview.png       시간축 그래프와 후보 구간
  event_NN_*.png     구간별 프레임: 원본, da+ll, BEV(노란 선이 차폭)
  events.csv         구간별 da 폭, da 덩어리 수, 모드, 조향
  frames.csv         프레임별 수치
"""
import argparse
import csv
import json
import math
import os
import sys
from collections import Counter

import cv2
import numpy as np
import rosbag2_py
import yaml
from ackermann_msgs.msg import AckermannDrive
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

REPO = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
sys.path.insert(0, os.path.join(REPO, "src", "autorace_control"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "lane_model"))   # 모델 어댑터 (같은 저장소 tools/lane_model)
from autorace_control.geometry import BEV, mask_intrinsics, pinhole_ground_homography, runs_1d  # noqa: E402
from autorace_control.params import BEV_CFG, DEFAULTS  # noqa: E402

JPG, RAW = "/camera/color/image_raw/compressed", "/camera/color/image_raw"
INFO, ACK, STATUS = "/camera/color/camera_info", "/limo/ack_cmd", "/lane_follower/status"
W, H = 640, 360
BAND = (0.50, 0.70)     # 근거리 판정 구간 [m, 뒷바퀴 축 기준]
HALF = 0.10             # 차폭 절반 [m]
MIN_FRAMES = 3
MERGE_GAP = 1.0         # 이 시간 안에 다시 나오면 같은 구간 [s]
TILE_OFFSETS = (-1.0, -0.5, 0.0, 0.5, 1.0)


def decode(topic, data):
    if topic == JPG:
        m = deserialize_message(data, CompressedImage)
        return cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
    m = deserialize_message(data, Image)
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a.copy()


def fit(bgr):
    h, w = bgr.shape[:2]
    target = int(round(w * H / W))
    if h > target:
        top = (h - target) // 2
        bgr = bgr[top:top + target]
    return bgr if bgr.shape[1] == W else cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)


def measure(bev, da, ll):
    """근거리 구간의 ll 침범량과 da 폭·치우침, 덩어리 수."""
    da_b = bev.warp((da > 0).astype(np.uint8)) > 0
    ll_b = bev.warp((ll > 0).astype(np.uint8)) > 0
    r0, r1 = bev.row_of(BAND[1]), bev.row_of(BAND[0])
    c0, c1 = bev.col_of(HALF), bev.col_of(-HALF)
    near_ll = ll_b[r0:r1 + 1, c0:c1 + 1]
    inside = near_ll.any(axis=0).mean()         # 차폭 안에 ll 이 걸친 열 비율
    side = 0.0
    cols = np.nonzero(near_ll.any(axis=0))[0]
    if len(cols):
        side = float(np.sign(bev.y_of(c0 + cols.mean())))   # +왼쪽
    widths, centers = [], []
    for r in range(r0, r1 + 1, 3):
        runs = runs_1d(da_b[r])
        if runs:
            s, e = max(runs, key=lambda q: abs((q[0] + q[1]) / 2 - bev.col_of(0.0)) * -1)   # 차 앞에 가장 가까운 덩어리
            widths.append((e - s) * bev.res)
            centers.append(bev.y_of((s + e - 1) / 2))
    n_blobs = cv2.connectedComponents((da > 0).astype(np.uint8))[0] - 1
    front = da_b[r0:r1 + 1, c0:c1 + 1].mean()   # 차폭 앞의 da 비율
    return dict(ll_inside=float(inside), side=side, da_width=float(np.median(widths)) if widths else 0.0,
                da_center=float(np.median(centers)) if centers else 0.0, da_front=float(front), da_blobs=int(n_blobs))


def tile(bgr, da, ll, bev, label, color):
    over = bgr.astype(np.float32)
    d, l = da > 0, ll > 0
    over[d] = over[d] * 0.55 + np.array((0, 255, 0), np.float32) * 0.45
    over[l] = over[l] * 0.45 + np.array((0, 0, 255), np.float32) * 0.55
    w = 400
    h = int(H * w / W)
    raw_s = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)
    ov_s = cv2.resize(over.astype(np.uint8), (w, h), interpolation=cv2.INTER_AREA)
    img = np.full((bev.rows, bev.cols, 3), 30, np.uint8)
    img[bev.warp(np.ones(da.shape, np.uint8)) == 0] = (0, 0, 0)
    img[bev.warp(d.astype(np.uint8)) > 0] = (0, 130, 0)
    img[bev.warp(l.astype(np.uint8)) > 0] = (0, 0, 240)
    s = h / bev.rows * 1.2
    big = cv2.resize(img, (int(bev.cols * s), int(bev.rows * s)), interpolation=cv2.INTER_NEAREST)

    def px(x, y):
        return int((bev.y_half - y) / bev.res * s), int((bev.x_max - x) / bev.res * s)
    for y in (HALF, -HALF):
        cv2.line(big, px(BEV_CFG["x_min"], y), px(BEV_CFG["x_max"], y), (0, 255, 255), 1)
    for x in BAND:
        cv2.line(big, px(x, 0.3), px(x, -0.3), (255, 255, 255), 1)
    pad = np.full((big.shape[0], w, 3), 15, np.uint8)
    x0 = (w - big.shape[1]) // 2
    if x0 >= 0:
        pad[:, x0:x0 + big.shape[1]] = big
    else:
        pad = cv2.resize(big, (w, big.shape[0]), interpolation=cv2.INTER_NEAREST)
    head = np.full((62, w, 3), 20, np.uint8)
    for i, line in enumerate(label):
        cv2.putText(head, line, (6, 17 + i * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.47, color if i == 0 else (225, 225, 225), 1, cv2.LINE_AA)
    return np.vstack([head, raw_s, ov_s, pad])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--model", default="hybridnets", choices=["yolop", "yolopv2", "hybridnets", "hybridnets_v3", "tln"])
    ap.add_argument("--stride", type=int, default=2, help="N 프레임마다 처리")
    ap.add_argument("--max_events", type=int, default=12)
    ap.add_argument("--inside", type=float, default=0.15, help="차폭 안 ll 비율이 이 값 이상이면 침범")
    a = ap.parse_args()
    from lane_model.adapters import make_adapter

    bag = os.path.abspath(os.path.expanduser(a.bag)).rstrip("/")
    out = f"{bag}_departures_{a.model}"
    os.makedirs(out, exist_ok=True)
    from bag_viz import load_yaml_params
    P = load_yaml_params()
    adapter = make_adapter(a.model, "trt")
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    bev, K, ack, status = None, None, None, {}
    frames, n = [], 0
    t0 = None
    while r.has_next():
        topic, data, t_ns = r.read_next()
        t = t_ns * 1e-9
        if topic == INFO and K is None:
            m = deserialize_message(data, CameraInfo)
            K = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)
        elif topic == ACK:
            ack = deserialize_message(data, AckermannDrive)
        elif topic == STATUS:
            status = json.loads(deserialize_message(data, String).data)
        elif topic in (JPG, RAW):
            n += 1
            if n % a.stride or K is None:
                continue
            t0 = t if t0 is None else t0
            bgr = fit(decode(topic, data))
            if bev is None:
                fx, fy, cx, cy = mask_intrinsics(K, W, H)
                Hm = pinhole_ground_homography(fx, fy, cx, cy, P["cam_x"], 0.0, P["cam_height"], math.radians(P["cam_pitch_deg"]))
                bev = BEV(Hm, BEV_CFG["x_min"], BEV_CFG["x_max"], BEV_CFG["y_half"], BEV_CFG["res"])
            da, ll = adapter.postprocess(adapter.infer(adapter.preprocess(bgr)))
            q = measure(bev, da, ll)
            q.update(t=t - t0, v=0.0 if ack is None else ack.speed, steer=0.0 if ack is None else ack.steering_angle,
                     mode=status.get("mode", "?"), conf=status.get("conf", 0.0), src=status.get("src", "?"),
                     jpg=cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])[1], da=cv2.imencode(".png", da)[1], ll=cv2.imencode(".png", ll)[1])
            frames.append(q)
            if len(frames) % 500 == 0:
                print(f"  {len(frames)}프레임", flush=True)
    if not frames:
        sys.exit("처리한 프레임이 없습니다")

    T = np.array([f["t"] for f in frames])
    V = np.array([f["v"] for f in frames])
    I = np.array([f["ll_inside"] for f in frames])
    hit = (I >= a.inside) & (V > 0.05)
    events, i = [], 0
    while i < len(hit):
        if hit[i]:
            j = i
            while j + 1 < len(hit) and hit[j + 1]:
                j += 1
            if j - i + 1 >= MIN_FRAMES:
                if events and T[i] - T[events[-1][1]] < MERGE_GAP:
                    events[-1][1] = j
                else:
                    events.append([i, j])
            i = j + 1
        else:
            i += 1
    with open(os.path.join(out, "frames.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "v", "steer", "mode", "conf", "src", "ll_inside", "side", "da_width", "da_center", "da_front", "da_blobs"])
        for q in frames:
            w.writerow([f"{q['t']:.3f}", f"{q['v']:.3f}", f"{q['steer']:.3f}", q["mode"], q["conf"], q["src"], f"{q['ll_inside']:.2f}", int(q["side"]),
                        f"{q['da_width']:.3f}", f"{q['da_center']:.3f}", f"{q['da_front']:.2f}", q["da_blobs"]])
    print(f"프레임 {len(frames)}, 이탈 후보 {len(events)}구간")

    rank = sorted(events, key=lambda e: -(T[e[1]] - T[e[0]]))[:a.max_events]
    rows = []
    for k, (s, e) in enumerate(sorted(rank, key=lambda q: q[0]), 1):
        peak = s + int(np.argmax(I[s:e + 1]))
        tiles = []
        for off in TILE_OFFSETS:
            idx = int(np.argmin(np.abs(T - (T[peak] + off))))
            q = frames[idx]
            bgr = cv2.imdecode(q["jpg"], cv2.IMREAD_COLOR)
            da = cv2.imdecode(q["da"], cv2.IMREAD_GRAYSCALE)
            ll = cv2.imdecode(q["ll"], cv2.IMREAD_GRAYSCALE)
            side = {1: "L", -1: "R"}.get(int(q["side"]), "-")
            label = [f"t={q['t']:.1f}s ({off:+.1f}s) {q['mode']} conf {q['conf']:.2f} {q['src']}",
                     f"ll_in {q['ll_inside']:.2f}{side}  da w {q['da_width']:.2f}m c {q['da_center']:+.2f}m",
                     f"da front {q['da_front']:.2f} blobs {q['da_blobs']}  steer {math.degrees(q['steer']):+.1f}deg"]
            color = (0, 100, 255) if off == 0.0 else (255, 255, 255)
            tiles.append(tile(bgr, da, ll, bev, label, color))
        seg = frames[s:e + 1]
        sides = Counter(int(q["side"]) for q in seg)
        side = {1: "left", -1: "right"}.get(sides.most_common(1)[0][0], "-")
        name = f"event_{k:02d}_t{T[peak]:05.1f}s.png"
        cv2.imwrite(os.path.join(out, name), np.hstack(tiles))
        rows.append(dict(event=k, start=f"{T[s]:.1f}", end=f"{T[e]:.1f}", dur=f"{T[e] - T[s]:.1f}", side=side,
                         ll_inside_max=f"{I[s:e + 1].max():.2f}",
                         da_width_med=f"{np.median([q['da_width'] for q in seg]):.2f}",
                         da_center_med=f"{np.median([q['da_center'] for q in seg]):+.2f}",
                         da_front_med=f"{np.median([q['da_front'] for q in seg]):.2f}",
                         da_blobs_max=max(q["da_blobs"] for q in seg),
                         modes=dict(Counter(q["mode"] for q in seg)), src=dict(Counter(q["src"] for q in seg)),
                         steer_max_deg=f"{np.degrees(max(abs(q['steer']) for q in seg)):.1f}", file=name))
    if rows:
        with open(os.path.join(out, "events.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        for q in rows:
            print(q)

    # 시간축 개요
    PW, PH = 1400, 300
    ov = np.full((PH, PW, 3), 22, np.uint8)
    sx = lambda t: int(t / max(T[-1], 1e-3) * (PW - 1))
    for s, e in events:
        cv2.rectangle(ov, (sx(T[s]), 0), (max(sx(T[e]), sx(T[s]) + 1), PH), (0, 0, 110), -1)

    def plot(vals, lo, hi, color):
        p = np.array([[sx(t), int(PH - 1 - (min(max(x, lo), hi) - lo) / (hi - lo) * (PH - 1))] for t, x in zip(T, vals)], np.int32)
        cv2.polylines(ov, [p], False, color, 1, cv2.LINE_AA)
    plot(I, 0, 1, (0, 0, 255))
    plot([q["da_width"] for q in frames], 0, 1.4, (0, 255, 0))
    plot([q["steer"] for q in frames], -0.55, 0.55, (0, 255, 255))
    plot(V, 0, 0.5, (255, 255, 255))
    for x in range(0, int(T[-1]) + 1, 20):
        cv2.putText(ov, f"{x}s", (sx(x) + 2, PH - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (180, 180, 180), 1, cv2.LINE_AA)
    cv2.putText(ov, "red ll_inside(0-1)  green da width(0-1.4m)  yellow steer  white v  dark red=candidate", (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 235, 235), 1, cv2.LINE_AA)
    cv2.imwrite(os.path.join(out, "overview.png"), ov)
    print("결과:", out)


if __name__ == "__main__":
    main()
