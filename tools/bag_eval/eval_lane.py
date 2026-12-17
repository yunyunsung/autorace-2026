"""bag 마스크로 차선 추종 개루프 평가.

입력: extract_bag.py + run_seg.py 결과 폴더 (meta.json, frames/, da/, ll/)
  python3 eval_lane.py <data_dir> [--cam_height 0.16] [--straight 0:110]
출력 (data_dir/eval/):
  summary.txt     피치 보정 결과, 모드·출처 분포, 신뢰도 낮은 구간
  timeline.png    프레임별 신뢰도·차로 오프셋·헤딩·ω
  montage_*.jpg   원본+마스크 / BEV 디버그 (일정 간격, 신뢰도 낮은 프레임)
개루프라 차가 실제로 명령대로 움직이지 않는다. 판단 기준: 중심선이 실제 차로 가운데를 따라가는지, ω 부호가 맞는지.
"""
import argparse
import json
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "autorace_control"))
from autorace_control.follower import LaneFollower  # noqa: E402
from autorace_control.geometry import BEV, mask_intrinsics, pinhole_ground_homography, runs_1d  # noqa: E402
from autorace_control.lane import SRC_NAMES, LaneEstimator  # noqa: E402
from autorace_control.params import BEV_CFG, DEFAULTS, ctl_params, lane_params  # noqa: E402


def make_bev(K, shape, cam_x, cam_h, pitch):
    fx, fy, cx, cy = mask_intrinsics(K, shape[1], shape[0])
    H = pinhole_ground_homography(fx, fy, cx, cy, cam_x, 0.0, cam_h, math.radians(pitch))
    return BEV(H, BEV_CFG["x_min"], BEV_CFG["x_max"], BEV_CFG["y_half"], BEV_CFG["res"])


def widths(bev, da, ll):
    """calib_pitch 와 같은 방식: 행별 좌우 ll 간격"""
    da_b = bev.warp(da.astype(np.uint8)) > 0
    ll_b = bev.warp(ll.astype(np.uint8)) > 0
    out = []
    for x in np.arange(0.30, 1.10, 0.05):
        r = bev.row_of(x)
        row = ll_b[max(r - 1, 0):r + 2].any(axis=0)
        ys = [bev.y_of((s + e - 1) / 2) for s, e in runs_1d(row)]
        cols = np.nonzero(da_b[r])[0]
        c0 = bev.y_of(cols.mean()) if len(cols) else 0.0
        left = [y for y in ys if y > c0]
        right = [y for y in ys if y < c0]
        if left and right:
            out.append((x, min(left) - max(right)))
    return out


def calib(K, masks, cam_x, cam_h):
    best = None
    for pitch in np.arange(0.0, 45.01, 0.25):
        bev = make_bev(K, masks[0][0].shape, cam_x, cam_h, pitch)
        sl, wd = [], []
        for da, ll in masks:
            w = widths(bev, da, ll)
            if len(w) >= 5:
                a = np.array(w)
                sl.append(abs(np.polyfit(a[:, 0], a[:, 1], 1)[0]))
                wd.append(np.median(a[:, 1]))
        if len(sl) >= len(masks) // 2:
            c = (float(np.median(sl)), float(pitch), float(np.median(wd)))
            if best is None or c[0] < best[0]:
                best = c
    return best


def draw_bev(bev, da, ll, ln, txt):
    da_b = bev.warp(da.astype(np.uint8)) > 0
    ll_b = bev.warp(ll.astype(np.uint8)) > 0
    img = np.zeros((bev.rows, bev.cols, 3), np.uint8)
    img[da_b] = (0, 110, 0)
    img[ll_b] = (0, 0, 255)
    colors = {1: (255, 255, 255), 2: (255, 200, 0), 3: (0, 255, 0), 4: (255, 0, 255)}
    for x, y, s in ln.points:
        cv2.circle(img, (bev.col_of(y), bev.row_of(x)), 3, colors.get(int(s), (128, 128, 128)), -1)
    if ln.conf > 0:
        xs = np.arange(bev.x_min, bev.x_max, 0.02)
        pts = np.array([[bev.col_of(ln.y(x)), bev.row_of(x)] for x in xs], np.int32)
        cv2.polylines(img, [pts], False, (0, 255, 255), 1)
    c = bev.col_of(0.0)
    cv2.line(img, (c, bev.rows - 1), (c, bev.rows - 15), (200, 200, 200), 1)    # 차 정면
    cv2.putText(img, txt, (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
    return img


def tile(frame, da, ll, bev_img, name):
    o = frame.copy()
    o[da] = (0.5 * o[da] + 0.5 * np.array([0, 200, 0])).astype(np.uint8)
    o[ll] = (0, 0, 255)
    cv2.putText(o, name, (5, 20), 0, 0.6, (255, 255, 255), 2)
    o = cv2.resize(o, (320, 180))
    b = cv2.resize(bev_img, (180, 180), interpolation=cv2.INTER_NEAREST)
    return np.hstack([o, b])


def montage(tiles, cols=3):
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    return np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data")
    ap.add_argument("--cam_height", type=float, default=DEFAULTS["cam_height"])
    ap.add_argument("--cam_x", type=float, default=DEFAULTS["cam_x"])
    ap.add_argument("--straight", default="0:110", help="피치 보정에 쓸 직선 구간 프레임 a:b")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--show", default="", help="추가로 볼 프레임 a:b:step → montage_show.jpg")
    a = ap.parse_args()

    meta = json.load(open(os.path.join(a.data, "meta.json")))
    k = meta["info"]["k"]
    K = (k[0], k[4], k[2], k[5], meta["info"]["w"], meta["info"]["h"])
    frames = meta["frames"]
    out = os.path.join(a.data, "eval")
    os.makedirs(out, exist_ok=True)

    def load(i):
        f = frames[i]["file"]
        return (cv2.imread(os.path.join(a.data, "da", f), 0) > 0,
                cv2.imread(os.path.join(a.data, "ll", f), 0) > 0)

    s0, s1 = map(int, a.straight.split(":"))
    sample = [load(i) for i in range(s0, min(s1, len(frames)), 4)]
    best = calib(K, sample, a.cam_x, a.cam_height)
    lines = []
    if best is None:
        lines.append("피치 보정 실패: 직선 구간에서 좌우 ll 을 동시에 못 찾음")
        pitch = DEFAULTS["cam_pitch_deg"]
    else:
        slope, pitch, width = best
        lines.append(f"피치 보정 (프레임 {s0}~{s1}, {len(sample)}장): pitch={pitch:.2f}°, 폭 기울기 {slope * 100:.1f}cm/m, "
                     f"측정 폭 {width:.3f}m (cam_height={a.cam_height} 가정)")

    P = dict(DEFAULTS, cam_pitch_deg=pitch)
    bev = make_bev(K, sample[0][0].shape, a.cam_x, a.cam_height, pitch)
    est = LaneEstimator(lane_params(P), bev)
    fol = LaneFollower(ctl_params(P))
    dt = 1.0 / a.fps
    rec, cache = [], {}
    for i in range(len(frames)):
        da, ll = load(i)
        t = i * dt
        ln = est.extract(da, ll, None)
        fol.update_lane(ln, t)
        (v, w), _ = fol.step(t, None, ln, a.fps, dt)
        head = math.degrees(math.atan(2 * ln.coef[0] * 0.5 + ln.coef[1])) if ln.conf > 0 else float("nan")
        rec.append(dict(i=i, conf=ln.conf, src=ln.source, mode=fol.mode, off=ln.y(0.3) if ln.conf > 0 else float("nan"),
                        head=head, width=ln.width, v=v, w=w, npts=len(ln.points)))
        cache[i] = ln

    conf = np.array([r["conf"] for r in rec])
    modes = {}
    srcs = {}
    for r in rec:
        modes[r["mode"]] = modes.get(r["mode"], 0) + 1
        srcs[SRC_NAMES[r["src"]]] = srcs.get(SRC_NAMES[r["src"]], 0) + 1
    lines.append(f"프레임 {len(rec)}장: 모드 {modes}")
    lines.append(f"주 출처 {srcs}")
    lines.append(f"신뢰도 중앙값 {np.median(conf):.2f}, conf<0.5 {int((conf < 0.5).sum())}장, conf<0.2 {int((conf < 0.2).sum())}장")
    low = [r["i"] for r in rec if r["conf"] < 0.5]
    runs = []
    for i in low:
        if runs and i - runs[-1][1] <= 2:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    lines.append("신뢰도 낮은 구간(conf<0.5): " + ", ".join(f"{s}~{e}" for s, e in runs))
    wj = np.abs(np.diff([r["w"] for r in rec]))
    lines.append(f"ω 프레임간 변화 최대 {wj.max():.2f} rad/s (프레임 {int(np.argmax(wj)) + 1}), 95% {np.percentile(wj, 95):.2f}")
    lines.append(f"차로폭 추정 최종 {rec[-1]['width']:.3f}m")
    open(os.path.join(out, "summary.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))

    # 타임라인
    Wd, Hh = 1300, 520
    img = np.full((Hh, Wd, 3), 255, np.uint8)
    series = [("conf", [r["conf"] for r in rec], (0, 1), (0, 140, 0)),
              ("offset@0.3m [m]", [r["off"] for r in rec], (-0.3, 0.3), (200, 0, 0)),
              ("heading [deg]", [r["head"] for r in rec], (-45, 45), (0, 0, 200)),
              ("w cmd [rad/s]", [r["w"] for r in rec], (-1.2, 1.2), (120, 0, 120))]
    ph = Hh // len(series)
    for k_, (name, ys, (lo, hi), col) in enumerate(series):
        y0 = k_ * ph
        cv2.rectangle(img, (40, y0 + 5), (Wd - 10, y0 + ph - 5), (220, 220, 220), 1)
        zero = y0 + 5 + (ph - 10) * (hi - 0) / (hi - lo)
        cv2.line(img, (40, int(zero)), (Wd - 10, int(zero)), (200, 200, 200), 1)
        pts = []
        for i_, y in enumerate(ys):
            if not np.isfinite(y):
                continue
            px = 40 + (Wd - 50) * i_ / (len(ys) - 1)
            py = y0 + 5 + (ph - 10) * (hi - np.clip(y, lo, hi)) / (hi - lo)
            pts.append((int(px), int(py)))
        if len(pts) > 1:
            cv2.polylines(img, [np.array(pts, np.int32)], False, col, 1)
        cv2.putText(img, f"{name}  [{lo},{hi}]", (45, y0 + 20), 0, 0.45, col, 1)
    for i_ in range(0, len(rec), 50):
        px = 40 + (Wd - 50) * i_ / (len(rec) - 1)
        cv2.putText(img, str(i_), (int(px), Hh - 3), 0, 0.35, (0, 0, 0), 1)
    cv2.imwrite(os.path.join(out, "timeline.png"), img)

    def tile_of(i):
        r = rec[i]
        da, ll = load(i)
        f = cv2.imread(os.path.join(a.data, "frames", frames[i]["file"]))
        h_img = da.shape[0]
        top = (f.shape[0] - h_img) // 2
        f = f[top:top + h_img]
        txt = f"{r['mode']} c{r['conf']:.2f} {SRC_NAMES[r['src']]} w{r['w']:+.2f}"
        return tile(f, da, ll, draw_bev(bev, da, ll, cache[i], txt), frames[i]["file"])

    cv2.imwrite(os.path.join(out, "montage_periodic.jpg"), montage([tile_of(i) for i in range(0, len(rec), 30)]))
    worst = sorted(range(len(rec)), key=lambda i: rec[i]["conf"])[:12]
    cv2.imwrite(os.path.join(out, "montage_lowconf.jpg"), montage([tile_of(i) for i in sorted(worst)]))
    if a.show:
        s0_, s1_, st_ = map(int, a.show.split(":"))
        cv2.imwrite(os.path.join(out, "montage_show.jpg"), montage([tile_of(i) for i in range(s0_, min(s1_, len(rec)), st_)]))
    json.dump(rec, open(os.path.join(out, "records.json"), "w"))
    print("출력:", out)


if __name__ == "__main__":
    main()
