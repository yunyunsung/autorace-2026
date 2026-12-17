"""GitHub 문서용 주제별 시각화 (bag 재구성). render_lap.py 의 데이터·그리기 도구를 그대로 쓴다.

사용: python focus.py <data_dir> <out_dir> <view> [t0 t1 step]
  view = hero | three_lane | lane | calib
각 view 는 out_dir/<view>/f_00000.png ... 를 만든다. GIF 는 make_gifs.sh 가 합친다.
값은 모두 bag·race.log 에서 읽는다 (DA·차선 마스크만 HybridNets v6 오프라인 추론).
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

DATA, OUT, VIEW = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
RANGE = tuple(map(float, sys.argv[4:7])) if len(sys.argv) >= 7 else None
LAP_DIR = Path(sys.argv[0]).resolve().parent.parent / "lap_renderer"
sys.path.insert(0, str(LAP_DIR))
sys.argv = ["render_lap.py", str(DATA), str(OUT / "_unused")]
import render_lap as R  # noqa: E402

D, IMGS, F = R.D, R.IMGS, R.F
WHITE, GREY, DIM, BG, PANEL = R.WHITE, R.GREY, R.DIM, R.BG, R.PANEL
F_TITLE, F_SUB, F_TXT, F_SM, F_BIG = F(28, True), F(18), F(19), F(15), F(34, True)
BAG_NOTE = f"rosbag {R.BAG_NAME} · 2026-11-18 연습 주행 재구성"
(OUT / VIEW).mkdir(parents=True, exist_ok=True)


def seg_npz(f):
    return np.load(DATA / "seg" / (Path(f["file"]).stem + ".npz"))


def title_bar(dr, w, title, sub, col=(120, 200, 255)):
    dr.rectangle([0, 0, w, 56], fill=(12, 14, 17))
    dr.rectangle([0, 0, 8, 56], fill=col)
    dr.text((22, 10), title, font=F_TITLE, fill=WHITE)
    dr.text((22 + dr.textlength(title, font=F_TITLE) + 18, 20), sub, font=F_SUB, fill=GREY)


def foot(dr, w, h, t):
    note = f"{BAG_NOTE} · t = {t:5.1f} s"
    dr.text((w - dr.textlength(note, font=F_SM) - 14, h - 24), note, font=F_SM, fill=DIM)


def mission_badge(dr, x, y, t):
    mid = R.seg_at(t)[0]
    info = R.MIS.get(mid, R.MIS[0])
    lab = info["ko"] if mid == 0 else f"미션 {mid} · {info['ko']}"
    tw = dr.textlength(lab, font=F(20, True))
    dr.rounded_rectangle([x, y, x + tw + 24, y + 34], radius=8, fill=info["col"])
    dr.text((x + 12, y + 4), lab, font=F(20, True), fill=(15, 15, 15))


def frames_in(t0, t1, step):
    return [i for i, f in enumerate(IMGS) if t0 <= f["t"] <= t1][::max(1, int(step))]


# ════════════════ 1. 한 바퀴 (메인) ════════════════
class LapMap:
    """odom 속도 + IMU 자이로로 적분한 한 바퀴 궤적 (노드 ImuOdom 과 같은 방식)."""

    def __init__(self, box):
        from three_lane_view import Pose
        self.pose = Pose(D["/imu"], D["/odom"])
        ts = np.arange(0, R.T_END, 0.05)
        P = np.array([self.pose.at(t)[:2] for t in ts])
        # 긴 축을 가로로
        c = P - P.mean(0)
        ev, evec = np.linalg.eigh(np.cov(c.T))
        ax = evec[:, np.argmax(ev)]
        self.rot = np.array([[ax[0], ax[1]], [-ax[1], ax[0]]])
        Q = c @ self.rot.T
        if Q[0, 0] > 0:          # 출발을 왼쪽 위에
            self.rot = -self.rot
            Q = -Q
        if Q[0, 1] > 0:
            self.rot[1] = -self.rot[1]
            Q[:, 1] = -Q[:, 1]
        self.mean = P.mean(0)
        x0, y0, x1, y1 = box
        lo, hi = Q.min(0), Q.max(0)
        self.k = min((x1 - x0 - 40) / (hi[0] - lo[0]), (y1 - y0 - 40) / (hi[1] - lo[1]))
        self.off = np.array([(x0 + x1) / 2, (y0 + y1) / 2]) - (lo + hi) / 2 * self.k
        self.ts, self.Q = ts, Q
        self.box = box

    def P(self, i):
        q = self.Q[i]
        return (q[0] * self.k + self.off[0], q[1] * self.k + self.off[1])

    def draw(self, dr, t):
        x0, y0, x1, y1 = self.box
        dr.rectangle(self.box, fill=(20, 23, 28), outline=(55, 60, 68))
        pts = [self.P(i) for i in range(len(self.ts))]
        dr.line(pts, fill=(60, 66, 76), width=10, joint="curve")
        n = int(np.searchsorted(self.ts, t))
        for i in range(1, min(n, len(pts))):
            mid = R.seg_at(self.ts[i])[0]
            dr.line([pts[i - 1], pts[i]], fill=R.MIS.get(mid, R.MIS[0])["col"], width=6)
        # 미션 번호 (구간 시작점)
        for mid, a, b, _, _ in R.SEGS:
            if mid == 0:
                continue
            i = min(int(np.searchsorted(self.ts, (a + b) / 2)), len(pts) - 1)
            u, v = pts[i]
            col = R.MIS[mid]["col"] if a <= t else (90, 96, 104)
            dr.ellipse([u - 13, v - 13, u + 13, v + 13], fill=(20, 23, 28), outline=col, width=3)
            dr.text((u - 6, v - 12), str(mid), font=F(18, True), fill=col)
        i = min(n, len(pts) - 1)
        j = min(i + 3, len(pts) - 1)
        (u, v), (u2, v2) = pts[i], pts[j]
        a = math.atan2(v2 - v, u2 - u) if (u2, v2) != (u, v) else 0.0
        tri = [(u + 16 * math.cos(a), v + 16 * math.sin(a)), (u + 9 * math.cos(a + 2.4), v + 9 * math.sin(a + 2.4)),
               (u + 9 * math.cos(a - 2.4), v + 9 * math.sin(a - 2.4))]
        dr.polygon(tri, fill=WHITE, outline=(15, 15, 15))
        dr.text((x0 + 12, y0 + 8), "주행 궤적 (odom 거리 + IMU 요 적분)", font=F_SM, fill=GREY)


def hero_frames():
    W, H = 1280, 520
    lap = LapMap((652, 64, 1272, 424))
    t0, t1, step = RANGE or (0.0, R.T_END, 9)
    for k, i in enumerate(frames_in(t0, t1, step)):
        f = IMGS[i]
        t = f["t"]
        canvas = Image.new("RGB", (W, H), BG)
        dr = ImageDraw.Draw(canvas)
        title_bar(dr, W, "자율주행 한 바퀴", "카메라 인지 → 미션 판단 → 조향 제어 (8개 미션)")
        cam = R.cam_img(f, seg_npz(f))
        canvas.paste(R.to_pil(cam), (8, 64))
        det = R.by_stamp(R.dets, f["stamp"])
        R.draw_boxes(dr, R.det_boxes(det, thr=0.45), 8, 64)
        mission_badge(dr, 20, 76, t)
        lap.draw(dr, t)
        # 아래 띠: 미션 순서 + 속도·조향
        y = 438
        x0, x1 = 20, 1000
        dr.rectangle([x0, y, x1, y + 16], fill=(40, 44, 52))
        X = lambda tt: x0 + tt / R.T_END * (x1 - x0)  # noqa: E731
        for mid, a, b, _, _ in R.SEGS:
            if mid:
                dr.rectangle([X(a), y, X(b), y + 16], fill=R.MIS[mid]["col"])
                lab = R.MIS[mid]["ko"].split(" ")[0]
                if X(b) - X(a) > dr.textlength(lab, font=F_SM) + 4:
                    dr.text((X(a) + 3, y + 20), lab, font=F_SM, fill=GREY)
        cx = X(t)
        dr.polygon([(cx - 7, y - 10), (cx + 7, y - 10), (cx, y + 1)], fill=WHITE)
        v = abs(R.latest(R.odom, t)["v"])
        st = R.latest(R.ack, t + 0.08)["steer"]
        dr.text((1020, y - 6), f"속도 {v:.2f} m/s", font=F(20, True), fill=WHITE)
        dr.text((1020, y + 22), f"조향 {math.degrees(st):+5.1f}°", font=F(20, True), fill=WHITE)
        foot(dr, W, H, t)
        canvas.save(OUT / VIEW / f"f_{k:05d}.png")


# ════════════════ 2. 3차선 장애물 회피 ════════════════
def three_lane_frames():
    TL = R.TL
    assert TL is not None, "이 bag 에 3차선 기록이 없다"
    W = 1280
    PPM = 132.0
    S_LO, S_HI = -0.7, 8.9
    D_HI, D_LO = TL.c_d + 1.12, TL.c_d - 1.12
    MW, MH = int((S_HI - S_LO) * PPM), int((D_HI - D_LO) * PPM)
    MX, MY = (W - MW) // 2, 64
    BOT = MY + MH + 10
    H = BOT + 312

    def M(s, d):
        return (s - S_LO) * PPM, (D_HI - d) * PPM

    def map_img():
        base = (TL.mosaic * 0.6).astype(np.uint8)
        base[TL.hits >= 2] = (60, 220, 255)
        horiz = np.ascontiguousarray(np.flip(base.transpose(1, 0, 2), axis=1))   # x = s 증가, y = d 감소
        k = PPM / TL.PPM
        c0 = (S_LO - (TL.S1 - TL.mh / TL.PPM)) * TL.PPM      # horiz 의 x 원점 = s = S1 - mh/PPM
        r0 = (TL.D1 - D_HI) * TL.PPM
        A = np.array([[k, 0, -c0 * k], [0, k, -r0 * k]], np.float32)
        return cv2.warpAffine(horiz, A, (MW, MH), flags=cv2.INTER_LINEAR, borderValue=(24, 24, 24))

    seg7 = next(sg for sg in R.SEGS if sg[0] == 7)
    t0, t1, step = RANGE or (seg7[1], seg7[2], 3)
    render = set(frames_in(t0, t1, step))
    k = 0
    for i, f in enumerate(IMGS):
        t = f["t"]
        if t < seg7[1] or t > t1:
            continue
        TL.step(t, cv2.imread(str(DATA / f["file"])))
        if i not in render:
            continue
        canvas = Image.new("RGB", (W, H), BG)
        dr = ImageDraw.Draw(canvas)
        title_bar(dr, W, "3차선 정적 장애물 회피", "라이다 장애물을 고정 지도에 쌓고, 줄마다 통과점 → 5차 곡선 경로", R.MIS[7]["col"])
        sub = R.to_pil(map_img())
        d2 = ImageDraw.Draw(sub)
        car = TL.car_sd(t)
        plan = TL.plan_at(t)
        R.draw_lanes(d2, M, 0, 0, S_LO, S_HI, t)
        R.draw_island(d2, M, 0, 0, t)
        for g in TL.ghosts:
            if len(g) > 1:
                d2.line(R.sd_poly(M, g, 0, 0), fill=R.C_GHOST, width=2)
        if len(TL.trail) > 1:
            d2.line(R.sd_poly(M, TL.trail, 0, 0), fill=R.C_TRAIL, width=3)
        if TL.cur_path and len(TL.cur_path) > 1:
            d2.line(R.sd_poly(M, TL.cur_path, 0, 0), fill=R.C_PICK, width=6)
        if plan:
            for pa, pb, pd in plan["passes"]:
                d2.line(R.sd_poly(M, [(pa, pd), (min(pb, S_HI), pd)], 0, 0), fill=WHITE, width=4)
                u, v = M(pa, pd)
                d2.ellipse([u - 6, v - 6, u + 6, v + 6], fill=WHITE)
        sc = R.latest(R.lidar, t)
        if abs(sc["t"] - t) < 0.3:
            for q in TL.scan_sd(sc):
                if S_LO < q[0] < S_HI and D_LO < q[1] < D_HI:
                    u, v = M(q[0], q[1])
                    d2.ellipse([u - 2, v - 2, u + 2, v + 2], fill=(200, 255, 120))
        d2.polygon(R.sd_poly(M, R.car_sd_poly(car), 0, 0), fill=(70, 76, 86), outline=WHITE)
        tgt = TL.target(car, TL.cur_path)
        if tgt:
            u, v = M(*tgt)
            d2.ellipse([u - 7, v - 7, u + 7, v + 7], fill=R.C_TGT, outline=WHITE, width=2)
        for nm, off in (("L", R.LANE_W), ("C", 0.0), ("R", -R.LANE_W)):
            u, v = M(S_LO + 0.05, TL.c_d + off)
            d2.text((u + 2, v - 12), nm, font=F(18, True), fill=GREY)
        canvas.paste(sub, (MX, MY))
        dr.rectangle([MX, MY, MX + MW, MY + MH], outline=(55, 60, 68))
        leg = "분홍 = 고른 경로 · 흰 막대 = 장애물 줄 옆 통과점 · 하늘 = 지나온 길 · 노랑 = 쌓인 라이다 · 연두 = 이번 스캔"
        dr.text((MX + 8, MY + MH - 26), leg, font=F_SM, fill=(210, 214, 220))
        # 아래 왼쪽: 카메라 + 라이다 투영 + 표지판
        cam = cv2.resize(cv2.imread(str(DATA / f["file"])), (480, 270), interpolation=cv2.INTER_AREA)
        canvas.paste(R.to_pil(cam), (MX, BOT))
        dr_pts_on_image(dr, t, MX, BOT, 480 / 1280)
        fs = R.by_stamp(R.fsig, f["stamp"], 0.08)
        for n, s_, (x1, y1, x2, y2) in R.det_boxes(fs, {"sign_A", "sign_B"}, 0.0):
            sx = 480 / 640
            dr.rectangle([MX + x1 * sx, BOT + y1 * sx, MX + x2 * sx, BOT + y2 * sx], outline=R.MIS[2]["col"], width=3)
            dr.text((MX + x1 * sx, BOT + y1 * sx - 20), f"{n} {s_:.2f}", font=F_SM, fill=R.MIS[2]["col"])
        dr.text((MX + 8, BOT + 6), "카메라 + 라이다 점(바닥 투영)", font=F_SM, fill=WHITE)
        # 아래 오른쪽: 판단 기록
        tx = MX + 500
        so = R.parse_so(R.latest(R.sobs, t)["v"])
        fdir, na, nb = so["fork"]
        if TL.L["fork_t"] and t >= TL.L["fork_t"]:
            fdir, (na, nb) = TL.L["fork_dir"], TL.L["fork_votes"]
        if plan:
            lock = plan["lock"]
            dr.rounded_rectangle([tx, BOT, tx + 190, BOT + 36], radius=8, fill=R.MIS[7]["col"] if lock else (60, 64, 72))
            dr.text((tx + 14, BOT + 5), "PATH LOCK" if lock else "다시 고르는 중", font=F(20, True), fill=(15, 15, 15) if lock else WHITE)
            dr.text((tx + 210, BOT + 6), f"앞 장애물 줄 {plan['rows']}개 · 견준 경로 {plan['total']}개 · 안 닿는 경로 {max(plan['clean'], 0)}개",
                    font=F_TXT, fill=WHITE)
            dr.text((tx, BOT + 50), f"고른 경로 비용 {plan['cost']:.1f}" + ("   (닿거나 급한 경로뿐 → 가장 덜 닿는 쪽)" if plan["hit"] else ""),
                    font=F_TXT, fill=(255, 160, 110) if plan["hit"] else GREY)
            dr.text((tx, BOT + 84), "통과점 (s 구간 [m], 옆 위치 d [m], 왼쪽 +)", font=F_SM, fill=DIM)
            for j, (pa, pb, pd) in enumerate(plan["passes"][:5]):
                dr.text((tx + (j % 3) * 250, BOT + 106 + (j // 3) * 26), f"s {pa:.2f}~{pb:.2f}  d {pd:+.2f}", font=F_TXT, fill=GREY)
        else:
            dr.text((tx, BOT + 6), "시작선에서 지도 축을 정하는 중", font=F_TXT, fill=GREY)
        # 갈림길 표지판 표
        yb = BOT + 175
        dr.text((tx, yb), "갈림길 표지판 (분류기 결과를 프레임 수로 센다, 먼저 6표인 쪽)", font=F_SM, fill=DIM)
        for j, (lab, n, col) in enumerate((("A → 왼쪽", int(na), R.MIS[2]["col"]), ("B → 오른쪽", int(nb), (255, 150, 120)))):
            y = yb + 24 + j * 30
            dr.text((tx, y), lab, font=F_TXT, fill=WHITE)
            dr.rectangle([tx + 120, y + 4, tx + 120 + 6 * 40, y + 22], outline=(70, 76, 86))
            dr.rectangle([tx + 120, y + 4, tx + 120 + min(n, 6) * 40, y + 22], fill=col)
            dr.text((tx + 372, y), f"{n}", font=F_TXT, fill=WHITE)
        if TL.L["fork_t"] and t >= TL.L["fork_t"]:
            dr.text((tx + 420, yb + 36), f"{'왼쪽' if fdir == 'L' else '오른쪽'} 확정", font=F_BIG, fill=R.MIS[2]["col"])
            dr.text((tx + 420, yb + 78), "섬 반대쪽 차로까지 막고 다시 계획", font=F_SM, fill=GREY)
        foot(dr, W, H, t)
        canvas.save(OUT / VIEW / f"f_{k:05d}.png")
        k += 1


def dr_pts_on_image(dr, t, ox, oy, scale, r=3):
    """라이다 점(base_link 바닥 좌표)을 카메라 영상으로 투영. 수직면을 맞힌 점은 그 면이 바닥에 닿는 선에 찍힌다."""
    pts = R.lidar_pts(t)
    if not pts:
        return 0
    P = np.c_[np.array(pts), np.ones(len(pts))]
    ok = P[:, 0] > R.CAM_X + 0.15
    uvw = (R.G2P @ P[ok].T).T
    n = 0
    for (u, v, w), (x, y, _) in zip(uvw, P[ok]):
        if w <= 0:
            continue
        u, v = u / w * scale, v / w * scale
        if 0 <= u < 1280 * scale and 0 <= v < 720 * scale:
            rng = math.hypot(x, y)
            c = int(max(0, min(1, (rng - 0.3) / 1.7)) * 255)
            dr.ellipse([ox + u - r, oy + v - r, ox + u + r, oy + v + r], fill=(255, 255 - c // 2, 60 + c // 2))
            n += 1
    return n


# ════════════════ 3. 차선 주행 (Pure Pursuit) ════════════════
def lane_frames():
    W = 1280
    H = R.HEAD + R.CH + 70
    t0, t1, step = RANGE or (8.0, 15.5, 3)
    win = 8.0
    for k, i in enumerate(frames_in(t0, t1, step)):
        f = IMGS[i]
        t = f["t"]
        seg = seg_npz(f)
        canvas = Image.new("RGB", (W, H), BG)
        dr = ImageDraw.Draw(canvas)
        title_bar(dr, W, "차선 주행", "주행가능영역(DA) → 바닥(BEV) 중심 경로 → Pure Pursuit 조향")
        canvas.paste(R.to_pil(R.cam_img(f, seg)), (0, R.HEAD))
        mission_badge(dr, 12, R.HEAD + 10, t)
        p = R.by_stamp(R.paths, f["stamp"], 0.04)
        st = R.latest(R.stat, t + 0.08)
        steer = R.latest(R.ack, t + 0.08)["steer"]
        bev, da, _, _ = R.bev_layers(f, seg, R.BV)
        kpp = R.panel_ctrl_normal(canvas, dr, p, bev, da, st, steer, ox_panel=640)
        # 왼쪽 아래: 조향·속도 그래프
        ga, gb = max(t0, t - win), max(t0, t - win) + win
        steer_pts = [(a["t"], math.degrees(a["steer"])) for a in R.ack if ga - 0.5 <= a["t"] <= t]
        speed_pts = [(o["t"], o["v"] * 100) for o in R.odom if ga - 0.5 <= o["t"] <= t]
        latch = [s_["t"] for s_ in R.stat if s_["mode"] == 5 and ga <= s_["t"] <= t]
        R.graph(dr, (8, R.HEAD + 368, 632, R.HEAD + R.CH - 4), ga, gb, t,
                [(steer_pts, R.C_ARC, 3, "조향 명령 [°]"), (speed_pts, R.C_SPEED, 2, "속도 [cm/s]")], -35, 45, yticks=(-30, 0, 30),
                shade=(latch[0], latch[-1] + 0.2, (70, 50, 90), "코너 래치") if latch else None)
        # 아래 설명
        y = R.HEAD + R.CH + 8
        dr.text((20, y), f"Ld = {st['Ld']:.2f} m   목표점까지 곡률 κ = 2y/Ld² = {kpp:+.2f} 1/m   조향 {math.degrees(steer):+.1f}°",
                font=F_TXT, fill=WHITE)
        dr.text((20, y + 30), "분홍 점 = Ld 원과 경로가 만나는 목표점 · 노란 호 = 그 곡률로 갈 때의 궤적 · 하늘 선 = DA 무게중심 경로",
                font=F_SM, fill=GREY)
        foot(dr, W, H, t)
        canvas.save(OUT / VIEW / f"f_{k:05d}.png")


# ════════════════ 4. 카메라·라이다 캘리브레이션 ════════════════
def calib_frames():
    W = 1280
    BL = R.BL
    H = R.HEAD + R.CH + 70
    seg7 = next(sg for sg in R.SEGS if sg[0] == 7)
    t0, t1, step = RANGE or (seg7[1] + 1.0, seg7[1] + 9.0, 3)
    for k, i in enumerate(frames_in(t0, t1, step)):
        f = IMGS[i]
        t = f["t"]
        canvas = Image.new("RGB", (W, H), BG)
        dr = ImageDraw.Draw(canvas)
        title_bar(dr, W, "카메라 · 라이다 캘리브레이션", "두 센서를 같은 바닥 좌표(뒷바퀴 축 중앙 기준)로 맞춘 결과", (255, 210, 90))
        img = cv2.resize(cv2.imread(str(DATA / f["file"])), (640, 360), interpolation=cv2.INTER_AREA)
        canvas.paste(R.to_pil(img), (0, R.HEAD))
        n = dr_pts_on_image(dr, t, 0, R.HEAD, 0.5)
        dr.text((12, R.HEAD + 8), f"① 카메라 영상 위 라이다 점 ({n}개, 가까울수록 노랑)", font=F_SM, fill=WHITE)
        # 카메라 아래: 보정값 표
        y = R.HEAD + 372
        rows = [("카메라 내부", "체커보드 13×9 · 30장 · 재투영 0.38 px (검증 0.44 px)"),
                ("카메라 장착", "cam_x 0.255 m · 높이 0.19 m · pitch 6.5° (타일 격자·시작선 교차 확인)"),
                ("라이다 장착", "lidar_x 0.198 m · yaw -2.0° (BEV 정합, 상자 4곳 RMS 1.05 cm)"),
                ("확인 방법", "수직인 면을 맞힌 라이다 점은 그 면이 바닥에 닿는 선에 놓여야 한다")]
        for j, (a, b) in enumerate(rows):
            dr.text((16, y + j * 30), a, font=F(17, True), fill=(255, 210, 90))
            dr.text((130, y + j * 30), b, font=F(17), fill=GREY)
        # 오른쪽: BEV + 라이다
        bev, da, ll, _ = R.bev_layers(f, seg_npz(f), BL)
        view = (bev * 0.8).astype(np.uint8)
        ox = 640 + (640 - BL.bw) // 2
        canvas.paste(R.to_pil(view), (ox, R.HEAD))
        R.draw_grid(dr, ox, BL, 0.5)
        R.draw_lidar(dr, ox, t, col=(255, 230, 90), r=3)
        R.car(dr, ox, R.latest(R.ack, t)["steer"], BL)
        dr.text((652, R.HEAD + 8), "② 바닥(BEV)으로 편 카메라 영상 + 라이다 점", font=F_SM, fill=WHITE)
        yb = R.HEAD + R.CH + 8
        dr.text((20, yb), "LIMO 장애물 앞면에 찍힌 라이다 점이 영상과 BEV 양쪽에서 장애물이 바닥에 닿는 선에 놓이면 두 센서의 좌표가 맞은 것이다.",
                font=F_SM, fill=GREY)
        foot(dr, W, H, t)
        canvas.save(OUT / VIEW / f"f_{k:05d}.png")


{"hero": hero_frames, "three_lane": three_lane_frames, "lane": lane_frames, "calib": calib_frames}[VIEW]()
print(VIEW, "done", len(list((OUT / VIEW).glob("f_*.png"))))
