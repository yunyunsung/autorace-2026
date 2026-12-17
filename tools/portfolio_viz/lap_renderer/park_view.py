"""미션 4(주차) 화면. 판단 지도 = 주차 좌표계 P (원점 = 시작선 중심, x = 회랑 진행, y = 왼쪽).
칸 선 = ar_parking ParkingMapConfig 도면값, 차 자세·상태·진행도 = /parking/debug, 라이다 = points_base 를 그 시각 자세로 옮긴 것,
칸 판정·모서리 여유 = race.log 의 parking 로그.
"""
import bisect
import math
import re

import cv2
import numpy as np
from PIL import Image

COL = (80, 170, 255)
STATE_KO = [("approach", "접근"), ("track", "경로 추종"), ("stopping", "정지"), ("done", "완료")]


def P(X, Y):   # 도면 (DXF) → P
    return X - 5.630, -(Y - 1.160)


COLS_X = [P(x, 0)[0] for x in (6.100, 6.620, 7.140, 7.660)]
Y_TOP, Y_MID, Y_BOT = P(0, 1.430)[1], P(0, 2.040)[1], P(0, 2.650)[1]
LANE_N = P(0, 0.910)[1]
X_CORR = P(4.130, 0)[0]
MX0, MX1, MY0, MY1 = -1.05, 2.25, 0.45, -1.85
SC = 180.0


class ParkView:
    def __init__(self, D, log_lines, t0e):
        self.D = D
        self.dbg = []
        for m in D.get("/parking/debug", []):
            s = m["v"]
            if not s.strip():
                continue
            r = dict(t=m["t"], st=s.split()[0])
            for key in ("x", "y", "yaw", "v", "steer"):
                mm = re.search(rf"\b{key}=([-+\d.]+)", s)
                r[key] = float(mm.group(1)) if mm else 0.0
            mm = re.search(r"s=([\d.]+)/([\d.]+)", s)
            r["s"], r["stot"] = (float(mm.group(1)), float(mm.group(2))) if mm else (0, 1)
            self.dbg.append(r)
        self.ok = bool(self.dbg)
        if not self.ok:
            return
        self.dt = [d["t"] for d in self.dbg]
        ms = D["/ar/mission_state"]
        self.t_mis = next((m["t"] for m in ms if m["mid"] == 4), self.dbg[0]["t"])
        dn = D.get("/ar/mission/parking/done", [])
        self.t_done = dn[0]["t"] if dn else None
        self.t_stop = next((d["t"] for d in self.dbg if d["st"] == "stopping"), None)
        self.t_col, self.hit, self.chosen, self.margin, self.out_n = None, None, None, None, None
        for ln in log_lines:
            if "[parking]" not in ln:
                continue
            m = re.search(r"\[(\d{10}\.\d+)\].*column (\d) chosen.*hit ratio ([\d.]+)/([\d.]+)/([\d.]+)", ln)
            if m and self.t_col is None:
                self.t_col = float(m.group(1)) - t0e
                self.chosen = int(m.group(2))
                self.hit = tuple(float(m.group(k)) for k in (3, 4, 5))
            m = re.search(r"모서리 여유 앞왼 ([\d.]+) 앞오른 ([\d.]+) 뒤왼 ([\d.]+) 뒤오른 ([\d.]+) m \(밖 (\d+)곳\)", ln)
            if m:
                self.margin = tuple(float(m.group(k)) for k in range(1, 5))
                self.out_n = int(m.group(5))
        fin = [d for d in self.dbg if d["st"] in ("stopping", "done")]
        self.goal = (fin[-1]["x"], fin[-1]["y"], fin[-1]["yaw"]) if fin else None
        self.odom, self.cmd = D["/odom"], D.get("/ar/cmd/parking", [])
        lidar = D.get("/ar/lidar/points_base", [])
        self.acc = []
        for sc in lidar:
            if sc["t"] < self.t_mis - 0.5:
                continue
            d = self.pose(sc["t"])
            if d is None or abs(d["t"] - sc["t"]) > 0.3:
                continue
            c, s = math.cos(math.radians(d["yaw"])), math.sin(math.radians(d["yaw"]))
            self.acc.append((sc["t"], [(d["x"] + c * x - s * y, d["y"] + s * x + c * y)
                                       for x, y in zip(sc["x"], sc["y"]) if 0.12 < math.hypot(x, y) < 2.5]))
        self.t_end_plot = (self.t_done or self.dbg[-1]["t"]) + 2.5

    def pose(self, t):
        i = bisect.bisect_right(self.dt, t) - 1
        return self.dbg[i] if i >= 0 else None

    def summary(self):
        if self.t_done is None:
            return None
        s = "주차 완료 ✓"
        if self.chosen:
            blocked = [str(k + 1) for k in range(3) if self.hit and self.hit[k] >= 0.5]
            s2 = (("·".join(blocked) + "열 막힘 → ") if blocked else "") + f"빈 {self.chosen}열에 주차"
        else:
            s2 = "칸 안에 주차"
        if self.margin:
            s2 += f"  ·  모서리 밖 {self.out_n}곳 (최소 여유 {min(self.margin):.2f} m)"
        return s, s2

    def render(self, canvas, dr, ctx, H, F):
        """F = 글꼴·색·그림 도구 묶음 (render_lap 에서 넘김)."""
        f, seg, t = ctx["f"], ctx["seg"], ctx["t"]
        HEAD, CH, PW, IY, INFO = H["HEAD"], H["CH"], H["PW"], H["IY"], H["INFO"]
        WHITE, GREY, DIM = F["WHITE"], F["GREY"], F["DIM"]
        d = self.pose(t)
        st = d["st"] if d else ("approach" if t >= self.t_mis else "watch")
        if self.t_done is not None and t >= self.t_done:
            st = "done"
        a = ctx["a"]
        F["header"](dr, [("① 인지", "Perception · 칸 선 · 시작선"), ("② 판단", "Planning · 빈 칸 고르기"), ("③ 제어", "Control · T자 주차")],
                    accent=COL)
        img = cv2.resize(cv2.imread(str(F["data"] / f["file"])), (640, 360), interpolation=cv2.INTER_AREA)
        F["put_alpha"](img, seg["da"], F["C_DA"], 0.30)
        F["put_alpha"](img, seg["ll"], F["C_LL"], 0.85)
        F["put_alpha"](img, seg["sl"], F["C_SL"], 0.85)
        canvas.paste(F["to_pil"](img), (0, HEAD))
        tag = "MISSION 4 · 주차"
        tw = dr.textlength(tag, font=F["F_L"])
        dr.rounded_rectangle([10, HEAD + 10, 30 + tw, HEAD + 44], radius=8, fill=(0, 0, 0), outline=COL, width=2)
        dr.text((20, HEAD + 14), tag, font=F["F_L"], fill=COL)
        dr.text((PW - 150, HEAD + 16), f"구간 {max(0, t - self.t_mis):4.1f} s", font=F["F_M"], fill=WHITE)
        tw_, th_ = 200, 112
        for k, (key, c, name) in enumerate([("da", F["C_DA"], "주행 가능 영역"), ("ll", F["C_LL"], "칸 선 (차선 마스크)"),
                                            ("sl", F["C_SL"], "시작선 (흰 가로선)")]):
            th = np.zeros((360, 640, 3), np.uint8)
            th[seg[key].astype(bool)] = c
            th = cv2.resize(th, (tw_, th_), interpolation=cv2.INTER_AREA)
            x0, y0 = 10 + k * (tw_ + 15), HEAD + 382
            canvas.paste(Image.fromarray(th), (x0, y0))
            dr.rectangle([x0 - 1, y0 - 1, x0 + tw_, y0 + th_], outline=(70, 75, 84))
            dr.text((x0 + 4, y0 + th_ + 8), name, font=F["F_M"], fill=c)
        dr.text((10, HEAD + 362), "테이프는 HybridNets 마스크로 본다 (조명이 바뀌어도 안정)", font=F["F_S"], fill=DIM)
        # ② 지도
        ox = PW
        dr.rectangle([ox + 10, HEAD + 6, ox + PW - 10, HEAD + CH - 6], fill=(22, 25, 30), outline=(55, 60, 68))
        dr.text((ox + 20, HEAD + 14), "주차장 지도 (위에서 본 모습, 시작선 = 0)", font=F["F_L"], fill=WHITE)
        dr.text((ox + 20, HEAD + 42), "차 위치 = 시작선으로 잡고, 칸 선과 맞춰 계속 보정", font=F["F_S"], fill=GREY)

        def L(x, y):
            return ox + 20 + (x - MX0) * SC, HEAD + 70 + (MY0 - y) * SC
        dr.polygon([L(max(X_CORR, MX0), 0.25), L(MX1, 0.25), L(MX1, -0.25), L(max(X_CORR, MX0), -0.25)], fill=(32, 36, 42))
        dr.line([L(max(X_CORR, MX0), LANE_N), L(MX1, LANE_N)], fill=(220, 190, 60), width=3)
        dr.line([L(0, 0.25), L(0, -0.25)], fill=(245, 245, 245), width=5)
        dr.text((L(0, 0.25)[0] - 22, L(0, 0.25)[1] - 24), "시작선", font=F["F_S"], fill=WHITE)
        occ = self.t_col is not None and t >= self.t_col
        for k in range(3):
            xa, xb = COLS_X[k], COLS_X[k + 1]
            if occ:
                colr = (90, 40, 44) if self.hit[k] >= 0.5 else ((30, 70, 50) if k + 1 == self.chosen else (36, 40, 46))
                dr.polygon([L(xa, Y_TOP), L(xb, Y_TOP), L(xb, Y_MID), L(xa, Y_MID)], fill=colr)
            cx_, cy_ = L((xa + xb) / 2, Y_BOT - 0.04)
            lab = f"{k + 1}열"
            dr.text((cx_ - dr.textlength(lab, font=F["F_M"]) / 2, cy_), lab, font=F["F_M"], fill=WHITE)
            if occ:
                j = "막힘" if self.hit[k] >= 0.5 else ("빈 칸 → 여기" if k + 1 == self.chosen else "빔")
                c2 = (255, 110, 110) if self.hit[k] >= 0.5 else (120, 255, 160)
                dr.text((cx_ - dr.textlength(j, font=F["F_L"]) / 2, cy_ + 24), j, font=F["F_L"], fill=c2)
                hr = f"막힘 {self.hit[k]:.2f}"
                dr.text((cx_ - dr.textlength(hr, font=F["F_S"]) / 2, cy_ + 52), hr, font=F["F_S"], fill=GREY)
        for k, x in enumerate(COLS_X):
            dr.line([L(x, Y_TOP), L(x, Y_BOT)], fill=(240, 140, 60) if k in (0, 3) else (240, 240, 240), width=3)
        dr.line([L(COLS_X[0], Y_TOP), L(COLS_X[3], Y_TOP)], fill=(240, 240, 240), width=3)
        dr.line([L(COLS_X[0], Y_MID), L(COLS_X[3], Y_MID)], fill=(240, 240, 240), width=3)
        dr.line([L(COLS_X[0], Y_BOT), L(COLS_X[3], Y_BOT)], fill=(240, 140, 60), width=3)
        dr.text((L(COLS_X[0], Y_TOP)[0] - 46, L(0, (Y_TOP + Y_MID) / 2)[1] - 10), "1행", font=F["F_S"], fill=DIM)
        dr.text((L(COLS_X[0], Y_MID)[0] - 46, L(0, (Y_MID + Y_BOT) / 2)[1] - 10), "2행", font=F["F_S"], fill=DIM)
        for ts_, pts in self.acc:
            if ts_ > t:
                break
            now = t - ts_ < 0.12
            for x, y in pts[::1 if now else 3]:
                if MX0 < x < MX1 and MY1 < y < MY0:
                    u, v = L(x, y)
                    r = 3 if now else 1
                    dr.ellipse([u - r, v - r, u + r, v + r], fill=((200, 255, 120) if now else (200, 175, 70)))
        trail = [L(q["x"], q["y"]) for q in self.dbg if q["t"] <= t]
        if len(trail) > 1:
            dr.line(trail, fill=(40, 200, 255), width=3)

        def car_poly(x, y, yaw):
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            return [(x + c * a_ - s * b_, y + s * a_ + c * b_) for a_, b_ in [(0.26, 0.11), (0.26, -0.11), (-0.06, -0.11), (-0.06, 0.11)]]
        if d:
            dr.polygon([L(*p) for p in car_poly(d["x"], d["y"], d["yaw"])], fill=(70, 76, 86), outline=WHITE)
            fx, fy = d["x"] + 0.30 * math.cos(math.radians(d["yaw"])), d["y"] + 0.30 * math.sin(math.radians(d["yaw"]))
            dr.line([L(d["x"], d["y"]), L(fx, fy)], fill=F["C_ARC"], width=3)
        if occ and self.goal:
            dr.polygon([L(*p) for p in car_poly(*self.goal)], outline=(120, 255, 160))
        if self.t_col is not None:
            note = f"라이다로 1행 빈 칸 판정 → {self.chosen}열 결정 (t = {self.t_col:.1f} s)" if occ else "라이다 스캔을 모아 1행 칸마다 막힘 / 빔 판정 중"
        else:
            note = "칸 선과 맞춰 위치 보정하며 계획 경로 추종"
        dr.text((ox + 20, HEAD + CH - 30), note, font=F["F_M"], fill=(120, 255, 160) if occ else GREY)
        # ③
        x3 = 2 * PW
        t0g = self.t_mis - 0.5
        marks = []
        if self.t_col is not None:
            marks.append((self.t_col, (120, 255, 160), f"{self.chosen}열 결정"))
        if self.t_stop is not None:
            marks.append((self.t_stop, (255, 230, 120), "목표 도착"))
        F["graph"](dr, (x3 + 10, HEAD + 6, x3 + PW - 10, HEAD + 300), t0g, self.t_end_plot, t,
                   [(F["series"](self.odom, "v", t0g, self.t_end_plot), F["C_SPEED"], 3, "실제 속도"),
                    (F["series"](self.cmd, "v", t0g, self.t_end_plot), F["C_CMD"], 2, "명령 속도")],
                   -0.05, 0.6, yticks=(0, 0.2, 0.4, 0.6), vmarks=marks, title="속도 [m/s]")
        order = [s for s, _ in STATE_KO]
        cur = order.index(st) if st in order else -1
        bx, by, bw = x3 + 20, HEAD + 320, 140
        for k, (s, nm) in enumerate(STATE_KO):
            on = k == cur
            x = bx + k * (bw + 14)
            dr.rounded_rectangle([x, by, x + bw, by + 46], radius=10, fill=(COL if on else (36, 40, 48)), outline=(80, 86, 96))
            dr.text((x + bw / 2 - dr.textlength(nm, font=F["F_L"]) / 2, by + 10), nm, font=F["F_L"], fill=((10, 10, 10) if on else GREY))
            if k < 3:
                dr.text((x + bw + 1, by + 9), "›", font=F["F_L"], fill=DIM)
        prog = 0 if not d else min(1, d["s"] / max(d["stot"], 1e-3))
        if st == "done":
            prog = 1
        dr.text((x3 + 20, HEAD + 390), "계획 경로 진행", font=F["F_M"], fill=GREY)
        dr.rectangle([x3 + 160, HEAD + 394, x3 + 600, HEAD + 412], outline=GREY)
        dr.rectangle([x3 + 162, HEAD + 396, x3 + 162 + 436 * prog, HEAD + 410], fill=COL)
        dr.text((x3 + 20, HEAD + 420), "왼쪽 붙기 → 우회전 → 칸 안 직진", font=F["F_S"], fill=DIM)
        F["steer_gauge"](dr, x3 + 330, HEAD + 480, a["steer"])
        dr.text((x3 + 20, HEAD + 460), "/ar/cmd/parking", font=F["F_M"], fill=GREY)
        dr.text((x3 + 20, HEAD + 488), f"{a['v']:.2f} m/s", font=F["F_L"], fill=WHITE)
        lines = [[("칸 선 = 차선 마스크, 시작선 = 흰 가로선 마스크", F["F_L"], WHITE), ("카메라 → 바닥으로 펴서 도면의 선과 맞춘다", F["F_M"], GREY)],
                 [("앞 열이 막히고 다음 열이 비면 그 열로", F["F_L"], WHITE), ("빨강 = 막힘 (옆 차), 초록 = 빈 칸 · 노란 점 = 라이다", F["F_M"], GREY)]]
        if st == "done" and self.margin:
            lines.append([(f"주차 완료 ✓  모서리 밖 {self.out_n}곳", F["F_L"], (120, 255, 160)),
                          ("앞왼 {:.3f} · 앞오른 {:.3f} · 뒤왼 {:.3f} · 뒤오른 {:.3f} m".format(*self.margin), F["F_M"], GREY)])
        else:
            lines.append([("칸을 보며 조향을 더 주거나 덜 준다", F["F_L"], WHITE), ("회전 전 0.2 m/s 까지 미리 감속, 회전반경 0.50 m", F["F_M"], GREY)])
        F["info3"](dr, lines)
