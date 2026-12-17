"""render_lap.py 프레임 폴더 여러 개(bag 순서) → mp4 하나.
사용: python assemble.py <out.mp4> <frames_dir> [<frames_dir> ...]
- 영상은 멈추지 않는다: 미션 진입·완료는 좌측 상단 작은 알림(2.8 s), 화면 배치가 바뀔 때 0.2 s 디졸브.
- 맨 앞 제목, bag 이 바뀌는 곳 안내(2 s), 맨 끝 마무리만 큰 화면.
- 주차가 끝난 bag 은 완료 2.5 s 뒤에서 자른다 (segs.json summary.t_cut).
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

outp, dirs = sys.argv[1], [Path(d) for d in sys.argv[2:]]
FPS, W, H = 30, 1920, 758
FONT = "/System/Library/Fonts/AppleSDGothicNeo.ttc"


def F(sz, bold=False):
    return ImageFont.truetype(FONT, sz, index=6 if bold else 2)


MIS = {0: ("차선 주행", (120, 200, 255), None), 5: ("방지턱", (255, 170, 60), 5), 6: ("서행 유도선", (250, 220, 70), 6),
       3: ("보행자 · 횡단보도", (255, 110, 140), 3), 7: ("3차선 장애물 회피", (170, 130, 255), 7), 2: ("갈림길", (90, 220, 200), 2),
       8: ("라바콘 협로", (255, 150, 40), 8), 1: ("신호등", (110, 230, 110), 1), 4: ("주차 (T자)", (80, 170, 255), 4)}
WHY_S = {"distance": "거리로 진입", "line_ahead": "흰 시작선 보고 진입", "prev_exit": "앞 미션에 이어서",
         "done": "완료 신호", "line": "끝 흰 선 통과", "set": "미션 지정", "start": "출발"}
MODE_END = {4: "차선 경로가 끊겨(LOST) 멈춘 채 녹화 종료", 0: "정지 상태로 녹화 종료"}

BAGS = []
for d in dirs:
    m = json.load(open(d / "segs.json"))
    BAGS.append(dict(dir=d, segs=m["segs"], times=m["times"], sm=m.get("summary", {})))
ORDER = []
for b in BAGS:
    for sg in b["segs"]:
        if sg[0] and sg[0] not in ORDER:
            ORDER.append(sg[0])
TOTAL = len(ORDER)
TOAST_N, XF = int(2.8 * FPS), 6

ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                       "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart", outp],
                      stdin=subprocess.PIPE)


def emit(im):
    ff.stdin.write(np.asarray(im, dtype=np.uint8).tobytes())


def dim(im, a, blur=6):
    return Image.blend(im, im.filter(ImageFilter.GaussianBlur(blur)).point(lambda v: v * 0.3), a)


def toast(im, sg, prev_mid, k):
    if k >= TOAST_N:
        return im
    a_in, a_out = min(1.0, k / 8), min(1.0, (TOAST_N - k) / 12)
    a = min(a_in, a_out)
    dx = int((1 - a_in) ** 2 * -60)
    mid, t0, _, why, s = sg
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    x0, y0 = 12 + dx, 64 + 54
    if mid:
        name, col, num = MIS[mid]
        idx = ORDER.index(mid) + 1
        top, big, sub = f"MISSION 진입  {idx}/{TOTAL}", f"미션 {num} · {name}", f"{WHY_S.get(why, why)} · s = {s:.2f} m"
    else:
        name, col, num = MIS.get(prev_mid, MIS[0])
        top, big, sub = "MISSION 완료 ✓", f"미션 {num} · {name}", "→ 차선 주행으로 복귀"
    wbox = max(d.textlength(big, font=F(26, True)), d.textlength(sub, font=F(17))) + 44
    d.rounded_rectangle([x0, y0, x0 + wbox, y0 + 100], radius=12, fill=(12, 14, 18, int(225 * a)), outline=col + (int(255 * a),), width=2)
    d.rectangle([x0 + 2, y0 + 14, x0 + 8, y0 + 86], fill=col + (int(255 * a),))
    d.text((x0 + 22, y0 + 9), top, font=F(16, True), fill=(170, 176, 184, int(255 * a)))
    d.text((x0 + 22, y0 + 32), big, font=F(26, True), fill=col + (int(255 * a),))
    d.text((x0 + 22, y0 + 70), sub, font=F(17), fill=(200, 205, 212, int(255 * a)))
    return Image.alpha_composite(im.convert("RGBA"), ov).convert("RGB")


def big_text(im, lines, a):
    img = dim(im, a)
    d = ImageDraw.Draw(img)
    y = 230
    for txt, sz, bold, col in lines:
        d.text((W / 2 - 560, y), txt, font=F(sz, bold), fill=col)
        y += sz + 26
    return img


def raw(b, i):
    return Image.open(b["dir"] / f"raw_{i:05d}.png").convert("RGB")


# 제목
first = raw(BAGS[0], 0)
names = "  +  ".join(b["sm"].get("name", b["dir"].name) for b in BAGS)
for k in range(int(2.5 * FPS)):
    img = dim(first, 1.0, 8)
    d = ImageDraw.Draw(img)
    d.text((W / 2 - 560, 210), "자율주행 한 바퀴 · 인지 → 판단 → 제어", font=F(60, True), fill=(240, 242, 245))
    d.text((W / 2 - 560, 310), "rosbag  " + names, font=F(28), fill=(170, 176, 184))
    x = W / 2 - 560
    for mid in ORDER:
        name, col, _ = MIS[mid]
        tw = d.textlength(name, font=F(24, True)) + 36
        d.rounded_rectangle([x, 410, x + tw, 456], radius=10, fill=col)
        d.text((x + 18, 418), name, font=F(24, True), fill=(15, 15, 15))
        x += tw + 14
    d.text((W / 2 - 560, 490), "평상시 = 차선 인지·판단·제어 3패널  /  미션 구간 = 미션 전용 3패널", font=F(26), fill=(150, 156, 164))
    emit(Image.blend(Image.new("RGB", (W, H)), img, min(1.0, k / 10)))
title_last = img
for k in range(10):
    emit(Image.blend(title_last, first, (k + 1) / 10))

prev_tail = None
for bi, b in enumerate(BAGS):
    segs, times = b["segs"], b["times"]
    t_cut = b["sm"].get("t_cut")
    n = len(times) if t_cut is None else sum(1 for t in times if t <= t_cut)
    starts = {}
    for si, sg in enumerate(segs[1:], 1):
        i0 = next((i for i, t in enumerate(times) if t >= sg[1]), None)
        if i0 is not None and i0 < n:
            starts[i0] = si
    if bi > 0:   # bag 바뀌는 곳 안내
        pb = BAGS[bi - 1]
        sm = pb["sm"]
        first_mid = next((sg[0] for sg in segs if sg[0]), 0)
        lines = [(f"bag 끝 · {sm.get('name', '')} ({sm.get('dur', 0):.1f} s)", 44, True, (240, 242, 245))]
        if sm.get("last_mode") in MODE_END and sm.get("last_mid"):
            lines.append((f"마지막 미션 {MIS[sm['last_mid']][0]} · " + MODE_END[sm["last_mode"]], 26, False, (200, 205, 212)))
        lines.append((f"이어서: 미션 {MIS[first_mid][2]} {MIS[first_mid][0]}" if first_mid else "이어서", 38, True, MIS[first_mid][1]))
        lines.append((f"같은 날 따로 녹화한 시도  ·  rosbag {b['sm'].get('name', b['dir'].name)}", 26, False, (170, 176, 184)))
        nxt = raw(b, 0)
        for k in range(int(2.0 * FPS)):
            emit(big_text(prev_tail, lines, min(1.0, k / 10)))
        last_card = big_text(prev_tail, lines, 1.0)
        for k in range(10):
            emit(Image.blend(last_card, nxt, (k + 1) / 10))
    act, prev_im = None, None
    for i in range(n):
        im = raw(b, i)
        if i in starts:
            si = starts[i]
            act = (i, segs[si], segs[si - 1][0], prev_im)
        out_im = im
        if act:
            k = i - act[0]
            if k < XF and act[3] is not None:
                out_im = Image.blend(act[3], im, (k + 1) / (XF + 1))
            out_im = toast(out_im, act[1], act[2], k)
            if k >= TOAST_N:
                act = None
        emit(out_im)
        prev_im = im
    prev_tail = prev_im

# 마무리
sm = BAGS[-1]["sm"]
if sm.get("park"):
    lines = [(sm["park"][0], 64, True, (120, 255, 160)), (sm["park"][1], 28, False, (220, 224, 230))]
else:
    lines = [(f"bag 끝 · {sm.get('name', '')} ({sm.get('dur', 0):.1f} s)", 52, True, (240, 242, 245))]
    if sm.get("last_mode") in MODE_END and sm.get("last_mid"):
        lines.append((f"마지막 미션 {MIS[sm['last_mid']][0]} · " + MODE_END[sm["last_mode"]], 28, False, (200, 205, 212)))
lines.append(("미션 " + str(TOTAL) + "개: " + " · ".join(MIS[m][0] for m in ORDER), 26, False, (150, 156, 164)))
for k in range(int(3.0 * FPS)):
    emit(big_text(prev_tail, lines, min(1.0, k / 12)))
ff.stdin.close()
ff.wait()
print("ok", outp)
