"""README 수상 배지 (포스터 색: 남색 바탕 + 하늘색 선 + 금색 글자). 2배 크기로 그려 README 에서 절반 폭으로 쓴다."""
import math
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

OUT = sys.argv[1]
S = 2
W, H = 600 * S, 132 * S
FONT = "/System/Library/Fonts/AppleSDGothicNeo.ttc"  # index 6 Bold, 4 SemiBold, 2 Medium


def F(sz, idx):
    return ImageFont.truetype(FONT, sz * S, index=idx)


def lin_grad(w, h, c0, c1, horizontal=True):
    t = np.linspace(0, 1, w if horizontal else h)
    t = t[None, :, None] if horizontal else t[:, None, None]
    g = np.array(c0)[None, None] * (1 - t) + np.array(c1)[None, None] * t
    g = np.broadcast_to(g, (h, w, 3))
    return Image.fromarray(g.astype(np.uint8))


def gold_text(base, xy, text, font):
    """글자 모양 마스크에 위→아래 금색 그라데이션."""
    mask = Image.new("L", base.size, 0)
    ImageDraw.Draw(mask).text(xy, text, font=font, fill=255)
    box = mask.getbbox()
    g = Image.new("RGB", base.size)
    g.paste(lin_grad(box[2] - box[0], box[3] - box[1], (255, 236, 170), (214, 156, 52), horizontal=False), box[:2])
    base.paste(g, (0, 0), mask)


R = 22 * S
card = Image.new("RGBA", (W, H), (0, 0, 0, 0))
# 그림자
sh = Image.new("RGBA", (W, H), (0, 0, 0, 0))
ImageDraw.Draw(sh).rounded_rectangle([6 * S, 10 * S, W - 6 * S, H - 2 * S], R, fill=(5, 10, 30, 110))
card = Image.alpha_composite(card, sh.filter(ImageFilter.GaussianBlur(6 * S)))
# 바탕: 남색 그라데이션
bg = lin_grad(W, H, (12, 24, 60), (24, 44, 104)).convert("RGBA")
m = Image.new("L", (W, H), 0)
ImageDraw.Draw(m).rounded_rectangle([4 * S, 4 * S, W - 4 * S, H - 8 * S], R, fill=255)
card.paste(bg, (0, 0), m)
d = ImageDraw.Draw(card)
# 금색 테두리 + 안쪽 하늘색 얇은 선
d.rounded_rectangle([4 * S, 4 * S, W - 4 * S, H - 8 * S], R, outline=(226, 178, 74), width=3 * S)
d.rounded_rectangle([10 * S, 10 * S, W - 10 * S, H - 14 * S], R - 6 * S, outline=(70, 190, 255, 120), width=1 * S)

# 왼쪽 메달
cx, cy, r = 70 * S, (H - 8 * S) // 2 + 2 * S, 36 * S
glow = Image.new("RGBA", (W, H), (0, 0, 0, 0))
ImageDraw.Draw(glow).ellipse([cx - r - 10 * S, cy - r - 10 * S, cx + r + 10 * S, cy + r + 10 * S], fill=(255, 200, 80, 90))
card = Image.alpha_composite(card, glow.filter(ImageFilter.GaussianBlur(9 * S)))
medal = lin_grad(2 * r, 2 * r, (255, 232, 150), (196, 136, 36), horizontal=False).convert("RGBA")
mm = Image.new("L", (2 * r, 2 * r), 0)
ImageDraw.Draw(mm).ellipse([0, 0, 2 * r - 1, 2 * r - 1], fill=255)
card.paste(medal, (cx - r, cy - r), mm)
d = ImageDraw.Draw(card)
d.ellipse([cx - r + 6 * S, cy - r + 6 * S, cx + r - 6 * S, cy + r - 6 * S], outline=(255, 248, 220), width=2 * S)
# 별
pts = []
for k in range(10):
    rr = (17 if k % 2 == 0 else 7.5) * S
    a = -math.pi / 2 + k * math.pi / 5
    pts.append((cx + rr * math.cos(a), cy + rr * math.sin(a)))
d.polygon(pts, fill=(255, 252, 238))

# 글자
x0 = 128 * S
d.text((x0, 20 * S), "2026 AUTO RACE  ·  CO-SHOW", font=F(13, 6), fill=(110, 200, 255))
gold_text(card, (x0, 36 * S), "최우수상", F(40, 6))
f_sub = F(21, 4)
tw = d.textlength("최우수상", font=F(40, 6))
d.text((x0 + tw + 18 * S, 55 * S), "한국연구재단 이사장상", font=f_sub, fill=(236, 240, 250))
d.text((x0, 96 * S), "팀 FOSCAR  ·  광주 김대중컨벤션센터  2026.11.20", font=F(13, 2), fill=(160, 172, 200))

card.save(OUT)
print(OUT, card.size)
