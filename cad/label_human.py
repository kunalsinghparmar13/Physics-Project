"""Adds part names to the inside views, using positions saved by the renderer. Needs pillow."""
import json
import os

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "renders_human")
W, H = 1920, 1080


def font(size):
    for f in ("/System/Library/Fonts/Helvetica.ttc", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


for name in ("arm_inside", "hand_mechanism"):
    pts = json.load(open(os.path.join(HERE, name + ".labels.json")))
    im = Image.open(os.path.join(HERE, name + ".png")).convert("RGB")
    d, f = ImageDraw.Draw(im), font(27)
    mid = sorted(p[0] for p in pts.values())[len(pts) // 2]
    for left in (True, False):
        side = sorted([(p[1], p[0], t) for t, p in pts.items() if (p[0] < mid) == left])
        gap = min(110, (H - 160) / max(1, len(side)))
        y = max(60, sum(s[0] for s in side) / len(side) - gap * (len(side) - 1) / 2)
        y = min(y, H - 60 - gap * (len(side) - 1))
        for k, (py, px, text) in enumerate(side):
            ty, w = y + k * gap, d.textlength(text, font=f)
            x0 = 40 if left else W - 40 - w
            edge = x0 + w + 14 if left else x0 - 14
            d.line([(edge, ty), (px, py)], fill=(25, 60, 130), width=3)
            d.ellipse([px - 6, py - 6, px + 6, py + 6], fill=(25, 60, 130), outline="white", width=2)
            d.rounded_rectangle([x0 - 14, ty - 23, x0 + w + 14, ty + 23], 8, fill="white", outline=(25, 60, 130), width=2)
            d.text((x0, ty), text, font=f, fill=(20, 24, 32), anchor="lm")
    im.save(os.path.join(HERE, name + "_labelled.png"))
    os.remove(os.path.join(HERE, name + ".labels.json"))
