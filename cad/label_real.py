"""Writes part names next to the section, mechanism and exploded pictures. Needs pillow."""
import json
import os

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "renders_real")
W, H, INK = 1920, 1080, (25, 60, 130)
TITLE = {"section_shoulder": "Shoulder joint, cut through the middle", "section_elbow": "Elbow joint, cut through the middle", "section_finger_hinge": "One finger hinge, cut through the pin",
         "exploded_finger_hinge": "Index finger, middle joint taken apart", "hand_mechanism": "Hand mechanism without skin"}


def font(size):
    for f in ("/System/Library/Fonts/Helvetica.ttc", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


for name, title in TITLE.items():
    src = os.path.join(HERE, name + ".labels.json")
    pts = json.load(open(src))
    im = Image.open(os.path.join(HERE, name + ".png")).convert("RGB")
    d, f = ImageDraw.Draw(im), font(27)
    order = sorted(pts.items(), key=lambda q: q[1][0])
    left = {t for t, _ in order[:len(order) // 2]}
    for on_left in (True, False):
        side = sorted((p[1], p[0], t) for t, p in pts.items() if (t in left) == on_left)
        gap = min(110, (H - 230) / max(1, len(side) - 1))
        y = min(max(130, sum(s[0] for s in side) / len(side) - gap * (len(side) - 1) / 2), H - 60 - gap * (len(side) - 1))
        for k, (py, px, text) in enumerate(side):
            ty, w = y + k * gap, d.textlength(text, font=f)
            x0 = 50 if on_left else W - 50 - w
            edge = x0 + w + 14 if on_left else x0 - 14
            d.line([(edge, ty), (px, py)], fill=INK, width=3)
            d.ellipse([px - 6, py - 6, px + 6, py + 6], fill=INK, outline="white", width=2)
            d.rounded_rectangle([x0 - 14, ty - 23, x0 + w + 14, ty + 23], 8, fill="white", outline=INK, width=2)
            d.text((x0, ty), text, font=f, fill=(20, 24, 32), anchor="lm")
    d.text((50, 50), title, font=font(38), fill=(20, 24, 32), anchor="lm")
    im.save(os.path.join(HERE, name + "_labelled.png"))
    os.remove(src)
