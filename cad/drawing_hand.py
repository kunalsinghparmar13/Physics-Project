"""Dimensioned drawing of the SCARA arm with hand (A3, mm): top view, front view and a
palm view. Reads the constants block of build_scara_hand.py. Hand shown with straight fingers.

Run:  python cad/drawing_hand.py     (needs matplotlib)
Out:  cad/scara_hand_drawing.pdf and .png
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                        # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = open(os.path.join(HERE, "build_scara_hand.py")).read()
exec(SRC.split("# === CONSTANTS START ===")[1].split("# === CONSTANTS END ===")[0])

INK, DIMC, FS = "#111111", "#1f4e9c", 8.5
GREY, BLUE, ORANGE, STEEL, HAND = "#c9ccd2", "#c9d8f5", "#f8d9b8", "#e6e8eb", "#f1f2f4"


def rect(ax, x0, x1, y0, y1, fc="none", r=0, **k):
    k = {"ec": INK, "lw": 1.0, **k}
    if r:
        ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle=f"round,pad=0,rounding_size={r}", fc=fc, **k))
    else:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=fc, **k))


def bar(ax, x0, x1, w, fc):
    """Flat bar with true semicircular ends centred on x0 and x1."""
    a = [math.pi * k / 40 for k in range(41)]
    pts = [(x1 + w / 2 * math.sin(t), -w / 2 * math.cos(t)) for t in a] + [(x0 - w / 2 * math.sin(t), w / 2 * math.cos(t)) for t in a]
    ax.add_patch(Polygon(pts, fc=fc, ec=INK, lw=1))


def hdim(ax, x1, x2, y, text, y1=None, y2=None):
    for x, s in ((x1, y1), (x2, y2)):
        if s is not None:
            ax.plot([x, x], [s, y + math.copysign(4, y - s)], color=DIMC, lw=0.5)
    ax.annotate("", (x1, y), (x2, y), arrowprops=dict(arrowstyle="<|-|>", color=DIMC, lw=0.7, shrinkA=0, shrinkB=0))
    ax.text((x1 + x2) / 2, y + 3, text, ha="center", va="bottom", color=DIMC, fontsize=FS)


def vdim(ax, y1, y2, x, text, x1=None, x2=None):
    for y, s in ((y1, x1), (y2, x2)):
        if s is not None:
            ax.plot([s, x + math.copysign(4, x - s)], [y, y], color=DIMC, lw=0.5)
    ax.annotate("", (x, y1), (x, y2), arrowprops=dict(arrowstyle="<|-|>", color=DIMC, lw=0.7, shrinkA=0, shrinkB=0))
    ax.text(x - 3, (y1 + y2) / 2, text, ha="right", va="center", color=DIMC, fontsize=FS, rotation=90)


def note(ax, xy, txt, text, ha="left"):
    ax.annotate(text, xy, txt, fontsize=FS, color=DIMC, ha=ha, va="center",
                arrowprops=dict(arrowstyle="-|>", color=DIMC, lw=0.6))


def axis(ax, x, y0, y1):
    ax.plot([x, x], [y0, y1], color="#888", lw=0.6, ls="-.")


def top_view(ax):
    ax.set_title("TOP VIEW  (theta1 = theta2 = 0)", fontsize=10, loc="left")
    b, tool = BASE_SIZE / 2, L1 + L2
    rect(ax, -b, b, -b, b, GREY, BASE_CORNER_R)
    o = b - BOLT_INSET
    for x in (-o, o):
        for y in (-o, o):
            ax.add_patch(Circle((x, y), BOLT_D / 2, fc="white", ec=INK, lw=0.7))
    px, py = tool + PALM_OFFSET[0], PALM_OFFSET[1]
    rect(ax, px - PALM_T / 2, px + PALM_T / 2, py - PALM_W / 2, py + PALM_W / 2, HAND, 9, ls="--", lw=0.8)
    bar(ax, 0, L1, LINK1_W, BLUE)
    bar(ax, L1, tool, LINK2_W, ORANGE)
    ax.add_patch(Circle((tool, 0), COLLAR_OD / 2, fc=STEEL, ec=INK, lw=0.8))
    for x in (0, L1, tool):
        ax.add_patch(Circle((x, 0), ARM_PIN_D / 2, fc="white", ec=INK, lw=1))
        axis(ax, x, -16, 16)
        ax.plot([x - 16, x + 16], [0, 0], color="#888", lw=0.6, ls="-.")
    hdim(ax, 0, L1, -128, f"{L1:.0f}  shoulder to elbow", -18, -18)
    hdim(ax, L1, tool, -128, f"{L2:.0f}  elbow to tool axis", -18, -18)
    hdim(ax, 0, tool, -152, f"{tool:.0f}  maximum reach", -18, -18)
    hdim(ax, -b, b, 114, f"{BASE_SIZE:.0f} sq", b, b)
    note(ax, (L1 + 5, 6), (L1 + 5, 80), f"2x Ø{ARM_PIN_D:.0f} joint pins, Ø{ARM_HOLE_D} holes")
    note(ax, (5, 6), (L1 + 3, 76), "")
    note(ax, (o + 3, o + 3), (112, 118), f"4x Ø{BOLT_D:.0f}, {BOLT_INSET:.0f} from edges")
    note(ax, (px + 4, py + 38), (px + 40, py + 62), "palm below (hidden)")
    note(ax, (tool + 12, 12), (tool + 40, 45), f"Ø{COLLAR_OD:.0f} collar")
    ax.text(150, 0, f"LINK 1   {LINK1_W:.0f} wide", ha="center", va="center", fontsize=8)
    ax.text(400, 0, f"LINK 2   {LINK2_W:.0f} wide", ha="center", va="center", fontsize=8)
    ax.set_xlim(-150, 620)
    ax.set_ylim(-165, 135)


def finger(ax, c, d, lengths, side):
    """Straight finger outline, c = centre line."""
    z, r = PALM_Z[0], d / 2
    s, total = 0, sum(lengths)
    for i, n in enumerate(lengths):
        r0, r1 = r - FINGER_TAPER * s / total, r - FINGER_TAPER * (s + n) / total
        a = [(c + r0 * math.cos(math.pi * k / 20), z + r0 * math.sin(math.pi * k / 20)) for k in range(21)]
        if i == 2:
            a += [(c - r1 * math.cos(math.pi * k / 20), z - n + r1 - r1 * math.sin(math.pi * k / 20)) for k in range(21)]
        else:
            a += [(c - r1, z - n + r1 + JOINT_GAP), (c + r1, z - n + r1 + JOINT_GAP)]
            rect(ax, c - 3.5, c + 3.5, z - n, z - n + r1 + JOINT_GAP, "#555", lw=0.5)
        ax.add_patch(Polygon(a, fc=HAND, ec=INK, lw=0.9))
        if side:
            ax.add_patch(Circle((c, z), HAND_PIN_D / 2, fc=STEEL, ec=INK, lw=0.7))
        else:
            ax.plot([c - r0 - 1, c + r0 + 1], [z, z], color=INK, lw=0.7)
        z, s = z - n, s + n


def front_view(ax):
    ax.set_title("FRONT VIEW  (looking along +Y, quill raised, thumb left out, fingers straight)", fontsize=10, loc="left")
    b, tool = BASE_SIZE / 2, L1 + L2
    rect(ax, -b, b, 0, BASE_T, GREY)
    rect(ax, -FLANGE_D / 2, FLANGE_D / 2, BASE_T, BASE_T + FLANGE_T, GREY)
    rect(ax, -COLUMN_D / 2, COLUMN_D / 2, BASE_T, COLUMN_TOP, GREY)
    rect(ax, -SHOULDER_SPACER_D / 2, SHOULDER_SPACER_D / 2, *SHOULDER_SPACER_Z, STEEL)
    rect(ax, -LINK1_W / 2, L1 + LINK1_W / 2, *LINK1_Z, BLUE)
    rect(ax, L1 - ELBOW_SPACER_D / 2, L1 + ELBOW_SPACER_D / 2, *ELBOW_SPACER_Z, STEEL)
    rect(ax, tool - SHAFT_D / 2, tool + SHAFT_D / 2, *SHAFT_Z, STEEL)
    rect(ax, L1 - LINK2_W / 2, tool + LINK2_W / 2, *LINK2_Z, ORANGE)
    rect(ax, tool - COLLAR_OD / 2, tool + COLLAR_OD / 2, *COLLAR_Z, STEEL)
    for x, z in ((0, SHOULDER_PIN_Z), (L1, ELBOW_PIN_Z)):
        rect(ax, x - ARM_PIN_D / 2, x + ARM_PIN_D / 2, *z, ls="--", lw=0.8)
    px = tool + PALM_OFFSET[0]
    rect(ax, px - 16, tool + 16, WRIST_Z[0] + 7, WRIST_Z[1], "#777")
    rect(ax, px - 11, px + 11, WRIST_Z[0], WRIST_Z[0] + 7, "#777")
    rect(ax, px - PALM_T / 2, px + PALM_T / 2, PALM_BODY_BOTTOM, PALM_Z[1], HAND, 2)
    y, d, lengths, _ = FINGERS["Middle"]
    finger(ax, px, d, lengths, True)
    tip = PALM_Z[0] - sum(lengths)
    for x in (0, L1, tool):
        axis(ax, x, -8, 440)
    ax.plot([tool - 7, tool + 7], [PINCH_Z] * 2, color="#c00", lw=1)
    ax.plot([tool] * 2, [PINCH_Z - 7, PINCH_Z + 7], color="#c00", lw=1)
    ax.text(tool + 10, PINCH_Z, f"pinch point (TCP)\nZ {PINCH_Z:g}", color="#c00", fontsize=8, va="center")
    hdim(ax, 0, L1, 446, f"{L1:.0f}")
    hdim(ax, L1, tool, 446, f"{L2:.0f}")
    vdim(ax, BASE_T, COLUMN_TOP, -128, f"{COLUMN_TOP - BASE_T:.0f}  column", -FLANGE_D / 2, -COLUMN_D / 2)
    vdim(ax, 0, COLUMN_TOP, -152, f"{COLUMN_TOP:.0f}  column top", -b, -COLUMN_D / 2)
    vdim(ax, 0, BASE_T, -112, f"{BASE_T:.0f}", -b, -b)
    vdim(ax, tip, PALM_Z[1], 365, f"{PALM_Z[1] - tip:.0f}  hand length", px - 8, px - 12)
    vdim(ax, PALM_Z[0], PALM_Z[1], 398, f"{PALM_Z[1] - PALM_Z[0]:.0f}", px - 9, px - 12)
    vdim(ax, tip, PALM_Z[0], 398, f"{PALM_Z[0] - tip:.0f}")
    vdim(ax, 0, tip, 398, f"{tip:.0f}")
    vdim(ax, *LINK1_Z, 225, f"{LINK1_Z[1] - LINK1_Z[0]:.0f}")
    vdim(ax, *LINK2_Z, 455, f"{LINK2_Z[1] - LINK2_Z[0]:.0f}")
    note(ax, (8, 282), (60, 250), f"Ø{ARM_PIN_D:.0f} shoulder pin")
    note(ax, (L1 - 8, 303), (L1 - 60, 262), f"Ø{ARM_PIN_D:.0f} elbow pin", "right")
    note(ax, (tool + 8, 405), (tool + 25, 415), f"Ø{SHAFT_D:.0f} shaft\ntravel {-Z_TRAVEL[0]:.0f}")
    note(ax, (45, 120), (80, 120), f"Ø{COLUMN_D:.0f}")
    ax.plot([-170, 610], [0, 0], color=INK, lw=0.6)
    ax.set_xlim(-175, 620)
    ax.set_ylim(-20, 475)


def palm_view(ax):
    ax.set_title("PALM VIEW  (looking along -X, thumb left out)", fontsize=10, loc="left")
    w = PALM_W / 2
    ax.add_patch(Polygon([(-w, PALM_BODY_BOTTOM), (w, PALM_BODY_BOTTOM), (w, 166), (w - 7, PALM_Z[1]), (7 - w, PALM_Z[1]), (-w, 166)],
                         fc=HAND, ec=INK, lw=1))
    for n, (y, d, lengths, _) in FINGERS.items():
        rect(ax, y - 3.5, y + 3.5, PALM_Z[0], PALM_BODY_BOTTOM, "#555", lw=0.5)
        finger(ax, y, d, lengths, False)
        ax.text(y, PALM_Z[0] - sum(lengths) - 5, n + "\n" + "\n".join(f"{v:.0f}" for v in lengths), ha="center", va="top", fontsize=7)
    hdim(ax, -w, w, 240, f"{PALM_W:.0f}", 166, 166)
    ys = [v[0] for v in FINGERS.values()]
    hdim(ax, ys[1], ys[2], 180, f"{FINGER_PITCH:.0f} pitch", 146, 146)
    vdim(ax, PALM_Z[0], PALM_Z[1], -w - 14, f"{PALM_Z[1] - PALM_Z[0]:.0f}", -w, -w + 7)
    note(ax, (ys[3] + 8.5, PALM_Z[0]), (w + 8, 128), f"Ø{HAND_PIN_D:.0f}\nhinge pins")
    ax.set_xlim(-75, 85)
    ax.set_ylim(15, 255)


def main():
    fig = plt.figure(figsize=(16.54, 11.69))
    fig.add_artist(Rectangle((0.01, 0.01), 0.98, 0.98, fc="none", ec=INK, lw=1.6, transform=fig.transFigure))
    for pos, fn in (([0.03, 0.60, 0.62, 0.36], top_view), ([0.03, 0.03, 0.62, 0.53], front_view), ([0.68, 0.36, 0.3, 0.60], palm_view)):
        ax = fig.add_axes(pos)
        ax.set_aspect("equal")
        ax.axis("off")
        fn(ax)
    ax = fig.add_axes([0.68, 0.03, 0.3, 0.28])
    ax.axis("off")
    rows = [("TITLE", "SCARA arm with mechanical hand"), ("UNITS", "mm, degrees"),
            ("REACH", f"{L1 + L2:.0f} max, {math.sqrt(L1**2 + L2**2 + 2 * L1 * L2 * math.cos(math.radians(THETA2_LIM[1]))):.1f} min"),
            ("JOINT LIMITS", f"theta1 {THETA1_LIM[0]:.0f} to {THETA1_LIM[1]:.0f}, theta2 {THETA2_LIM[0]:.0f} to {THETA2_LIM[1]:.0f}"),
            ("THUMB", " / ".join(f"{v:.0f}" for v in THUMB_LEN) + f", Ø{THUMB_D:.0f}, 3 hinges + 1 turn"),
            ("HAND JOINTS", "16, all driven by grip (0 open, 1 pinch)"),
            ("CRITICAL", f"{L1:.0f}, {L2:.0f} and Ø{ARM_PIN_D:.0f} pins"), ("SHEET", "A3, not to scale, 1 of 1")]
    for i, (k, v) in enumerate(rows):
        y = 1 - (i + 0.5) / len(rows)
        ax.text(0.02, y, k, fontsize=8, weight="bold", va="center", transform=ax.transAxes)
        ax.text(0.3, y, v, fontsize=8.5, va="center", transform=ax.transAxes)
        ax.plot([0, 1], [1 - i / len(rows)] * 2, color=INK, lw=0.6, transform=ax.transAxes, clip_on=False)
    ax.add_patch(Rectangle((0, 0), 1, 1, fc="none", ec=INK, lw=1.4, transform=ax.transAxes, clip_on=False))
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(HERE, "scara_hand_drawing." + ext), dpi=150)


if __name__ == "__main__":
    main()
