# cad/drawing.py -- owner: Member 4 (CAD and Integration Lead, "Glue")
"""Dimensioned engineering drawing of the SCARA arm (A3 landscape, mm), drawn from
cad/dimensions.py so it always matches config.py, the Blender model and the STEP file.

Run:  python cad/drawing.py      (needs matplotlib)
Out:  cad/scara_drawing.pdf and cad/scara_drawing.png
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                         # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dimensions as D  # noqa: E402

LW = 1.2
THIN = 0.6
INK = "#111111"
DIMC = "#1f4e9c"


def dim(ax, p1, p2, off, text, horizontal=True, fs=9):
    """Linear dimension between p1 and p2, offset perpendicular by off (mm)."""
    (x1, y1), (x2, y2) = p1, p2
    if horizontal:
        y = (y1 if off < 0 else max(y1, y2)) + off if False else y1 + off
        for x, yy in ((x1, y1), (x2, y2)):
            ax.plot([x, x], [yy, y + math.copysign(4, off)], color=DIMC, lw=THIN)
        ax.annotate("", (x1, y), (x2, y), arrowprops=dict(arrowstyle="<|-|>", color=DIMC,
                                                           lw=THIN, shrinkA=0, shrinkB=0))
        ax.text((x1 + x2) / 2, y + (3 if off > 0 else -3), text, ha="center",
                va="bottom" if off > 0 else "top", color=DIMC, fontsize=fs)
    else:
        x = x1 + off
        for xx, yy in ((x1, y1), (x2, y2)):
            ax.plot([xx, x + math.copysign(4, off)], [yy, yy], color=DIMC, lw=THIN)
        ax.annotate("", (x, y1), (x, y2), arrowprops=dict(arrowstyle="<|-|>", color=DIMC,
                                                           lw=THIN, shrinkA=0, shrinkB=0))
        ax.text(x + (3 if off > 0 else -3), (y1 + y2) / 2, text, ha="left" if off > 0 else "right",
                va="center", color=DIMC, fontsize=fs, rotation=90)


def leader(ax, xy, text_xy, text, fs=8.5):
    ax.annotate(text, xy, text_xy, fontsize=fs, color=DIMC, ha="left", va="center",
                arrowprops=dict(arrowstyle="-|>", color=DIMC, lw=THIN))


def centre_mark(ax, x, y, s=14):
    ax.plot([x - s, x + s], [y, y], color="#888", lw=0.5, ls="-.")
    ax.plot([x, x], [y - s, y + s], color="#888", lw=0.5, ls="-.")


def stadium(ax, x0, length, width, fc):
    r = width / 2
    ax.add_patch(FancyBboxPatch((x0 - r + r, -r), length, width,
                                boxstyle=f"round,pad=0,rounding_size={r}",
                                fc=fc, ec=INK, lw=LW, mutation_aspect=1))


def plan_view(ax):
    """Top view, arm at full stretch (theta1 = theta2 = 0)."""
    ax.set_title("PLAN VIEW  (theta1 = theta2 = 0, full stretch)", fontsize=10, loc="left")
    b = D.BASE_W / 2
    ax.add_patch(Rectangle((-b, -b), D.BASE_W, D.BASE_W, fc="#e4e6ea", ec=INK, lw=LW))
    o = D.BASE_BOLT_OFFSET
    for sx in (-1, 1):
        for sy in (-1, 1):
            ax.add_patch(Circle((sx * o, sy * o), D.BASE_BOLT_D / 2, fc="white", ec=INK, lw=THIN))
    ax.add_patch(Circle((0, 0), D.COLUMN_D / 2, fc="none", ec=INK, lw=THIN, ls="--"))
    # links: draw as rounded rectangles spanning the end-circle extents
    r1, r2 = D.LINK1_W / 2, D.LINK2_W / 2
    ax.add_patch(FancyBboxPatch((-r1, -r1), D.L1 + 2 * r1, 2 * r1,
                                boxstyle=f"round,pad=0,rounding_size={r1}", fc="#c9d8f5", ec=INK, lw=LW))
    ax.add_patch(FancyBboxPatch((D.L1 - r2, -r2), D.L2 + 2 * r2, 2 * r2,
                                boxstyle=f"round,pad=0,rounding_size={r2}", fc="#f8d9b8", ec=INK, lw=LW))
    for x in (0, D.L1, D.L1 + D.L2):
        ax.add_patch(Circle((x, 0), D.PIN_D / 2, fc="white", ec=INK, lw=LW))
        centre_mark(ax, x, 0)
    # reach circles
    for r, c, lab in ((D.REACH_MAX, "#c00", f"R{D.REACH_MAX:.0f} max reach"),
                      (D.REACH_MIN_LIMITED, "#d98a00", f"R{D.REACH_MIN_LIMITED:.1f} min reach (t2 limit)"),
                      (D.REACH_FOLDED, "#555", f"R{D.REACH_FOLDED:.0f} fully folded")):
        ax.add_patch(Circle((0, 0), r, fc="none", ec=c, lw=0.7, ls=(0, (6, 4))))
    a = math.radians(115)
    ax.text(D.REACH_MAX * math.cos(a), D.REACH_MAX * math.sin(a) + 8, f"R{D.REACH_MAX:.0f} max reach",
            color="#c00", fontsize=8, ha="center", rotation=25)
    a = math.radians(140)
    ax.text(D.REACH_MIN_LIMITED * math.cos(a) - 6, D.REACH_MIN_LIMITED * math.sin(a) + 6,
            f"R{D.REACH_MIN_LIMITED:.1f}\n(t2 = ±{math.degrees(D.T2_MAX):.0f}° limit)",
            color="#d98a00", fontsize=7.5, ha="right")
    a = math.radians(200)
    ax.annotate(f"R{D.REACH_FOLDED:.0f} fully folded (t2 = 180°, outside limit)",
                (D.REACH_FOLDED * math.cos(a), D.REACH_FOLDED * math.sin(a)), (-470, -250),
                fontsize=7.5, color="#555", ha="left",
                arrowprops=dict(arrowstyle="-|>", color="#555", lw=THIN))

    dim(ax, (0, 0), (D.L1, 0), -150, f"L1 = {D.L1:.0f}  (config.L1 = {D.L1 / 1000:.2f} m)")
    dim(ax, (D.L1, 0), (D.L1 + D.L2, 0), -150, f"L2 = {D.L2:.0f}")
    dim(ax, (0, 0), (D.L1 + D.L2, 0), -195, f"{D.REACH_MAX:.0f}  max reach (centre to tool axis)")
    dim(ax, (-b, b), (b, b), 22, f"{D.BASE_W:.0f}")
    dim(ax, (D.L1 + D.L2 + r2, -r2), (D.L1 + D.L2 + r2, r2), 18, f"{D.LINK2_W:.0f}", horizontal=False)
    dim(ax, (D.L1 * 0.55, -r1), (D.L1 * 0.55, r1), 0, "", horizontal=False)
    ax.text(D.L1 * 0.55 + 4, 0, f"{D.LINK1_W:.0f}", color=DIMC, fontsize=9, va="center", rotation=90)
    leader(ax, (D.L1 + 5, 6), (D.L1 + 40, 70), f"Ø{D.PIN_D:.0f} joint pin (3x)")
    leader(ax, (o + 3, o + 3), (130, 150), f"4x Ø{D.BASE_BOLT_D:.0f} (M8) on {2 * o:.0f} sq")
    leader(ax, (-D.COLUMN_D / 2 * 0.7, -D.COLUMN_D / 2 * 0.7), (-430, -130),
           f"Ø{D.COLUMN_D:.0f} column (hidden)")
    ax.text(-8, -22, "J1", fontsize=9, ha="right", weight="bold")
    ax.text(D.L1 - 8, -22, "J2", fontsize=9, ha="right", weight="bold")
    ax.text(D.L1 + D.L2 + 6, -26, "TOOL", fontsize=9, ha="left", weight="bold")
    ax.set_xlim(-520, 560)
    ax.set_ylim(-520, 520)


def front_view(ax):
    """Front elevation (looking along +Y), full stretch."""
    ax.set_title("FRONT VIEW  (looking along +Y)", fontsize=10, loc="left")
    b = D.BASE_W / 2
    ax.add_patch(Rectangle((-b, 0), D.BASE_W, D.BASE_T, fc="#e4e6ea", ec=INK, lw=LW))
    ax.add_patch(Rectangle((-D.COLUMN_D / 2, D.BASE_T), D.COLUMN_D, D.COLUMN_TOP - D.BASE_T,
                           fc="#eef0f3", ec=INK, lw=LW))
    ax.add_patch(Rectangle((-D.HUB_D / 2, D.COLUMN_TOP), D.HUB_D, D.HUB_T, fc="#dcdde0", ec=INK, lw=LW))
    r1, r2 = D.LINK1_W / 2, D.LINK2_W / 2
    ax.add_patch(Rectangle((-r1, D.J1_Z), D.L1 + 2 * r1, D.LINK1_T, fc="#c9d8f5", ec=INK, lw=LW))
    ax.add_patch(Rectangle((D.L1 - r2, D.LINK2_Z), D.L2 + 2 * r2, D.LINK2_T, fc="#f8d9b8", ec=INK, lw=LW))
    # pins
    p1z = D.J1_Z + D.LINK1_T - D.PIN1_LEN
    ax.add_patch(Rectangle((-D.PIN_D / 2, p1z), D.PIN_D, D.PIN1_LEN, fc="none", ec=INK, lw=THIN, ls="--"))
    ax.add_patch(Rectangle((-D.PIN_HEAD_D / 2, D.J1_Z + D.LINK1_T), D.PIN_HEAD_D, D.PIN_HEAD_T,
                           fc="#dcdde0", ec=INK, lw=THIN))
    p2z = D.LINK2_Z - D.LINK1_T - 8
    ax.add_patch(Rectangle((D.L1 - D.PIN_D / 2, p2z), D.PIN_D, D.PIN2_LEN, fc="none", ec=INK, lw=THIN, ls="--"))
    for z in (p2z - D.PIN_HEAD_T, p2z + D.PIN2_LEN):
        ax.add_patch(Rectangle((D.L1 - D.PIN_HEAD_D / 2, z), D.PIN_HEAD_D, D.PIN_HEAD_T,
                               fc="#dcdde0", ec=INK, lw=THIN))
    # tool
    tx = D.L1 + D.L2
    qz0 = D.LINK2_Z - D.QUILL_BELOW
    ax.add_patch(Rectangle((tx - D.QUILL_D / 2, qz0), D.QUILL_D,
                           D.QUILL_BELOW + D.LINK2_T + D.QUILL_ABOVE, fc="#dcdde0", ec=INK, lw=THIN))
    gx, gy, gz = D.GRIP_BODY
    ax.add_patch(Rectangle((tx - gx / 2, qz0 - gz), gx, gz, fc="#555", ec=INK, lw=LW))
    jx, jy, jz = D.JAW
    ax.add_patch(Rectangle((tx - jx / 2, qz0 - gz - jz), jx, jz, fc="#9fd89f", ec=INK, lw=LW))
    for x in (0, D.L1, tx):
        ax.plot([x, x], [-10, D.LINK2_Z + 45], color="#888", lw=0.5, ls="-.")

    dim(ax, (b, 0), (b, D.BASE_T), 20, f"{D.BASE_T:.0f}", horizontal=False)
    dim(ax, (-b, 0), (-b, D.J1_Z), -30, f"{D.J1_Z:.0f}  joint 1 plane", horizontal=False)
    dim(ax, (-r1, D.J1_Z), (-r1, D.LINK2_Z), -14, f"{D.LINK1_T:.0f}", horizontal=False)
    dim(ax, (tx + r2, D.LINK2_Z), (tx + r2, D.LINK2_Z + D.LINK2_T), 14, f"{D.LINK2_T:.0f}", horizontal=False)
    bottom = qz0 - gz - jz
    dim(ax, (tx + 40, 0), (tx + 40, bottom), 0, "", horizontal=False)
    ax.text(tx + 44, bottom / 2, f"{bottom:.0f} jaw clearance", color=DIMC, fontsize=8.5,
            rotation=90, va="center")
    dim(ax, (0, D.LINK2_Z + D.LINK2_T + 40), (D.L1, D.LINK2_Z + D.LINK2_T + 40), 0, f"{D.L1:.0f}")
    dim(ax, (D.L1, D.LINK2_Z + D.LINK2_T + 40), (tx, D.LINK2_Z + D.LINK2_T + 40), 0, f"{D.L2:.0f}")
    leader(ax, (-D.COLUMN_D / 2, 90), (-270, 40), f"Ø{D.COLUMN_D:.0f} column\n(vertical Z axis)")
    leader(ax, (tx - jx / 2, bottom + 15), (tx - 170, bottom - 5),
           f"2 jaws {jx:.0f}x{jy:.0f}x{jz:.0f}\ngap {D.JAW_GAP_OPEN:.0f} open / {D.JAW_GAP_CLOSED:.0f} closed")
    leader(ax, (tx - D.QUILL_D / 2, qz0 + 30), (tx - 170, qz0 + 45), f"Ø{D.QUILL_D:.0f} tool quill")
    ax.set_xlim(-280, 600)
    ax.set_ylim(-60, 400)


def title_block(fig):
    ax = fig.add_axes([0.62, 0.03, 0.36, 0.14])
    ax.axis("off")
    ax.add_patch(Rectangle((0, 0), 1, 1, fc="white", ec=INK, lw=1.4, transform=ax.transAxes))
    rows = [("TITLE", "SCARA robotic arm (two-link planar + Z column)"),
            ("PROJECT", "NST-SVYASA B.Tech first year, end-semester project"),
            ("UNITS", "mm  ·  angles in degrees  ·  sizes from config.py"),
            ("JOINT LIMITS", f"t1 {math.degrees(D.T1_MIN):.0f}..{math.degrees(D.T1_MAX):.0f}°   "
                             f"t2 {math.degrees(D.T2_MIN):.0f}..{math.degrees(D.T2_MAX):.0f}°"),
            ("DRAWN BY", "Member 4, CAD and Integration Lead"),
            ("SHEET", "A3  ·  not to scale on screen  ·  1 of 1")]
    for i, (k, v) in enumerate(rows):
        y = 1 - (i + 0.5) / len(rows)
        ax.text(0.02, y, k, fontsize=7.5, weight="bold", va="center", transform=ax.transAxes)
        ax.text(0.27, y, v, fontsize=8, va="center", transform=ax.transAxes)
        if i:
            ax.plot([0, 1], [1 - i / len(rows)] * 2, color=INK, lw=0.4, transform=ax.transAxes)
    ax.plot([0.25, 0.25], [0, 1], color=INK, lw=0.4, transform=ax.transAxes)


def main():
    fig = plt.figure(figsize=(16.54, 11.69))            # A3 landscape, inches
    fig.patch.set_facecolor("white")
    fig.add_artist(Rectangle((0.01, 0.01), 0.98, 0.98, fc="none", ec=INK, lw=1.6,
                             transform=fig.transFigure))
    ax1 = fig.add_axes([0.03, 0.2, 0.47, 0.76])
    ax2 = fig.add_axes([0.52, 0.22, 0.46, 0.62])
    for ax in (ax1, ax2):
        ax.set_aspect("equal")
        ax.axis("off")
    plan_view(ax1)
    front_view(ax2)
    title_block(fig)
    fig.text(0.03, 0.05, "Bill of materials: base plate 1, column 1, bearing hub 1, link 1 (300 c-c) 1, "
             "link 2 (200 c-c) 1,\njoint pins Ø16 2, tool quill 1, gripper body 1, jaws 2.  "
             "STEP: cad/scara_arm.step   Blender: cad/scara_arm.blend",
             fontsize=8.5, va="bottom")
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(HERE, f"scara_drawing.{ext}"), dpi=130 if ext == "png" else None)
    print("wrote cad/scara_drawing.pdf and .png")


if __name__ == "__main__":
    main()
