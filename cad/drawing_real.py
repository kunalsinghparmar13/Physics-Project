"""Dimensioned A3 drawing: true-scale front and top renders with dimensions, and the main heights.
Needs matplotlib, and front.png and top.png in renders_real/."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt               # noqa: E402
from matplotlib.patches import Rectangle      # noqa: E402
import drawing_hand as D                      # noqa: E402  dimension helpers
import real_hand as R                         # noqa: E402
import real_parts as P                        # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
tool = P.L1 + P.L2


def view(ax, name, width, cx, cy, title):
    im = plt.imread(os.path.join(HERE, "renders_real", name + ".png"))
    h = width * 1080 / 1920
    ax.imshow(im, extent=(cx - width / 2, cx + width / 2, cy - h / 2, cy + h / 2), interpolation="lanczos", alpha=.75)
    ax.set_title(title, fontsize=11, loc="left")
    ax.axis("off")


fig = plt.figure(figsize=(16.54, 11.69))
fig.add_artist(Rectangle((.01, .01), .98, .98, fc="none", ec=D.INK, lw=1.6, transform=fig.transFigure))
ax = fig.add_axes([.02, .40, .74, .56])
view(ax, "front", 1180, 200, 298, "FRONT VIEW  (theta1 = theta2 = 0, raised, hand open)")
for x in (0, P.L1, tool):
    D.axis(ax, x, -8, 640)
D.hdim(ax, 0, P.L1, 628, f"{P.L1:.0f}")
D.hdim(ax, P.L1, tool, 628, f"{P.L2:.0f}")
top = P.LINK2_Z[1]
D.vdim(ax, 0, P.COL_TOP, -165, f"{P.COL_TOP:.0f}  column top", -100, -45)
D.vdim(ax, P.BASE_T, P.COL_TOP, -135, f"{P.COL_TOP - P.BASE_T:.0f}", -100, -45)
D.vdim(ax, 0, P.LINK1_Z[1], -200, f"{P.LINK1_Z[1]:.0f}  top of link 1", -100, -35)
D.vdim(ax, 60, 230, 620, "170  hand (straight)", 465, 465)
D.vdim(ax, 230, 250, 585, "20  wrist", 462, 462)
D.vdim(ax, 250, 380, 620, "130  forearm", 485, 485)
D.vdim(ax, 0, top, 665, f"{top:.0f}  top of link 2", None, 528)
D.vdim(ax, 0, 606, 705, "606  overall", None, 445)
D.note(ax, (tool + 8, 545), (tool + 42, 572), "Ø16 shaft, travel 40")
D.note(ax, (2, 459), (60, 520), "Ø15/16 shoulder shaft\n2x bearing 6002")
D.note(ax, (P.L1, 420), (160, 380), "Ø15 elbow shaft\n2x bearing 6002")
D.note(ax, (45, 200), (90, 200), f"Ø{P.COL_OD:.0f} x Ø{P.COL_ID:.0f} column\nNEMA 23 motor inside")
ax.set_xlim(-225, 745)
ax.set_ylim(-22, 648)
ax = fig.add_axes([.02, .03, .74, .35])
view(ax, "top", 900, 200, 0, "TOP VIEW")
D.hdim(ax, 0, P.L1, -128, f"{P.L1:.0f}  shoulder to elbow", 0, 0)
D.hdim(ax, P.L1, tool, -128, f"{P.L2:.0f}  elbow to tool axis", 0, 0)
D.hdim(ax, 0, tool, -152, f"{tool:.0f}  maximum reach", 0, 0)
D.hdim(ax, -100, 100, 114, f"{P.BASE:.0f} sq", 100, 100)
D.note(ax, (150, 35), (165, 72), f"Link 1, {P.LINK1_W:.0f} x 30")
D.note(ax, (375, 28), (330, 72), f"Link 2, {P.LINK2_W:.0f} x 25", "right")
D.note(ax, (83, 83), (115, 105), "4x M8 base bolts")
ax.set_xlim(-225, 745)
ax.set_ylim(-165, 135)
ax = fig.add_axes([.775, .03, .205, .93])
ax.axis("off")
ax.set_xlim(0, 1)
ax.set_ylim(0, 1)
y = .985
ax.text(0, y, "SCARA ARM WITH REAL-SIZE HAND", fontsize=11.5, weight="bold")
ax.text(0, y - .025, "mm, degrees  |  A3, not to scale  |  sheet 1 of 1", fontsize=8)


def table(y, title, rows):
    ax.text(0, y, title, fontsize=9, weight="bold")
    for a, b in rows:
        y -= .0215
        ax.text(0, y, a, fontsize=8)
        ax.text(1, y, b, fontsize=8, ha="right")
        ax.plot([0, 1], [y - .006] * 2, color="#ccc", lw=.4)
    return y - .038


y = table(.925, "Heights (Z)", [("Base plate", "0 to 15"), ("Column", "15 to 420"), ("Shoulder bearings", "371 to 380, 411 to 420"), ("Link 1", "425 to 455"), ("Link 2", "460 to 485"), ("Elbow bearings", "462 to 471, 475 to 484"),
                             ("Vertical shaft, raised", "380 to 590"), ("Forearm", "250 to 380"), ("Wrist adapter", "230 to 250"), ("Middle fingertip, straight", "60"), ("Same, lowered 40", "20")])
y = table(y, "Range", [("theta1", "-90 to 180"), ("theta2", "-150 to 150"), ("Vertical", "0 to -40"), ("Reach, theta2 = 0", "500.0"), ("Reach, theta2 = 90", "360.6"), ("Reach, theta2 = 150", "161.5")])
y = table(y, "Segment lengths, base to tip", [(n, ", ".join(f"{v:g}" for v in R.digit(n)[0])) for n in R.DIGITS])
y = table(y, "Hinges", [("Pins", "Ø3, 16 joints"), ("Bearings", "683ZZ, 3 x 7 x 3"), ("Bushings, 5 joints", "bronze 3 x 5 x 2"), ("Cords", "Ø0.8")])
ax.text(0, y, "Full parts list: bill_of_materials.csv\nWhat holds each pin and shaft: retention_table.csv\nMotor torque and strength: not calculated", fontsize=7.5, va="top")
for ext in ("pdf", "png"):
    fig.savefig(os.path.join(HERE, "scara_real_hand_drawing." + ext), dpi=150)
