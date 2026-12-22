"""Dimensioned A3 drawing of the full arm: true-scale front and top renders with dimensions.
Needs matplotlib, and front.png and top.png in renders_human/."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt               # noqa: E402
from matplotlib.patches import Rectangle      # noqa: E402
import drawing_hand as D                      # noqa: E402  dimension helpers
import human_parts as P                       # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
tool = P.L1 + P.L2


def view(ax, name, width, cx, cy, title):
    im = plt.imread(os.path.join(HERE, "renders_human", name + ".png"))
    h = width * 1080 / 1920
    ax.imshow(im, extent=(cx - width / 2, cx + width / 2, cy - h / 2, cy + h / 2), interpolation="lanczos", alpha=0.75)
    ax.set_title(title, fontsize=11, loc="left")
    ax.axis("off")


fig = plt.figure(figsize=(16.54, 11.69))
fig.add_artist(Rectangle((0.01, 0.01), 0.98, 0.98, fc="none", ec=D.INK, lw=1.6, transform=fig.transFigure))
ax = fig.add_axes([0.02, 0.45, 0.72, 0.51])
view(ax, "front", 960, 200, 245, "FRONT VIEW  (theta1 = theta2 = 0, raised, hand open)")
for x in (0, P.L1, tool):
    D.axis(ax, x, -8, 505)
D.hdim(ax, 0, P.L1, 492, f"{P.L1:.0f}")
D.hdim(ax, P.L1, tool, 492, f"{P.L2:.0f}")
D.vdim(ax, 0, P.COLUMN_TOP, -150, f"{P.COLUMN_TOP:.0f}  column top", -100, -45)
D.vdim(ax, P.BASE_T, P.COLUMN_TOP, -122, f"{P.COLUMN_TOP - P.BASE_T:.0f}", -100, -45)
D.vdim(ax, 60, 230, 360, "170  hand (straight fingers)", 440, 424)
D.vdim(ax, 0, 464, 610, "464  overall", None, 325)
D.note(ax, (tool + 8, 315), (tool + 35, 300), f"Ø{P.SHAFT_D:.0f} shaft\ntravel {-P.Z_TRAVEL[0]:.0f}")
D.note(ax, (0, 326), (45, 372), f"Ø{P.ARM_PIN_D:.0f} shoulder pin")
D.note(ax, (P.L1, 372), (125, 415), f"Ø{P.ARM_PIN_D:.0f} elbow pin (in coupling)")
D.note(ax, (45, 120), (90, 120), f"Ø{P.COLUMN_D:.0f} column\nmotor inside")
ax.set_xlim(-190, 660)
ax.set_ylim(-20, 512)
ax = fig.add_axes([0.02, 0.03, 0.72, 0.4])
view(ax, "top", 900, 200, 0, "TOP VIEW")
D.hdim(ax, 0, P.L1, -128, f"{P.L1:.0f}  shoulder to elbow", 0, 0)
D.hdim(ax, P.L1, tool, -128, f"{P.L2:.0f}  elbow to tool axis", 0, 0)
D.hdim(ax, 0, tool, -152, f"{tool:.0f}  maximum reach", 0, 0)
D.hdim(ax, -100, 100, 114, f"{P.BASE_SIZE:.0f} sq", 100, 100)
D.note(ax, (150, 35), (165, 70), f"Link 1, {P.LINK1_W:.0f} wide")
D.note(ax, (390, 28), (330, 66), f"Link 2, {P.LINK2_W:.0f} wide", "right")
D.note(ax, (83, 83), (115, 105), "4x M8 base bolts")
ax.set_xlim(-190, 660)
ax.set_ylim(-165, 135)
ax = fig.add_axes([0.755, 0.03, 0.225, 0.93])
ax.axis("off")
ax.set_xlim(0, 1)
ax.set_ylim(0, 1)
ax.text(0, 0.985, "SCARA ARM WITH HUMAN-LIKE HAND", fontsize=11.5, weight="bold")
ax.text(0, 0.96, "mm, degrees   |   A3, not to scale   |   sheet 1 of 1", fontsize=8)
ax.text(0, 0.94, "theta1 -90 to 180, theta2 -150 to 150, reach 161.5 to 500", fontsize=8)
rows = sorted(P.bill_of_materials(), key=lambda r: (r[2], r[0]))
step = 0.9 / (len(rows) + 1)
ax.text(0, 0.915, "Part", fontsize=8, weight="bold")
ax.text(0.86, 0.915, "Qty", fontsize=8, weight="bold", ha="right")
ax.text(1, 0.915, "", fontsize=8)
for i, (k, q, m) in enumerate(rows):
    y = 0.915 - (i + 1) * step
    ax.text(0, y, k, fontsize=6.9)
    ax.text(0.86, y, q, fontsize=6.9, ha="right")
    ax.text(1, y, m, fontsize=6.9, ha="right", color="#666")
    ax.plot([0, 1], [y - 0.005] * 2, color="#ccc", lw=0.4)
for ext in ("pdf", "png"):
    fig.savefig(os.path.join(HERE, "scara_human_drawing." + ext), dpi=150)
