"""Forearm, wrist and hand skeleton: parts table, joint frames and tendon routes. Pure Python, mm.

Forearm parts use world positions like real_parts.py. Hand parts use the axes of their own
joint: origin on the hinge, hinge along Y, bone along -Z, palm side +X.
"""
import math

import real_parts as P
from real_parts import bar, box, cyl, polar, rev, ring, rod

# === HAND CONSTANTS START ===
PINCH = (60.29, -32.56, 127.56)             # thumb-index contact, from the palm centre (z = world height)
TOOL = (P.L1 + P.L2, 0.0)
PALM = (TOOL[0] - PINCH[0], TOOL[1] - PINCH[1])
ARM_C = (TOOL[0] - 57.0, 30.0)              # forearm axis
SKIN_T = 1.8
#          knuckle x, y, z      splay  lengths        hinge sizes at base, middle, tip
FINGERS = {"Index":  ((0.0, -31.5, 147.0), -4.0, (36.0, 23.0, 19.0), "BBS"),
           "Middle": ((0.0, -10.5, 145.0), 0.0, (40.0, 25.0, 20.0), "BBS"),
           "Ring":   ((1.5, 10.5, 147.5), 3.0, (37.0, 24.0, 19.0), "BBS"),
           "Little": ((4.0, 31.5, 154.0), 8.0, (29.0, 18.0, 17.0), "BSS")}
THUMB = dict(base=(6.25, -27.71, 200.41), tilt=(-4.2, -28.12), zero=49.69, len=(40.0, 30.0, 25.0), hinge="BBB")
#        degrees: open, pinch
POSES = {"Index": ((10, 40.25), (12, 47.81), (6, 14.0)), "Middle": ((11, 52), (13, 60), (7, 32)), "Ring": ((13, 58), (15, 66), (8, 36)),
         "Little": ((14, 62), (16, 68), (9, 38)), "Thumb": ((8.35, 32.22), (6, 6.0), (5, 5.0)), "Thumb_turn": (79.06, 181.23)}
#        eye radius, tongue width, slot, half width over cheeks, cheek radius, cord line, pin head d, bearing (OD, bore, width)
HINGE = {"B": dict(eye=4.6, tongue=6.2, slot=6.6, half=4.7, cheek=4.4, cord=5.3, head=4.8, brg=(7.0, 3.0, 3.0)),
         "S": dict(eye=3.5, tongue=4.0, slot=4.3, half=3.45, cheek=3.4, cord=4.2, head=4.4, brg=(5.0, 3.0, 2.0))}
CORD_D = 0.8
ROWS = {  # motor: (front face u, row v, plate top z, cord side)
    "Thumb": (9.0, -21.0, 282.0, -1), "Index": (9.0, 0.0, 282.0, -1), "Little": (9.0, 21.0, 282.0, 1),
    "Thumb_turn": (18.0, -21.0, 309.0, -1), "Middle": (18.0, 0.0, 309.0, -1), "Ring": (18.0, 21.0, 309.0, -1)}
SPOOL_R = 6.0
#        cord positions from the palm centre: guide plate z 264, wrist adapter top z 250 and bottom z 230
WRIST = {"Thumb": ((13, -25), (5, -20), (3, -17)), "Index": ((17, -13), (14, -17), (13, -18)), "Middle": ((20, -6), (13.5, -4), (12, -6)),
         "Ring": ((20, 8), (14, 3), (12.5, 3.5)), "Little": ((16, 19), (13, 15), (11, 16)), "Thumb_turn": ((20, -26), (11, -22.5), (10, -23.5))}
#        guide pulley centre (from palm centre) and which side the cord runs on (sign of y)
PULLEY = {"Index": ((-17.0, 190.0), -1), "Middle": ((-5.4, 190.0), -1), "Ring": ((4.9, 180.0), 1), "Little": ((22.4, 190.0), 1)}
PULLEY_R = 2.6
CARPAL = {"Index": (-1.5, -13.5, 208), "Middle": (-1.5, -4.0, 208), "Ring": (-1.0, 6.5, 208), "Little": (0.0, 16.5, 208)}
# === HAND CONSTANTS END ===
DIGITS = list(FINGERS) + ["Thumb"]


def digit(n):
    if n == "Thumb":
        return THUMB["len"], THUMB["hinge"]
    return FINGERS[n][2], FINGERS[n][3]


def frames():
    """joint name -> (parent, origin in parent axes, fixed rotation (x, y, z) in degrees)."""
    j3 = P.FRAMES["J3_Quill"]
    f = {"Palm": ("J3_Quill", (PALM[0] - j3[0], PALM[1] - j3[1], -j3[2]), (0, 0, 0))}
    for n, (o, splay, L, _) in FINGERS.items():
        f[f"{n}_Root"] = ("Palm", o, (splay, 0, 0))
        f[f"{n}_1"] = (f"{n}_Root", (0, 0, 0), (0, 0, 0))
        for i in (2, 3):
            f[f"{n}_{i}"] = (f"{n}_{i - 1}", (0, 0, -L[i - 2]), (0, 0, 0))
    f["Thumb_Root"] = ("Palm", THUMB["base"], (*THUMB["tilt"], 0))
    f["Thumb_Base"] = ("Thumb_Root", (0, 0, 0), (0, 0, 0))
    f["Thumb_1"] = ("Thumb_Base", (0, 0, 0), (0, 0, 0))
    for i in (2, 3):
        f[f"Thumb_{i}"] = (f"Thumb_{i - 1}", (0, 0, -THUMB["len"][i - 2]), (0, 0, 0))
    for n, (front, v, top, _) in ROWS.items():
        f[f"Spool_{n}"] = ("J3_Quill", (ARM_C[0] + front + 3 - j3[0], ARM_C[1] + v - j3[1], top + 5 - j3[2]), (0, 0, 0))
    return f


# ================================================================ forearm (phase 4)
def forearm(t):
    f, (tx, ty), (cx, cy) = "J3_Quill", TOOL, ARM_C
    k = dict(coll="Forearm", loc="Forearm")
    t.part("Forearm_Bracket", f, "Alu", [bar((tx, ty), (cx, cy), 40, 380, 392), cyl(40, 391, 404, tx, ty)],
           [cyl(16.04, 379, 406, tx, ty), box(tx, tx + 25, -.75, .75, 379, 406)], ex=(0, 0, 40), size="split collar, 40 wide", make="make", why="Clamps the forearm to the shaft", **k)
    for i, z in enumerate((386, 398)):
        t.screw(f"Bracket_Clamp_Screw_{i + 1}", "cap", 4.0, 18, (tx + 12.8, 9, z), (0, 1, 0), "Forearm_Bracket", ("Forearm_Bracket",), f, cb=.01, ex=30, why="Grips the shaft")
    t.part("Forearm_Top_Plate", f, "Alu", [cyl(76, 372, 380, cx, cy)], ex=(0, 0, 15), size="76 x 8", make="make", why="Carries the forearm frame", **k)
    for i, (x, y) in enumerate(P.pm(11, cx, cy)):
        t.screw(f"Bracket_Screw_{i + 1}", "button", 4.0, 18, (x, y, 392), P.Z, "Forearm_Top_Plate", ("Forearm_Bracket",), f, ex=70, why="Bracket to top plate")
    at = lambda u, v, z=0: (cx + u, cy + v, z)
    t.part("Forearm_Lower_Plate", f, "Alu", [cyl(76, 278, 282, cx, cy)], [box(cx + 11.5, cx + 50, cy - 31, cy + 27.8, 277, 283)], ex=(0, 0, -45), size="76 x 4", make="make", why="Carries three motors", **k)
    t.part("Forearm_Shelf", f, "Alu", [cyl(76, 306, 309, cx, cy)], [box(cx + 19.5, cx + 50, cy - 50, cy + 50, 305, 310)], ex=(0, 0, -20), size="76 x 3", make="make", why="Carries three motors", **k)
    for i, (u, v) in enumerate(((-26, -23), (-26, 23), (4, -33.5), (4, 33.5))):
        x, y, _ = at(u, v)
        t.part(f"Pillar_Lower_{i + 1}", f, "Steel", [cyl(7, 282, 306, x, y)], [cyl(3.02, 297, 307, x, y)], ex=(0, 0, -32), bom="Standoff M3", size="7 x 24", why="Spaces the plates", **k)
        t.part(f"Pillar_Upper_{i + 1}", f, "Steel", [cyl(7, 309, 372, x, y)], [cyl(3.02, 308, 318, x, y)], bom="Standoff M3", size="7 x 63", why="Spaces the plates", **k)
        t.part(f"Pillar_Stud_{i + 1}", f, "Screw_Black", [cyl(3, 297.5, 317.5, x, y)], ex=(0, 0, -10), bom="Threaded rod M3", size="M3 x 20", why="Joins pillars through the shelf", **k)
        t.parts["Forearm_Shelf"]["cut"].append(cyl(3.4, 305, 310, x, y))
        t.screw(f"Pillar_Screw_Low_{i + 1}", "button", 3.0, 14, (x, y, 278), (0, 0, -1), f"Pillar_Lower_{i + 1}", ("Forearm_Lower_Plate",), f, ex=70, why="Plate to pillar")
        t.screw(f"Pillar_Screw_Top_{i + 1}", "button", 3.0, 18, (x, y, 380), P.Z, f"Pillar_Upper_{i + 1}", ("Forearm_Top_Plate",), f, ex=35, why="Plate to pillar")
    for lv, front, z0, plate in (("Lower", 9.0, 282.0, "Forearm_Lower_Plate"), ("Upper", 18.0, 309.0, "Forearm_Shelf")):
        x1 = cx + front
        rows = [n for n, r in ROWS.items() if r[2] == z0]
        e = -45 if lv == "Lower" else -20
        t.part(f"Motor_Clamp_{lv}", f, "Joint_Dark", [box(x1 - 9, x1 + 1.5, cy - 28.6, cy + 28.6, z0, z0 + 12.6)],
               [box(x1 - 12, x1, cy + v - 6.05, cy + v + 6.05, z0 - 1, z0 + 10.05) for v in (-21, 0, 21)] +
               [rod(4.4, at(front - 1, v, z0 + 5), at(front + 3, v, z0 + 5)) for v in (-21, 0, 21)], ex=(0, 0, e + 25), size="10.5 x 57 x 12.6", make="make", why="Holds three motors", **k)
        for n in rows:
            v = ROWS[n][1]
            t.part(f"Motor_{n}", f, "Steel", [box(x1 - 9, x1 - .02, cy + v - 6, cy + v + 6, z0, z0 + 10), box(x1 - 24, x1 - 8.9, cy + v - 6, cy + v + 6, z0 + .01, z0 + 9.99, 3 if False else 0),
                   rod(3, at(front - 1, v, z0 + 5), at(front + 12, v, z0 + 5))], ex=(-45, 0, e), bom="Gear motor", size="N20 (12 x 10 x 24)", why="Winds one tendon", **k)
            for j, s in enumerate((-4.5, 4.5)):
                t.screw(f"Motor_{n}_Screw_{j + 1}", "button", 1.6, 3.5, at(front + 1.5, v + s, z0 + 5), (1, 0, 0), f"Motor_{n}", (f"Motor_Clamp_{lv}",), f, ex=20, why="Motor to clamp")
            fr = f"Spool_{n}"
            t.part(f"Spool_{n}_Drum", fr, "Brass", [rev([(1.52, 0), (7.5, 0), (7.5, 1), (SPOOL_R, 1), (SPOOL_R, 4.5), (7.5, 4.5), (7.5, 5.5), (4, 5.5), (4, 9), (1.52, 9)], axis=(1, 0, 0))],
                   ex=(30, 0, 0), bom="Tendon spool", size="12 dia, 15 flange", make="make", why="Winds the cord", **k)
            t.screw(f"Spool_{n}_Grub", "grub", 2.0, 2.4, (7.25, 0, 4), P.Z, f"Spool_{n}_Drum", (), fr, ex=25, why="Clamps spool to motor shaft")
            t.hold(f"Motor_{n} shaft and spool", "2 gearbox bearings (inside N20)", "spool clamped by grub screw", "gearbox held by 2x M1.6")
    # neck: four pillars from the lower plate to the wrist adapter
    for i, (u, v) in enumerate(((5, -10.5), (5, 10.5), (-12, -10.5), (-12, 10.5))):
        x, y, _ = at(u, v)
        t.part(f"Neck_Pillar_{i + 1}", f, "Steel", [cyl(7, 250, 278, x, y)], ex=(0, 0, -75), bom="Standoff M3", size="7 x 28", why="Joins forearm and wrist", **k)
        if u > 0:
            t.screw(f"Neck_Screw_Top_{i + 1}", "cap", 3.0, 26, (x, y, 294.6), P.Z, f"Neck_Pillar_{i + 1}", ("Motor_Clamp_Lower", "Forearm_Lower_Plate"), f, ex=20, why="Motor clamp and plate to neck")
        else:
            t.screw(f"Neck_Screw_Top_{i + 1}", "button", 3.0, 14, (x, y, 282), P.Z, f"Neck_Pillar_{i + 1}", ("Forearm_Lower_Plate",), f, ex=20, why="Plate to neck")
    for i, v in enumerate((-10.5, 10.5)):
        t.screw(f"Upper_Clamp_Screw_{i + 1}", "cap", 3.0, 15.4, at(14, v, 321.6), P.Z, "Forearm_Shelf", ("Motor_Clamp_Upper",), f, ex=25, why="Motor clamp to shelf")
    px, py = PALM
    t.part("Wrist_Adapter", f, "Joint_Dark", [box(px - 17, px + 17, py - 26, py + 26, 230, 250, 9)], [rod(2.2, (px + a[0], py + a[1], 251), (px + b[0], py + b[1], 229)) for a, b in
           ((extend(q[1], q[2], 21 / 20), extend(q[2], q[1], 21 / 20)) for q in WRIST.values())], ex=(0, 0, -105), size="34 x 52 x 20", make="make", why="Joins forearm and palm, tendon holes inside", **k)
    for i, (u, v) in enumerate(((5, -10.5), (5, 10.5), (-12, -10.5), (-12, 10.5))):
        t.screw(f"Neck_Screw_Low_{i + 1}", "cap", 3.0, 22, at(u, v, 236), (0, 0, -1), f"Neck_Pillar_{i + 1}", ("Wrist_Adapter",), f, cb=.01, ex=140, why="Wrist to neck")
    g = [(px + w[0][0], py + w[0][1]) for w in WRIST.values()]
    t.part("Cable_Guide", f, "Joint_Dark", [box(px - 17, px + 25, py - 29, py + 23, 262, 267, 5)], [cyl(4.02, 261, 268, *q) for q in g] + [cyl(7.04, 261, 268, *at(u, v)[:2]) for u in (5, -12) for v in (-10.5, 10.5)],
           ex=(0, 0, -90), size="42 x 52 x 5", make="make", why="Lines the cords up with the wrist", **k)
    for n, q in zip(WRIST, g):
        t.part(f"Eyelet_{n}", f, "Brass", [rev([(.8, 262), (2, 262), (2, 267), (3, 267), (3, 267.8), (1.2, 267.8), (.8, 267)], (*q, 0))], ex=(0, 0, -82), bom="Cord eyelet", size="4 x 1.6 x 5.8", why="Smooth cord hole", **k)
    for i, v in enumerate((-10.5, 10.5)):
        t.screw(f"Guide_Grub_{i + 1}", "grub", 3.0, cx - 12 - 3.5 - (px - 17) - .02, (px - 17, cy + v, 264.5), (-1, 0, 0), "Cable_Guide", (), f, ex=20, why="Locks guide to neck pillars")
    # control board on standoffs
    t.part("Board_Bracket", f, "Alu", [box(cx - 24, cx - 22, cy - 13, cy + 13, 312, 372), box(cx - 23, cx - 8, cy - 13, cy + 13, 369, 372)], ex=(-20, 0, 0), size="26 x 60 x 2", make="make", why="Carries the control board", **k)
    for i, v in enumerate((-8, 8)):
        t.screw(f"Board_Bracket_Screw_{i + 1}", "button", 3.0, 9, at(-14, v, 369), (0, 0, -1), "Forearm_Top_Plate", ("Board_Bracket",), f, ex=40, why="Bracket to top plate")
    t.part("Control_Board", f, "PCB", [box(cx - 30.6, cx - 29, cy - 13, cy + 13, 316, 358)], ex=(-60, 0, 0), size="26 x 42", why="Drives the six motors", **k)
    t.part("Control_Chips", f, "Motor_Black", [box(cx - 32.4, cx - 30.6, cy - 5, cy + 5, 340, 350), box(cx - 32, cx - 30.6, cy - 9, cy - 3, 324, 332), box(cx - 32, cx - 30.6, cy + 2, cy + 8, 324, 332)], ex=(-60, 0, 0), bom="Chips (on board)", why="Part of the board", **k)
    for i, (v, z) in enumerate(((-10.5, 318.5), (-10.5, 355.5), (10.5, 318.5), (10.5, 355.5))):
        t.part(f"Board_Standoff_{i + 1}", f, "Brass", [rod(4, at(-29, v, z), at(-24, v, z))], ex=(-40, 0, 0), bom="Standoff M2", size="4 x 5", why="Spaces the board", **k)
        t.screw(f"Board_Screw_{i + 1}", "button", 2.0, 8.4, at(-30.6, v, z), (-1, 0, 0), "Board_Bracket", ("Control_Board", f"Board_Standoff_{i + 1}"), f, ex=80, why="Board to bracket")


def extend(a, b, k):
    """Point on the line b -> a, k times as far from b."""
    return tuple(q + (p - q) * k for p, q in zip(a, b))


# ================================================================ hand (phases 5, 6)
def loop(x, z, inner):
    """Cord guide: small ring on a post. inner = where the post meets the bone."""
    s = 1 if x > 0 else -1
    lo, hi = sorted((s * inner, x - s * 1.0))
    return [cyl(3.4, z - .5, z + .5, x), box(lo, hi, -.9, .9, z - .5, z + .5)], [cyl(1.9, z - 2, z + 2, x)]


def bone_end(L, h):
    """Far end of a bone: shoulder, stop, tongue. Returns (add, cut)."""
    z = -(L - h["cheek"] - .7)
    w, s, c = h["half"], h["slot"] / 2, h["cheek"]
    add = [box(-h["eye"], h["eye"], -h["tongue"] / 2, h["tongue"] / 2, -L, z + 1.5), rod(2 * h["eye"], (0, -h["tongue"] / 2, -L), (0, h["tongue"] / 2, -L))]
    for q in (-1, 1):
        y0, y1 = sorted((q * s, q * w))
        add.append(box(-c - 1.7, -c - .35, y0, y1, -L + 2.03, z + 2.6))      # stop: the next bone's nib rests here when straight
        add.append(box(-c - 1.7, -1, y0, y1, z, z + 2.6))                  # web that joins the stop to the bone
    return add, [rod(h["brg"][0] + .02, (0, -9, -L), (0, 9, -L))]


def fork(h, nib=2.0):
    """Near end of a bone: two cheeks around the previous tongue, with stop nibs at the back."""
    w, s, c = h["half"], h["slot"] / 2, h["cheek"]
    d = -(h["eye"] + 2.6)
    add = [rod(2 * c, (0, -w, 0), (0, w, 0)), box(-c, c, -w, w, d, 0)]
    for q in (-1, 1):
        y0, y1 = sorted((q * s, q * w))
        add.append(box(-c - 1.7, -c + 1, y0, y1, d + .5, nib))
    return add, [box(-c - 3, c + 3, -s, s, -(h["eye"] + .5), 12), rod(3.02, (0, -9, 0), (0, 9, 0))]


def bone(name, L, h0, h1, nib=2.0):
    """h0, h1: hinge sizes at the base and at the far end (None = fingertip)."""
    add, cut = fork(h0, nib)
    top = -(h0["eye"] + 1.6)
    r0 = h0["half"]
    if h1:
        low, r1 = -(L - h1["cheek"] - .7), h1["half"]
        w = min(r0, r1) * .74
        a, b = top - .25 * (top - low), low + .25 * (top - low)
        body = rev([(0, top), (r0, top), (w, a), (w, b), (r1, low + 1.5), (r1, low), (0, low)])
        e, c = bone_end(L, h1)
        loops = [loop(h0["cord"], top - 2.2, 2), loop(h1["cord"], low + 1.4, 2), loop(-h0["cord"] - .1, top - 2.2, 2), loop(-h1["cord"] - .1, low + 1.4, 2)]
        if L < 20:
            loops = [loop(h1["cord"], (top + low) / 2, 2), loop(-h1["cord"] - .1, (top + low) / 2, 2)]
        add += [body] + e
        cut += c
    else:
        end, rt = -(L - SKIN_T), 3.0
        prof = [(0, top), (r0, top), (3.1, top - 3)] + [(rt * math.cos(math.radians(a)), end + rt - rt * math.sin(math.radians(a))) for a in range(0, 90, 15)] + [(0, end)]
        add += [rev(prof)]
        loops = [loop(h0["cord"], top - 1.0, 2), loop(-h0["cord"] - .1, top - 1.0, 2)] if L > 22 else []
    for a, c in loops:
        add += a
        cut += c
    return add, cut


def anchor_z(L):
    return -(L * .60)


def hinge(t, name, joint, parent, z, h, size):
    """Pin, clip and two bearings of one hinge. Pin turns with the bone; bearings sit in the parent tongue."""
    w, k = h["half"], dict(coll="Hand", loc=name)
    r = 1.5
    prof = [(0, -w - .8), (h["head"] / 2 - .15, -w - .8), (h["head"] / 2, -w - .6), (h["head"] / 2, -w), (r, -w), (r, w + .05), (1.15, w + .05), (1.15, w + .65), (r, w + .65), (r, w + 1.0), (r - .15, w + 1.1), (0, w + 1.1)]
    t.part(f"{name}_Pin", joint, "Steel", [rev(prof, axis=(0, 1, 0))], ex=(0, -22, 0), bom="Hinge pin with head", size=f"3 x {2 * w + 1.9:.1f}", make="make", why="Finger joint axis", **k)
    c = [rev([(1.17, w + .07), (2.9, w + .07), (2.9, w + .63), (1.17, w + .63)], axis=(0, 1, 0))]
    t.part(f"{name}_Clip", joint, "Bearing_Steel", c, [box(-.95, .95, w - 1, w + 2, 0, 5), rod(1.1, (-2.1, w - 1, .3), (-2.1, w + 2, .3)), rod(1.1, (2.1, w - 1, .3), (2.1, w + 2, .3))], ex=(0, 26, 0),
           bom="E-clip DIN 6799", size="2.3", why="Stops the pin sliding out", **k)
    od, bore, bw = h["brg"]
    for i, y in enumerate((-bw - .05, .05)):
        if size == "B":
            P.bearing(t, f"{name}_Bearing_{i + 1}", parent, h["brg"], (y, y + bw), ex=(0, -12 if i == 0 else 12, 0), size="683ZZ (3 x 7 x 3)", why="Finger joint bearing", axis=(0, 1, 0))
        else:
            t.part(f"{name}_Bearing_{i + 1}", parent, "Brass", [rev([(1.53, y), (od / 2, y), (od / 2, y + bw), (1.53, y + bw)], axis=(0, 1, 0))], ex=(0, -12 if i == 0 else 12, 0), bom="Bronze bushing", size="3 x 5 x 2", why="Finger joint bearing", loc=name)
        p = t.parts[f"{name}_Bearing_{i + 1}"]
        p["coll"], p["loc"], p["move"] = "Hand", name, (0, 0, z)
    kind = "683ZZ" if size == "B" else "bronze bushings"
    t.hold(f"{name}_Pin", f"2x {kind} in the tongue", "head", "E-clip DIN 6799-2.3 in groove")
    t.hold(f"{name}_Bearing_1 and _2", "bore in the tongue, on the 3 mm pin", "cheek of the fork", "cheek of the fork (bearings touch each other)")


def finger(t, n):
    L, sizes = digit(n)
    k = dict(coll="Hand", loc=n, make="make")
    for i in range(3):
        h0, h1 = HINGE[sizes[i]], HINGE[sizes[i + 1]] if i < 2 else None
        add, cut = bone(n, L[i], h0, h1, 0.8 if n == "Thumb" and i == 0 else 2.0)   # thumb base stops on its block
        if n == "Thumb" and i == 0:
            cut.append(rod(2.4, (-5.6, 0, -11), (-3.6, 0, -4)))          # room for the return cord behind the open thumb
        t.part(f"{n}_{i + 1}_Bone", f"{n}_{i + 1}", "Bone", add, cut, ex=(0, 0, 0), bom=f"Finger bone {n} {i + 1}", size=f"{L[i]:g} long", why="Finger segment", **k)
        parent = (f"{n}_{i}" if i else ("Palm" if n != "Thumb" else "Thumb_Base"))
        if i == 0 and n != "Thumb":
            parent = f"{n}_Root"
        hinge(t, f"{n}_{i + 1}", f"{n}_{i + 1}", parent, -L[i - 1] if i else 0, h0, sizes[i])
    za = anchor_z(L[2])
    for side, nm in ((1, "Flexor"), (-1, "Return")):
        t.screw(f"{n}_{nm}_Anchor", "button", 2.0, 2.6, (side * 3.2, 0, za), (side, 0, 0), f"{n}_3_Bone", (), f"{n}_3", ex=18, why=f"{nm} cord end")


def unit(a, b):
    d = [q - p for p, q in zip(a, b)]
    n = math.sqrt(sum(c * c for c in d))
    return tuple(c / n for c in d), n


def thumb_axis():
    a, b = (math.radians(v) for v in THUMB["tilt"])        # Rx(a) Ry(b) applied to z
    return (math.sin(b), -math.sin(a) * math.cos(b), math.cos(a) * math.cos(b))


def on_axis(s):
    return tuple(o + s * k for o, k in zip(THUMB["base"], thumb_axis()))


def turn_tangent():
    """Where the thumb return cord meets its drum, in thumb-root axes."""
    a, b = (math.radians(v) for v in THUMB["tilt"])
    d = [p - q for p, q in zip(TURN_ROOT, THUMB["base"])]
    y, z = d[1] * math.cos(a) + d[2] * math.sin(a), -d[1] * math.sin(a) + d[2] * math.cos(a)
    x = d[0] * math.cos(b) - z * math.sin(b)
    r = 6.2 + CORD_D / 2
    t = math.atan2(y, x) + math.acos(r / math.hypot(x, y))
    return r * math.cos(t), r * math.sin(t)


def palm(t):
    global TURN_T
    TURN_T = turn_tangent()
    k = dict(coll="Hand", loc="Palm")
    add, cut = [box(-11, 7, -19, 22, 206, 230, 5)], []
    for n, (o, splay, L, sz) in FINGERS.items():
        h = HINGE[sz[0]]
        e, c = bone_end(0, h)
        zt = h["cheek"] + .7
        body = rev([(0, zt), (h["half"], zt), (h["half"], zt + 2.5), (3.6, zt + 6), (0, zt + 6)])
        lp = [loop(h["cord"], zt + 4.0, 2), loop(-h["cord"] - .1, zt + 4.0, 2)]
        add.append(("xf", o, splay, tuple(e + [body] + lp[0][0] + lp[1][0])))
        cut.append(("xf", o, splay, tuple(c + lp[0][1] + lp[1][1])))
        a = math.radians(splay)
        s = (o[0], o[1] - math.sin(a) * (zt + 4), o[2] + math.cos(a) * (zt + 4))
        d, ln = unit(s, CARPAL[n])
        add.append(rev([(0, 0), (4.2, 0), (3.1, ln * .3), (3.1, ln * .7), (4.4, ln), (0, ln)], s, d))      # metacarpal bone
        FINGER_META[n] = (s, d, ln)
        (py, pz), side = PULLEY[n]
        q = (pz - s[2]) / d[2]
        add.append(rod(6.5, (s[0] + d[0] * q - 2, py, pz), (PULLEY_X[n] - 1.6, py, pz)))                  # pulley boss
        t.notes.append(n)
    for a, b in (("Index", "Middle"), ("Middle", "Ring"), ("Ring", "Little")):                       # cross ties
        p, q = ([FINGER_META[n][0][i] + FINGER_META[n][1][i] * 11 for i in range(3)] for n in (a, b))
        add.append(rod(4.5, p, q))
    ax = thumb_axis()
    add += [rod(10.6, on_axis(10.9), on_axis(20.3)), rod(8, on_axis(15.5), (-6, -14, 214))]              # thumb boss
    cut += [rod(7.02, on_axis(10.8), on_axis(13.9)), rod(7.02, on_axis(17.3), on_axis(20.4)), rod(5.4, on_axis(13), on_axis(18))]
    cut.append(rod(21.6, on_axis(1.9), on_axis(4.1)))                   # room for the thumb cord guide as it turns
    w = WRIST["Thumb"][2]
    g = THUMB_GUIDE
    add += [rod(3.8, (g[0], g[1], g[2] - 1.2), (g[0], g[1], g[2] + 3)), rod(3.4, (g[0], g[1], g[2] + 1.2), (g[0] - 2, -14, 212))]
    cut += [rod(2.2, (w[0], w[1], 231), g), rod(2.2, (g[0], g[1], g[2] + .6), (g[0], g[1], g[2] - 4)), rod(2.8, TURN_ROOT, thumb_root((TURN_T[0], TURN_T[1], 8.6)))]
    t.part("Palm_Frame", "Palm", "Bone", add, cut, one_by_one=True, size="84 x 28 x 85 envelope", make="make", why="Palm and knuckles, like metacarpal bones", **k)
    o = (PALM[0], PALM[1], 0)
    for i, (x, y) in enumerate(((-7.5, -4.5), (-1.5, 1.5), (-4, 18.5))):
        t.screw(f"Palm_Screw_{i + 1}", "cap", 3.0, 26, (x, y, 212), (0, 0, -1), "Palm_Frame", ("Palm_Frame",), "Palm", cb=.01, ex=40, why="Palm to wrist adapter")
        s = t.screws[-1]
        s["into"] = "Wrist_Adapter"
        t.parts["Palm_Frame"]["cut"][-1] = rod(3.4, (x, y, 212), (x, y, 231))
        t.parts["Wrist_Adapter"]["cut"].append(rod(3.02, (o[0] + x, o[1] + y, 229), (o[0] + x, o[1] + y, 238.6)))
    for n in FINGERS:
        finger(t, n)
        (py, pz), side = PULLEY[n]
        x = PULLEY_X[n]
        t.part(f"{n}_Pulley", "Palm", "Brass", [rev([(1.05, -1.4), (3.6, -1.4), (3.6, -1.0), (PULLEY_R, -.3), (PULLEY_R, .3), (3.6, 1.0), (3.6, 1.4), (1.05, 1.4)], (x, py, pz), (1, 0, 0))],
               ex=(16, 0, 0), bom="Guide pulley, bronze", size="7.2 x 2.8", make="make", why="Turns the flexor cord toward the finger", **k)
        t.screw(f"{n}_Pulley_Screw", "button", 2.0, 8, (x + 1.5, py, pz), (1, 0, 0), "Palm_Frame", (), "Palm", ex=28, why="Pulley axle")
        t.hold(f"{n}_Pulley", "bronze pulley on fixed M2 screw", "screw head", "boss on Palm_Frame")
        s, d, _ = FINGER_META[n]
        q = 16.0
        t.screw(f"{n}_Return_Root", "button", 2.0, 3, (s[0] + d[0] * q - 3.4, s[1] + d[1] * q, s[2] + d[2] * q), (-1, 0, 0), "Palm_Frame", (), "Palm", ex=20, why="Return cord end")
    thumb(t)


PULLEY_X = {"Index": 5.8, "Middle": 5.8, "Ring": 5.8, "Little": 6.6}
FINGER_META = {}
THUMB_CORD = (8.6, 3.0)                     # flexor guide on the thumb block (x, z)


def thumb_root(p):
    """Point given in thumb-root axes -> palm axes (z = world height)."""
    a, b = (math.radians(v) for v in THUMB["tilt"])
    x, y, z = p
    x, z = x * math.cos(b) + z * math.sin(b), -x * math.sin(b) + z * math.cos(b)
    y, z = y * math.cos(a) - z * math.sin(a), y * math.sin(a) + z * math.cos(a)
    return tuple(o + v for o, v in zip(THUMB["base"], (x, y, z)))


_g = math.radians(sum(POSES["Thumb_turn"]) / 2)     # guide sits half way round the thumb's turn
THUMB_GUIDE = thumb_root((10.0 * math.cos(_g), 10.0 * math.sin(_g), 11.5))
TURN_ROOT = (7.6, -13.0, 209.83)             # where the thumb's return cord is anchored


def thumb(t):
    k = dict(coll="Hand", loc="Thumb")
    h = HINGE["B"]
    t.part("Thumb_Base_Block", "Thumb_Base", "Joint_Dark", [box(-h["eye"], h["eye"], -3.1, 3.1, 0, 6), rod(2 * h["eye"], (0, -3.1, 0), (0, 3.1, 0)),
           rev([(0, 5.2), (7.4, 5.2), (7.4, 5.9), (6.2, 6.2), (6.2, 7.0), (7.0, 7.3), (7.0, 7.9), (6.2, 8.2), (6.2, 9.0), (7.4, 9.3), (7.4, 10.0), (2.4, 10.0), (2.4, 10.7), (0, 10.7)])] +
           loop(THUMB_CORD[0], THUMB_CORD[1], 4)[0] + loop(-h["cord"] - .1, 1.8, 4)[0],
           [rod(7.02, (0, -9, 0), (0, 9, 0)), cyl(3.02, 4.2, 12), cyl(1.9, 1, 4.6, THUMB_CORD[0]), cyl(1.9, 0, 2.62, -h["cord"] - .1)], ex=(0, 0, -14), bom="Thumb turn block with pulley", size="14.8 dia", make="make", why="Turns the thumb toward the fingers", **k)
    t.part("Thumb_Turn_Pin", "Thumb_Base", "Steel", [rev([(0, 4.4), (1.5, 4.4), (1.5, 20.45), (2.4, 20.45), (2.4, 21.25), (0, 21.25)])], ex=(0, 0, 26), bom="Hinge pin with head", size="3 x 16.9", make="make", why="Thumb rotation axis", **k)
    t.part("Thumb_Return_Crimp", "Thumb_Base", "Steel", [cyl(1.5, 2.65, 4.6, -h["cord"] - .1)], ex=(-8, 0, 0), bom="Cord crimp", size="1.5 x 2", why="Return cord end", **k)
    t.screw("Thumb_Turn_Grub", "grub", 2.0, 4.6, (0, 6.15, 8.6), (0, 1, 0), "Thumb_Base_Block", (), "Thumb_Base", ex=16, why="Locks the pin in the thumb block")
    for i, z in enumerate((10.85, 17.35)):
        P.bearing(t, f"Thumb_Turn_Bearing_{i + 1}", "Thumb_Root", (7.0, 3.0, 3.0), (z, z + 3), ex=(0, 0, -7 if i == 0 else 13), size="683ZZ (3 x 7 x 3)", why="Thumb rotation bearing")
        t.parts[f"Thumb_Turn_Bearing_{i + 1}"].update(coll="Hand", loc="Thumb")
    t.hold("Thumb_Turn_Pin", "2x 683ZZ in Palm_Frame", "head above the upper bearing", "locked in Thumb_Base_Block by M2 grub screw")
    t.hold("Thumb_Turn_Bearing_1 and _2", "bores in Palm_Frame", "shoulder in the bore, pin head", "shoulder in the bore, collar of Thumb_Base_Block")
    t.screw("Thumb_Turn_Return_Root", "button", 2.0, 4, (7, -13, TURN_ROOT[2]), (1, 0, 0), "Palm_Frame", (), "Palm", ex=15, why="Thumb return spring cord end")
    finger(t, "Thumb")


def add_to(t):
    for n, v in frames().items():
        P.FRAMES[n] = (0, 0, 0)            # hand and spool parts are already in joint axes
    forearm(t)
    palm(t)
    return t
