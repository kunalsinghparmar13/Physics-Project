"""STEP file of the full arm, hand skeleton and hardware, made with CadQuery.

    python cad/build_step_human.py [theta1 theta2 z_mm grip]

Reads the same parts table as Blender (human_parts.py). Screw threads are plain rods,
finger shapes are simplified. Skin, nails and tendons are soft parts and are left out.
"""
import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_step_hand as T           # noqa: E402
import human_parts as P               # noqa: E402

RGB = {"Base_DarkGrey": (.2, .21, .23), "Cover_DarkGrey": (.2, .21, .23, .35), "Steel": (.75, .77, .8), "Bearing_Steel": (.85, .86, .88), "Brass": (.8, .62, .25),
       "Alu": (.7, .72, .75), "Motor_Black": (.08, .08, .09), "Link1_Blue": (.1, .3, .75), "Link2_Orange": (.95, .45, .1), "Joint_Dark": (.12, .12, .13),
       "Servo_Blue": (.1, .3, .65), "Cover_Clear": (.35, .37, .4, .3)}
DIR = {"+Z": (0, 0, 1), "-Z": (0, 0, -1), "+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0)}


def prim(p):
    k = p[0]
    if k == "cyl":
        return T.cyl(*p[1:])
    if k == "rev":
        return cq.Workplane("XZ").polyline(p[1]).close().revolve(360, (0, 0, 0), (0, 1, 0)).translate((p[2], p[3], 0))
    if k == "bar":
        (x0, y0), (x1, y1), w, z0, z1, _ = p[1:]
        L, a = math.hypot(x1 - x0, y1 - y0), math.degrees(math.atan2(y1 - y0, x1 - x0))
        return cq.Workplane("XY").center(L / 2, 0).slot2D(L + w, w).extrude(z1 - z0).rotate((0, 0, 0), (0, 0, 1), a).translate((x0, y0, z0))
    if k == "box":
        b = T.box(p[1:3], p[3:5], p[5:7])
        return b.edges("|Z").fillet(p[7]) if p[7] else b
    if k == "rod":
        return cq.Workplane(obj=cq.Solid.makeCylinder(p[1] / 2, p[4], cq.Vector(*p[2]), cq.Vector(0, 1, 0)))
    if k == "thread":
        return T.cyl(p[1], p[2], p[3], p[4], p[5])
    if k == "bolt":
        d, length, at, face, head = p[1:]
        n = cq.Vector(*DIR[face])
        hd, hh = (1.75 * d, 0.55 * d) if head == "button" else (1.55 * d, d)
        o = cq.Vector(*at)
        s = cq.Solid.makeCylinder(d / 2, length + 0.01, o - n * length, n).fuse(cq.Solid.makeCylinder(hd / 2, hh, o, n))
        return cq.Workplane(obj=s.cut(cq.Solid.makeCylinder(0.29 * d, hh, o + n * (0.3 * hh), n)))
    raise ValueError(k)


def shape(part):
    solids = [prim(a) for a in part["add"]]
    if part["qty"] > 1 or part["add"][0][0] == "bolt":
        return cq.Workplane(obj=cq.Compound.makeCompound([s for w in solids for s in w.vals()]))
    w = solids[0]
    for s in solids[1:]:
        w = w.union(s)
    for c in part["cut"]:
        w = w.cut(prim(c))
    return w


def finger_hardware(name, r, eye_parent=True):
    """Pin with head, clip, and the two bearings of one hinge, centred on its axis (Y)."""
    seat = r - P.PIN_RECESS
    y = lambda d, a, b: cq.Workplane(obj=cq.Solid.makeCylinder(d / 2, b - a, cq.Vector(0, a, 0), cq.Vector(0, 1, 0)))
    pin = y(P.HAND_PIN_D, -seat, r - 0.15).union(y(P.PIN_HEAD_D, -seat - P.PIN_HEAD_T, -seat))
    g0, g1 = seat + 0.05, seat + 0.05 + P.CLIP_T
    pin = pin.cut(y(12, g0, g1).cut(y(4, g0, g1)))
    clip = y(P.PIN_HEAD_D, g0 + .02, g1 - .02).cut(y(4.1, g0 - 1, g1 + 1)).cut(T.box((-1.7, 1.7), (g0 - 1, g1 + 1), (0, 9)))
    od, bore, w = P.FINGER_BRG
    brg = [y(od, c - w / 2, c + w / 2).cut(y(bore + .1, c - w, c + w)) for c in (-2.1, 2.1)]
    return pin, clip, cq.Workplane(obj=cq.Compound.makeCompound([b.val() for b in brg]))


def digit(name, dia, lengths, eye, side, pad, bends):
    total, r, s, parts = sum(lengths), dia / 2, 0.0, []
    for i, length in enumerate(lengths):
        ra = r - P.FINGER_TAPER * s / total
        s += length
        rb = r - P.FINGER_TAPER * s / total
        body, rubber = T.segment(length, ra, rb, eye, side, pad if i == 2 else None)
        seat = ra - P.PIN_RECESS
        for k in (-1, 1):
            body = body.cut(T.cyl_y(P.PIN_HEAD_D + 0.8, 10).translate((0, k * (seat + 5), 0)))
        if i < 2:
            body = body.cut(T.cyl_y(P.FINGER_BRG[0] + 0.05, 7.1, -length))
        a = cq.Assembly(body, name=f"{name}_{i + 1}", color=T.HAND)
        pin, clip, brg = finger_hardware(name, ra)
        a.add(pin, name=f"{name}_{i + 1}_Pin", color=T.STEEL)
        a.add(clip, name=f"{name}_{i + 1}_Clip", color=T.STEEL)
        a.add(brg, name=f"{name}_{i}_Bearings", color=T.STEEL)
        if rubber:
            a.add(rubber, name=f"{name}_Pad", color=T.RUBBER)
        parts.append(a)
    for i in (2, 1):
        parts[i - 1].add(parts[i], name=f"{name}_{i + 1}", loc=T.at(z=-lengths[i - 1]) * T.turn((0, 1, 0), -side * bends[i]))
    return parts[0]


def build(t1=0.0, t2=0.0, z=0.0, grip=0.0):
    g = grip * grip * (3 - 2 * grip)
    mix = lambda q: q[0] + (q[1] - q[0]) * g
    bends = {k: [mix(p) for p in v] for k, v in P.POSES.items() if k != "Thumb_turn"}
    frame = {n: cq.Assembly(name=n) for n in ("Base", "Link_1", "Link_2", "J3_Quill")}
    for p in P.table():
        frame[p["parent"]].add(shape(p), name=p["name"] + ("_part" if p["name"] in frame else ""), color=cq.Color(*RGB[p["mat"]]), loc=T.at(z=-P.FRAME_Z[p["parent"]]))
    palm = T.palm()
    zk = P.PALM_Z[0] - P.PALM_Z[1]
    for n, (y, *_r) in P.FINGERS.items():
        palm = palm.cut(T.cyl_y(P.FINGER_BRG[0] + 0.05, 7.1, zk).translate((0, y, 0)))
    hand = cq.Assembly(palm, name="Palm", color=T.HAND)
    for n, (y, d, lengths, eye) in P.FINGERS.items():
        hand.add(digit(n, d, lengths, eye, 1, P.PAD, bends[n]), name=n, loc=T.at(0, y, zk) * T.turn((0, 1, 0), -bends[n][0]))
    tb = (T.tongue(P.THUMB_EYE_R, 0, 12).union(T.cyl(19, 11, 14)).union(T.cyl(10, 13, 29)).union(T.cyl(16, 28.4, 32.8))
          .cut(T.cyl_y(P.FINGER_BRG[0] + 0.05, 60)).cut(T.cyl(3.2, 6.5, 40)))
    thumb = cq.Assembly(tb, name="Thumb_Base", color=T.DARK)
    thumb.add(digit("Thumb", P.THUMB_D, P.THUMB_LEN, P.THUMB_EYE_R, -1, P.THUMB_PAD, bends["Thumb"]), name="Thumb", loc=T.turn((0, 1, 0), bends["Thumb"][0] - 90))
    bx, by, bz = P.THUMB_BASE
    hand.add(thumb, name="Thumb_Base", loc=T.at(bx, by, bz - P.PALM_Z[1]) * T.turn((0, 0, 1), mix(P.POSES["Thumb_turn"])))
    frame["J3_Quill"].add(hand, name="Hand", loc=T.at(*P.PALM_OFFSET, P.PALM_Z[1] - P.FRAME_Z["J3_Quill"]))
    frame["Link_2"].add(frame["J3_Quill"], name="J3_Quill", loc=T.at(P.L2, 0, z))
    frame["Link_1"].add(frame["Link_2"], name="Link_2", loc=T.at(P.L1, 0, P.FRAME_Z["Link_2"] - P.FRAME_Z["Link_1"]) * T.turn((0, 0, 1), t2))
    asm = cq.Assembly(name="SCARA_Human")
    asm.add(frame["Base"], name="Base")
    asm.add(frame["Link_1"], name="Link_1", loc=T.at(z=P.FRAME_Z["Link_1"]) * T.turn((0, 0, 1), t1))
    return asm


if __name__ == "__main__":
    v = [float(a) for a in sys.argv[1:5]] + [0.0] * 4
    out = os.path.join(HERE, "scara_human.step")
    build(*v[:4]).export(out)
    solids = cq.importers.importStep(out).solids().vals()
    print(len(solids), "solids, all valid:", all(s.isValid() for s in solids))
    axes = {}
    for s in solids:                                                 # long 16 mm pins and shaft
        b = s.BoundingBox()
        if abs(b.xlen - 16) < .01 and abs(b.ylen - 16) < .01 and b.zlen > 60:
            axes[round(b.zlen)] = (b.center.x, b.center.y)
    s, e, t = axes[81], axes[73], axes[170]
    print(f"shoulder to elbow {math.dist(s, e):.4f}, elbow to tool axis {math.dist(e, t):.4f}")
