"""Exact-solid STEP version of the SCARA arm with hand (mm), made with CadQuery.

Blender only stores meshes, so it cannot write STEP. This script reads the constants
block of build_scara_hand.py, so lengths and joint positions are the same. Finger
shapes are simplified: tapered bars with rounded ends, tongue-and-slot hinges, pins.

    pip install cadquery                     (Python 3.9 to 3.12)
    python cad/build_step_hand.py [theta1 theta2 z_mm grip]     default 0 0 0 0

Output: cad/scara_hand.step. After writing, the file is read back and measured.
"""
import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = open(os.path.join(HERE, "build_scara_hand.py")).read()
exec(SRC.split("# === CONSTANTS START ===")[1].split("# === CONSTANTS END ===")[0])

GREY, BLUE, ORANGE = cq.Color(0.2, 0.21, 0.23), cq.Color(0.1, 0.3, 0.75), cq.Color(0.95, 0.45, 0.1)
STEEL, HAND, DARK, RUBBER = cq.Color(0.75, 0.77, 0.8), cq.Color(0.8, 0.82, 0.85), cq.Color(0.12, 0.12, 0.13), cq.Color(0.05, 0.05, 0.05)
at = lambda x=0, y=0, z=0: cq.Location(cq.Vector(x, y, z))
turn = lambda axis, deg: cq.Location(cq.Vector(0, 0, 0), cq.Vector(*axis), deg)


def cyl(d, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


def cyl_y(d, length, z=0.0):
    return cq.Workplane("XZ", origin=(0, length / 2, z)).circle(d / 2).extrude(length)


def box(x, y, z):
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False).translate((x[0], y[0], z[0]))


def link(length, width, z):
    t = z[1] - z[0]
    return (cq.Workplane("XY").center(length / 2, 0).slot2D(length + width, width).extrude(t)
            .edges("|Z or #Z").edges("<Z or >Z").chamfer(1.5)
            .cut(cyl(ARM_HOLE_D, -1, t + 1)).cut(cyl(ARM_HOLE_D, -1, t + 1, length)))


def ring(od, z):
    return cyl(od, *z).cut(cyl(ARM_HOLE_D, z[0] - 1, z[1] + 1))


def tongue(eye, z_eye, z_root):
    lo, hi = sorted((z_eye, z_root))
    return cyl_y(2 * eye, TONGUE_W, z_eye).union(box((-eye, eye), (-TONGUE_W / 2, TONGUE_W / 2), (lo, hi)))


def segment(length, r0, r1, eye, side, pad):
    """Same frame as in Blender: origin on the hinge axis, pointing along -Z."""
    end = length if pad else length - r1 - JOINT_GAP
    if pad:
        body = (cq.Workplane("XZ").moveTo(0, r0).lineTo(r0, r0).lineTo(r1, -(end - r1))
                .radiusArc((0, -end), r1).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    else:
        body = (cq.Workplane("XZ").moveTo(0, r0).lineTo(r0, r0).lineTo(r1, -end).lineTo(0, -end).close()
                .revolve(360, (0, 0, 0), (0, 1, 0)))
    keep = cyl_y(2 * r0 + 0.04, 60).union(box((-30, 30), (-30, 30), (-length - 5, -1)))
    body = body.intersect(keep).cut(box((-30, 30), (-SLOT_W / 2, SLOT_W / 2), (-eye - 0.7, 30)))
    if not pad:
        body = body.union(tongue(eye, -length, -(end - 1.5))).cut(cyl_y(HAND_HOLE_D, 60, -length))
    body = body.cut(cyl_y(HAND_HOLE_D, 60))
    rubber = None
    if pad:
        back, a, b, c, proud = pad
        s = length - back
        rs = r0 + (r1 - r0) * min(1, s / (length - r1))
        ball = cq.Solid.makeSphere(1, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90, 90, 360)
        rubber = cq.Workplane(obj=ball.transformGeometry(cq.Matrix(
            [[c, 0, 0, side * (rs + proud - c)], [0, b, 0, 0], [0, 0, a, -s], [0, 0, 0, 1]])))
        body = body.cut(rubber)
    return body, rubber


def digit(name, dia, lengths, eye, side, pad, bends):
    """Nested assembly: each segment sits in the frame of the one before it."""
    total, r, s = sum(lengths), dia / 2, 0.0
    parts = []
    for i, length in enumerate(lengths):
        ra = r - FINGER_TAPER * s / total
        s += length
        rb = r - FINGER_TAPER * s / total
        body, rubber = segment(length, ra, rb, eye, side, pad if i == 2 else None)
        a = cq.Assembly(body, name=f"{name}_{i + 1}", color=HAND)
        a.add(cyl_y(HAND_PIN_D, 2 * ra + 0.8), name=f"{name}_{i + 1}_Pin", color=STEEL)
        if rubber:
            a.add(rubber, name=f"{name}_Pad", color=RUBBER)
        parts.append(a)
    for i in (2, 1):
        parts[i - 1].add(parts[i], name=f"{name}_{i + 1}", loc=at(z=-lengths[i - 1]) * turn((0, 1, 0), -side * bends[i]))
    return parts[0]


def palm():
    zp, w, t = PALM_Z[1], PALM_W / 2, PALM_T / 2
    low = PALM_BODY_BOTTOM - zp
    body = (cq.Workplane("XY").rect(2 * (t - 1), 2 * (w - 7)).workplane(offset=-35).rect(2 * t, 2 * (w - 3)).loft(ruled=True)
            .union(cq.Workplane("XY", origin=(0, 0, -35)).rect(2 * t, 2 * (w - 3))
                   .workplane(offset=low + 11 + 35).rect(2 * t, 2 * w).loft(ruled=True))
            .union(box((-t, t), (-w, w), (low, low + 11))))
    # round the four long corners with one rounded envelope
    body = body.intersect(cq.Workplane("XY", origin=(0, 0, low - 1)).rect(2 * t, 2 * w).extrude(-low + 2).edges("|Z").fillet(9.5))
    body = body.intersect(cq.Workplane("XY", origin=(0, 0, low)).rect(2 * t, 2 * w).extrude(-low).edges("<Z").chamfer(1.5))
    bx, by, bz = THUMB_BASE
    z0, z1 = bz + 14.5 - zp, bz + 28 - zp
    dx, dy = -1 - bx, -28 - by
    boss = (cq.Workplane("XY").center(0, 0).slot2D(math.hypot(dx, dy) + 22, 22).extrude(z1 - z0)
            .translate((math.hypot(dx, dy) / 2, 0, 0)).rotate((0, 0, 0), (0, 0, 1), math.degrees(math.atan2(dy, dx)))
            .translate((bx, by, z0)))
    ball = cq.Solid.makeSphere(1, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90, 90, 360)
    mound = cq.Workplane(obj=ball.transformGeometry(cq.Matrix([[14, 0, 0, 5], [0, 18, 0, -19], [0, 0, 29, -45], [0, 0, 0, 1]])))
    body = body.union(boss).union(mound).cut(cyl(10.5, z0 - 1, z1 + 1, bx, by))
    zk = PALM_Z[0] - zp
    for y, _, _, eye in FINGERS.values():
        body = body.union(tongue(eye, zk, low + 3).translate((0, y, 0))).cut(cyl_y(HAND_HOLE_D, 14, zk).translate((0, y, 0)))
    return body


def build(t1=0.0, t2=0.0, z=0.0, grip=0.0):
    g = grip * grip * (3 - 2 * grip)
    mix = lambda pair: pair[0] + (pair[1] - pair[0]) * g
    bends = {k: [mix(p) for p in v] for k, v in POSES.items() if k != "Thumb_turn"}
    b = BASE_SIZE / 2 - BOLT_INSET
    plate = cq.Workplane("XY").rect(BASE_SIZE, BASE_SIZE).extrude(BASE_T).edges("|Z").fillet(BASE_CORNER_R)
    for x in (-b, b):
        for y in (-b, b):
            plate = plate.cut(cyl(BOLT_D, -1, BASE_T + 1, x, y))
    column = cyl(COLUMN_D, BASE_T, COLUMN_TOP).union(cyl(FLANGE_D, BASE_T, BASE_T + FLANGE_T)).cut(cyl(ARM_HOLE_D, SHOULDER_PIN_Z[0], COLUMN_TOP + 1))

    # hand, from the tips back to the wrist
    bx, by, bz = THUMB_BASE
    tb = tongue(THUMB_EYE_R, 0, 12).union(cyl(19, 11, 14)).union(cyl(10, 13, 29)).union(cyl(16, 28.4, 31.5)).cut(cyl_y(HAND_HOLE_D, 60))
    thumb = cq.Assembly(tb, name="Thumb_Base", color=DARK)
    thumb.add(digit("Thumb", THUMB_D, THUMB_LEN, THUMB_EYE_R, -1, THUMB_PAD, bends["Thumb"]), name="Thumb_1",
              loc=turn((0, 1, 0), bends["Thumb"][0] - 90))
    hand = cq.Assembly(palm(), name="Palm", color=HAND)
    for n, (y, d, lengths, eye) in FINGERS.items():
        hand.add(digit(n, d, lengths, eye, 1, PAD, bends[n]), name=n + "_1",
                 loc=at(0, y, PALM_Z[0] - PALM_Z[1]) * turn((0, 1, 0), -bends[n][0]))
    hand.add(thumb, name="Thumb_Base", loc=at(bx, by, bz - PALM_Z[1]) * turn((0, 0, 1), mix(POSES["Thumb_turn"])))
    px, py = PALM_OFFSET
    h = WRIST_Z[1] - WRIST_Z[0]
    plate2 = (cq.Workplane("XY").slot2D(math.hypot(px, py) + 32, 32).extrude(h - 7).translate((math.hypot(px, py) / 2, 0, 7))
              .rotate((0, 0, 0), (0, 0, 1), math.degrees(math.atan2(py, px))))
    wrist = plate2.union(cq.Workplane("XY").rect(22, 60).extrude(9).edges("|Z").fillet(9).translate((px, py, 0)))

    z2 = LINK2_Z[0]
    j3 = cq.Assembly(name="J3_Quill")
    j3.add(cyl(SHAFT_D, *(v - z2 for v in SHAFT_Z)), name="Quill_Shaft", color=STEEL)
    j3.add(wrist, name="Wrist", loc=at(z=WRIST_Z[0] - z2), color=DARK)
    j3.add(hand, name="Palm", loc=at(px, py, WRIST_Z[0] - z2))
    j2 = cq.Assembly(name="J2_Elbow")
    j2.add(link(L2, LINK2_W, LINK2_Z), name="Link_2", color=ORANGE)
    j2.add(ring(COLLAR_OD, [v - z2 for v in COLLAR_Z]), name="Guide_Collar", loc=at(L2), color=STEEL)
    j2.add(j3, name="J3_Quill", loc=at(L2, 0, z))
    z1 = LINK1_Z[0]
    j1 = cq.Assembly(name="J1_Shoulder")
    j1.add(link(L1, LINK1_W, LINK1_Z), name="Link_1", color=BLUE)
    j1.add(ring(ELBOW_SPACER_D, [v - z1 for v in ELBOW_SPACER_Z]), name="Elbow_Spacer", loc=at(L1), color=STEEL)
    j1.add(cyl(ARM_PIN_D, *(v - z1 for v in ELBOW_PIN_Z)), name="Elbow_Pin", loc=at(L1), color=STEEL)
    j1.add(j2, name="J2_Elbow", loc=at(L1, 0, z2 - z1) * turn((0, 0, 1), t2))
    asm = cq.Assembly(name="SCARA_Hand")
    asm.add(plate, name="Base", color=GREY)
    asm.add(column, name="Column", color=GREY)
    asm.add(ring(SHOULDER_SPACER_D, SHOULDER_SPACER_Z), name="Shoulder_Spacer", color=STEEL)
    asm.add(cyl(ARM_PIN_D, *SHOULDER_PIN_Z), name="Shoulder_Pin", color=STEEL)
    asm.add(j1, name="J1_Shoulder", loc=at(z=z1) * turn((0, 0, 1), t1))
    return asm


def verify(path, t1, t2, z):
    """Read the STEP file back and measure the arm pins and the tool shaft."""
    shape = cq.importers.importStep(path)
    solids = shape.solids().vals()
    pins = []
    for s in solids:                                     # plain 16 mm cylinders: 2 pins and the shaft
        bb = s.BoundingBox()
        if abs(bb.xlen - ARM_PIN_D) < 0.01 and abs(bb.ylen - ARM_PIN_D) < 0.01 and len(s.Faces()) == 3:
            pins.append((bb.zmax, bb.center.x, bb.center.y))
    pins.sort()
    (_, x0, y0), (_, x1, y1), (_, x2, y2) = pins
    print(f"{len(solids)} solids, all valid: {all(s.isValid() for s in solids)}")
    print(f"shoulder to elbow {math.hypot(x1 - x0, y1 - y0):.4f}   elbow to tool axis {math.hypot(x2 - x1, y2 - y1):.4f}")
    moving = [bb for bb in (s.BoundingBox() for s in solids) if math.hypot(bb.center.x - x0, bb.center.y - y0) > 1]
    print(f"tool axis at x = {x2:.4f}, y = {y2:.4f}   lowest point of hand Z = {min(bb.zmin for bb in moving):.2f}")


if __name__ == "__main__":
    vals = [float(a) for a in sys.argv[1:5]] + [0.0] * 4
    out = os.path.join(HERE, "scara_hand.step")
    build(*vals[:4]).export(out)
    print("wrote", out)
    verify(out, *vals[:3])
