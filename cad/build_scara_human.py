"""SCARA arm with a human-like hand and all of its hardware, in Blender.

  Blender -b --factory-startup --python cad/build_scara_human.py -- [--checks-only | --no-video | --no-render]

Sizes: constants block of build_scara_hand.py. Hardware: human_parts.py.
Sliders on SCARA_CTRL: theta1_deg, theta2_deg, z_mm, grip, plus
  skin   1 = human skin, 0.3 = see-through, 0 = bare mechanism
  cover  1 = closed column and actuator housing, 0.15 = see the motors inside
"""
import json
import math
import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_scara_hand as H          # noqa: E402  mesh tools, rig, measuring
import human_parts as P               # noqa: E402

MM = 0.001
SKIN_VOXEL = 0.75                     # mm
NAIL_BACK = 7.6                       # nail centre behind the fingertip
H.COLORS.update({
    "Alu": ((0.50, 0.52, 0.55), 1.0, 0.38), "Brass": ((0.62, 0.42, 0.13), 1.0, 0.32),
    "Bearing_Steel": ((0.78, 0.79, 0.81), 1.0, 0.16), "Motor_Black": ((0.018, 0.018, 0.02), 0.4, 0.4),
    "Servo_Blue": ((0.015, 0.10, 0.42), 0.0, 0.35), "Tendon_Red": ((0.55, 0.02, 0.015), 0.0, 0.5),
    "Tendon_White": ((0.80, 0.80, 0.74), 0.0, 0.6), "Cover_DarkGrey": ((0.045, 0.05, 0.058), 0.2, 0.45),
    "Cover_Clear": ((0.10, 0.11, 0.125), 0.1, 0.35), "Skin": ((0.60, 0.34, 0.235), 0.0, 0.46),
    "Nail": ((0.68, 0.37, 0.29), 0.0, 0.25)})
TENDONS = {}                          # name -> [(x, y, z world mm at rest, bone)]
STATE = {}


# ------------------------------------------------------------- parts from the table
def closed_rev(profile, x, y, seg=64):
    n = len(profile)
    v = [(x + r * math.cos(2 * math.pi * i / seg), y + r * math.sin(2 * math.pi * i / seg), z)
         for r, z in profile for i in range(seg)]
    f = [(k * seg + i, k * seg + (i + 1) % seg, (k + 1) % n * seg + (i + 1) % seg, (k + 1) % n * seg + i)
         for k in range(n) for i in range(seg)]
    return H.solid(v, f)


FACE = {"+Z": Matrix(), "-Z": Matrix.Rotation(math.pi, 4, "X"), "+X": Matrix.Rotation(math.pi / 2, 4, "Y"),
        "-X": Matrix.Rotation(-math.pi / 2, 4, "Y"), "+Y": Matrix.Rotation(-math.pi / 2, 4, "X"), "-Y": Matrix.Rotation(math.pi / 2, 4, "X")}
_bolts = {}


def bolt(d, length, at, face, head):
    key = (d, length, head)
    if key not in _bolts:
        hd, hh = (1.75 * d, 0.55 * d) if head == "button" else (1.55 * d, d)
        c = 0.18 * d if head == "button" else 0.08 * d
        b = H.lathe([(d / 2 - 0.12 * d, -length), (d / 2, -length + 0.12 * d), (d / 2, 0), (hd / 2, 0), (hd / 2, hh - c), (hd / 2 - c, hh)], 32)
        hexa = H.lathe([(0.31 * d, 0.3 * hh), (0.31 * d, hh + 1)], 6)
        b = H.cut(b, hexa)
        _bolts[key] = ([v.co.copy() for v in b.data.vertices], [tuple(p.vertices) for p in b.data.polygons])
        bpy.data.meshes.remove(b.data)
    m = Matrix.Translation(at) @ FACE[face]
    return [m @ v for v in _bolts[key][0]], _bolts[key][1]


def prim(p):
    k = p[0]
    if k == "cyl":
        return H.cyl(p[1], p[2], p[3], (p[4], p[5]))
    if k == "rev":
        return closed_rev(p[1], p[2], p[3])
    if k == "bar":
        return H.capsule(p[1], p[2], p[3] / 2, p[4], p[5], p[6])
    if k == "box":
        x0, x1, y0, y1, z0, z1, r = p[1:]
        if not r:
            return H.box((x0, x1), (y0, y1), (z0, z1))
        cx, cy, hx, hy, c = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2, min(0.6, r / 3)
        rings = [H.rrect(hx - c, hy - c, r - c, z0), H.rrect(hx, hy, r, z0 + c), H.rrect(hx, hy, r, z1 - c), H.rrect(hx - c, hy - c, r - c, z1)]
        return H.stack([[(x + cx, y + cy, z) for x, y, z in g] for g in rings])
    if k == "rod":                                     # rod along +Y from its start point
        d, (x, y, z), _, length = p[1:]
        o = H.cyl(d, 0, length)
        o.data.transform(Matrix.Translation((x, y, z)) @ Matrix.Rotation(-math.pi / 2, 4, "X"))
        return o
    if k == "thread":                                  # ridged rod, reads as a screw thread
        d, z0, z1, x, y = p[1:]
        prof, z = [], z0
        while z < z1 - 1.9:
            prof += [(d / 2 - 0.6, z), (d / 2, z + 0.5), (d / 2, z + 1.0), (d / 2 - 0.6, z + 1.5)]
            z += 2
        return H.lathe(prof, 32, (x, y))
    raise ValueError(k)


def merged(prims):
    """Separate copies (screws, bearings, rails) in one object, no booleans."""
    verts, faces = [], []
    for p in prims:
        if p[0] == "bolt":
            v, f = bolt(*p[1:])
        else:
            o = prim(p)
            v, f = [x.co.copy() for x in o.data.vertices], [tuple(q.vertices) for q in o.data.polygons]
            bpy.data.meshes.remove(o.data)
        n = len(verts)
        verts += v
        faces += [tuple(i + n for i in q) for q in f]
    return H.solid(verts, faces)


COLLECTION = {"base": "Base", "link1": "Link1", "link2": "Link2", "quill": "Hand"}


def build_part(p):
    separate = p["qty"] > 1 or p["add"][0][0] == "bolt"
    ob = merged(p["add"]) if separate else H.join(prim(p["add"][0]), *[prim(a) for a in p["add"][1:]])
    if p["cut"]:
        ob = H.cut(ob, *[prim(c) for c in p["cut"]])
    ob.data.transform(Matrix.Translation((0, 0, -P.FRAME_Z[p["parent"]])))
    parent = {"Base": H.OBJ.get("Base"), "Link_1": H.OBJ.get("Link_1") or H.OBJ["J1_Shoulder"] if p["parent"] == "Link_1" else None,
              "Link_2": H.OBJ.get("Link_2") or H.OBJ["J2_Elbow"] if p["parent"] == "Link_2" else None,
              "J3_Quill": H.OBJ.get("J3_Quill")}[p["parent"]]
    return H.finish(ob, p["name"], COLLECTION[p["group"]], parent, (0, 0, 0), [p["mat"]], p["group"])


def stage_arm(groups=("base", "link1", "link2", "quill")):
    for g in groups:
        if g == "link1":
            H.empty("J1_Shoulder", H.OBJ["Base"], (0, 0, P.FRAME_Z["Link_1"]), 60)
        if g == "link2":
            H.empty("J2_Elbow", H.OBJ["Link_1"], (P.L1, 0, P.FRAME_Z["Link_2"] - P.FRAME_Z["Link_1"]), 60)
        if g == "quill":
            H.empty("J3_Quill", H.OBJ["Link_2"], (P.L2, 0, 0), 40)
            H.empty("TCP", H.OBJ["J3_Quill"], (0, 0, P.PINCH_Z - P.FRAME_Z["J3_Quill"]), 15, "SPHERE")
        for p in P.table():
            if p["group"] == g:
                build_part(p)


# ----------------------------------------------------------------- skeleton hand
def rod_between(d, a, b):
    a, b = Vector(a), Vector(b)
    o = H.cyl(d, 0, (b - a).length, seg=20)
    o.data.transform(Matrix.Translation(a) @ (b - a).to_track_quat("Z", "Y").to_matrix().to_4x4())
    return o


def tendon_x(eye):
    return eye + 0.95


def joint_bearings(name, coll_parent, at, group):
    od, bore, w = P.FINGER_BRG
    parts = []
    for s in (-1, 1):
        y0 = s * (P.TONGUE_W / 2 - 0.15 - w / 2)
        o = prim(P.bearing(od, bore, -w / 2, w / 2))
        o.data.transform(Matrix.Translation((at[0], at[1] + y0, at[2])) @ Matrix.Rotation(math.pi / 2, 4, "X"))
        parts.append(o)
    v, f = [], []
    for o in parts:
        n = len(v)
        v += [x.co.copy() for x in o.data.vertices]
        f += [tuple(i + n for i in q.vertices) for q in o.data.polygons]
        bpy.data.meshes.remove(o.data)
    H.finish(H.solid(v, f), name, "Hand", coll_parent, (0, 0, 0), ["Bearing_Steel"], group)


def hinge_pin(name, parent, r):
    """Pin with a head on one side and a spring clip in a groove on the other."""
    d, hd = P.HAND_PIN_D, P.PIN_HEAD_D
    seat = r - P.PIN_RECESS
    g0, g1 = seat + 0.05, seat + 0.05 + P.CLIP_T
    turn = Matrix.Rotation(-math.pi / 2, 4, "X")                 # local z becomes +Y
    pin = H.lathe([(hd / 2 - 0.25, -seat - P.PIN_HEAD_T), (hd / 2, -seat - P.PIN_HEAD_T + 0.25), (hd / 2, -seat), (d / 2, -seat), (d / 2, g0),
                   (d / 2 - 0.5, g0), (d / 2 - 0.5, g1), (d / 2, g1), (d / 2, r - 0.35), (d / 2 - 0.3, r - 0.15)], 40)
    pin.data.transform(turn)
    H.finish(pin, name + "_Pin", "Hand", parent, (0, 0, 0), ["Steel"], name)
    clip = H.cut(prim(P.ring(hd, d - 0.9, g0 + 0.02, g1 - 0.02)), H.box((-1.7, 1.7), (0, 9), (g0 - 1, g1 + 1)))
    clip.data.transform(turn)
    H.finish(clip, name + "_Clip", "Hand", parent, (0, 0, 0), ["Bearing_Steel"], name)


def segment(name, parent, loc, length, r0, r1, eye, side, pad=None):
    slot = eye + 0.7
    tx = tendon_x(eye)
    if pad:
        end = None
        prof = [(r0, r0), (r1, -(length - r1))] + [(r1 * math.cos(math.pi / 2 * i / 12) if i < 12 else 0.0,
                                                    -(length - r1) - r1 * math.sin(math.pi / 2 * i / 12)) for i in range(1, 13)]
    else:
        end = length - (r1 + P.JOINT_GAP)
        prof = [(r0, r0), (r1, -(end - 0.7)), (r1 - 0.7, -end)]
    body = H.lathe(prof, 64)
    rk = r0 + 0.02
    arc = [(rk * math.cos(math.pi * i / 32), rk * math.sin(math.pi * i / 32)) for i in range(33)]
    body = H.boolean(body, "INTERSECT", H.prism_y(arc + [(-rk - 3, -3), (-rk - 3, -length - 5), (rk + 3, -length - 5), (rk + 3, -3)], 40))
    body = H.cut(body, H.box((-30, 30), (-P.SLOT_W / 2, P.SLOT_W / 2), (-slot, 30)))
    stop = -(slot + 2.2) if pad else -length + 1
    for s in (-1, 1):                                            # tendon grooves, front and back
        x = sorted((s * (tx - 0.75), s * 30))
        body = H.cut(body, H.box(x, (-0.9, 0.9), (stop, 30)))
    if not pad:
        body = H.join(body, H.tongue(eye, -length, -(end - 1.5)))
        body = H.cut(body, H.cyl_y(P.FINGER_BRG[0] + 0.05, 40, -length))
    body = H.cut(body, H.cyl_y(P.HAND_HOLE_D, 40))
    seat = r0 - P.PIN_RECESS
    for s in (-1, 1):                                            # recesses for pin head and clip
        c = H.cyl_y(P.PIN_HEAD_D + 0.8, 10)
        c.data.transform(Matrix.Translation((0, s * (seat + 5), 0)))
        body = H.cut(body, c)
    if pad:
        back, a, b, c, proud = pad
        sc = length - back
        rs = r0 + (r1 - r0) * min(1, sc / (length - r1))
        centre = (side * (rs + proud - c), 0, -sc)
        body = H.cut(body, H.ellipsoid(centre, (c + 0.05, b + 0.05, a + 0.05)))
    ob = H.finish(body, name, "Hand", parent, loc, ["Hand_LightGrey", "Joint_Dark"], name,
                  (lambda c: int(c.z < -end - 0.05)) if not pad else None)
    hinge_pin(name, ob, r0)
    if not pad:
        joint_bearings(name + "_Bearings", ob, (0, 0, -length), name)
    else:
        H.finish(H.ellipsoid(centre, (c, b, a)), name.replace("_3", "_Pad"), "Hand", ob, (0, 0, 0), ["Rubber"], name)
    return ob


def digit(name, parent, loc, dia, lengths, eye, side, pad):
    total, s, r = sum(lengths), 0.0, dia / 2
    for i, length in enumerate(lengths):
        ra = r - P.FINGER_TAPER * s / total
        s += length
        parent = segment(f"{name}_{i + 1}", parent, loc, length, ra, r - P.FINGER_TAPER * s / total, eye, side, pad if i == 2 else None)
        loc = (0, 0, -length)


def stage_palm():
    zp = P.PALM_Z[1]
    w, t = P.PALM_W / 2, P.PALM_T / 2
    low = P.PALM_BODY_BOTTOM - zp
    sect = [(0, t - 1, w - 7), (-35, t, w - 3), (low + 11, t, w), (low + 3, t, w), (low + 0.8, t - 1, w - 1), (low, t - 2.6, w - 2.6)]
    palm = H.stack([H.rrect(hx, hy, 9.5, z) for z, hx, hy in sect])
    bx, by, bz = P.THUMB_BASE
    z0, z1 = bz + 14.5 - zp, bz + 28 - zp
    palm = H.join(palm, H.capsule((bx, by), (-1, -28), 11, z0, z1, 1))
    palm = H.cut(palm, H.cyl(10.5, z0 - 5, z1 + 5, (bx, by)))
    zk = P.PALM_Z[0] - zp
    for n, (y, d, seg, eye) in P.FINGERS.items():
        lug = H.tongue(eye, zk, low + 3)
        lug.data.transform(Matrix.Translation((0, y, 0)))
        bore = H.cyl_y(P.FINGER_BRG[0] + 0.05, 14, zk)
        bore.data.transform(Matrix.Translation((0, y, 0)))
        palm = H.cut(H.join(palm, lug), bore)
        for s in (-1, 1):                                        # tendon channels up to the wrist
            palm = H.cut(palm, rod_between(2.0, (s * tendon_x(eye), y, low - 1), (s * P.SPOOL_R, P.SERVO_Y[n], 1)))
    # thumb cords leave through the side of the palm
    for s in (-1, 1):
        palm = H.cut(palm, rod_between(2.0, (s * P.SPOOL_R, P.SERVO_Y["Thumb"], 1), (bx + s, by, bz - zp + 37)),
                     rod_between(2.0, (s * P.SPOOL_R, P.SERVO_Y["Thumb_turn"], 1), (bx + s * 7, by + 1, bz - zp + 30.6)))
    for y in (-26, 26):
        palm = H.cut(palm, H.cyl(3.4, -16, 1, (0, y)))
    ob = H.finish(palm, "Palm", "Hand", H.OBJ["Wrist"], (*P.PALM_OFFSET, zp - P.FRAME_Z["J3_Quill"]), ["Hand_LightGrey", "Joint_Dark"], "quill",
                  lambda c: int(c.z < low - 0.05))
    for n, (y, d, seg, eye) in P.FINGERS.items():
        joint_bearings(f"{n}_0_Bearings", ob, (0, y, zk), "quill")


def stage_thumb():
    x, y, z = P.THUMB_BASE
    b = H.join(H.tongue(P.THUMB_EYE_R, 0, 12),
               H.lathe([(9.5, 11), (9.5, 14), (5, 14), (5, 28.4), (8, 28.4), (8, 29.2), (6.6, 30), (6.6, 31.2), (8, 32), (8, 32.8)]))   # pulley on top
    b = H.cut(b, H.cyl_y(P.FINGER_BRG[0] + 0.05, 40), H.cyl(3.2, 6.5, 40, seg=24))
    base = H.finish(b, "Thumb_Base", "Hand", H.OBJ["Palm"], (x, y, z - P.PALM_Z[1]), ["Joint_Dark"], "Thumb_Base")
    joint_bearings("Thumb_0_Bearings", base, (0, 0, 0), "Thumb_Base")
    digit("Thumb", base, (0, 0, 0), P.THUMB_D, P.THUMB_LEN, P.THUMB_EYE_R, -1, P.THUMB_PAD)


# ------------------------------------------------- armature that carries tendons and skin
def digits():
    d = {n: (v[1], v[2], v[3], 1) for n, v in P.FINGERS.items()}
    d["Thumb"] = (P.THUMB_D, P.THUMB_LEN, P.THUMB_EYE_R, -1)
    return d


BONES = ["Palm", "Thumb_Base"] + [f"{n}_{i}" for n in ("Index", "Middle", "Ring", "Little", "Thumb") for i in (1, 2, 3)]


def stage_armature(sc):
    """One bone per moving part, copying that part. Rest pose = the current pose."""
    arm = bpy.data.armatures.new("Soft_Rig")
    ob = bpy.data.objects.new("Soft_Rig", arm)
    H.COLL["Rig"].objects.link(ob)
    ob.show_in_front = False
    H.OBJ["Soft_Rig"] = ob
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    for n in BONES:
        b = arm.edit_bones.new(n)
        b.length = 0.012
        b.matrix = H.OBJ[n].matrix_world.normalized()
        b.length = 0.012
    bpy.ops.object.mode_set(mode="OBJECT")
    for n in BONES:
        c = ob.pose.bones[n].constraints.new("COPY_TRANSFORMS")
        c.target = H.OBJ[n]
    ob.hide_render = True
    ob.hide_set(True)
    STATE["rest"] = {n: H.OBJ[n].matrix_world.copy() for n in BONES}
    bpy.context.view_layer.update()


def skinned(ob, name, coll, mats, weights):
    """weights: vertices x bones"""
    ob.name = ob.data.name = name
    for c in list(ob.users_collection):
        c.objects.unlink(ob)
    H.COLL[coll].objects.link(ob)
    for m in mats:
        ob.data.materials.append(H.MAT[m])
    for j, b in enumerate(BONES):
        idx = np.nonzero(weights[:, j] > 0.004)[0]
        g = ob.vertex_groups.new(name=b)
        for i in idx:
            g.add([int(i)], float(weights[i, j]), "REPLACE")
    ob.parent = H.OBJ["Soft_Rig"]
    m = ob.modifiers.new("Soft_Rig", "ARMATURE")
    m.object = H.OBJ["Soft_Rig"]
    m.use_deform_preserve_volume = True
    H.OBJ[name] = ob
    return ob


def tendon_paths():
    """Each run: list of (bone, point in that part's own frame, mm). s = +1 front (bends), -1 back (opens)."""
    out = {}
    zp, low = P.PALM_Z[1], P.PALM_BODY_BOTTOM - P.PALM_Z[1]
    spool = 253.6 - zp
    for n, (dia, lengths, eye, side) in digits().items():
        tx = tendon_x(eye)
        for s, tag in ((1, "Flexor"), (-1, "Extensor")):
            x = s * tx
            if n == "Thumb":
                f = -s * 1.0                                      # both cords pass up the hollow turn shaft
                pts = [("Palm", (s * P.SPOOL_R, P.SERVO_Y["Thumb"], spool)), ("Palm", (s * P.SPOOL_R, P.SERVO_Y["Thumb"], -0.5)),
                       ("Palm", (P.THUMB_BASE[0] + s * 1.0, P.THUMB_BASE[1], P.THUMB_BASE[2] - zp + 37)),
                       ("Thumb_Base", (f, 0, 31)), ("Thumb_Base", (f, 0, 13)), ("Thumb_Base", (0, -s * tx, 5))]
                # the hinge frame is turned: in Thumb_1 the inner (bending) side is local -X
                pts[-1] = ("Thumb_Base", (0.0, 0.0, 0.0))
                pts.pop()
                pts.append(("Thumb_Base", (-s * 3.2, 0, 9.5)))
                xs = -s * tx
            else:
                y = P.FINGERS[n][0]
                pts = [("Palm", (s * P.SPOOL_R, P.SERVO_Y[n], spool)), ("Palm", (s * P.SPOOL_R, P.SERVO_Y[n], 0)),
                       ("Palm", (x, y, low - 1)), ("Palm", (x, y, P.PALM_Z[0] - zp + (5 if s > 0 else 0)))]
                xs = x
            for i, L in enumerate(lengths):
                if i == 2:
                    pts += [(f"{n}_3", (xs, 0, 0 if s < 0 else -5)), (f"{n}_3", (xs, 0, -(eye + 2.4)))]
                else:
                    pts += [(f"{n}_{i + 1}", (xs, 0, 0 if s < 0 else -5)), (f"{n}_{i + 1}", (xs, 0, -L if s < 0 else -(L - 5)))]
            out[f"{n}_{tag}"] = pts
    for s, tag in ((1, "Turn_A"), (-1, "Turn_B")):                 # cable loop that turns the thumb
        yb = P.THUMB_BASE[1]
        top = P.THUMB_BASE[2] - zp + 30.6
        out[f"Thumb_{tag}"] = [("Palm", (s * P.SPOOL_R, P.SERVO_Y["Thumb_turn"], spool)), ("Palm", (s * P.SPOOL_R, P.SERVO_Y["Thumb_turn"], -0.5)),
                               ("Palm", (P.THUMB_BASE[0] + s * 7.0, yb + 1, top))]
    return out


def stage_tendons():
    seg = 10
    for name, pts in tendon_paths().items():
        world, bones = [], []
        for b, p in pts:
            world.append(STATE["rest"][b] @ (Vector(p) * MM) / MM)
            bones.append(BONES.index(b))
        r = P.TENDON_D / 2
        rings, w = [], []
        ref = Vector((0, 1, 0.001))
        for i, c in enumerate(world):
            a = world[max(0, i - 1)]
            d = (world[min(len(world) - 1, i + 1)] - a)
            d = d.normalized() if d.length > 1e-6 else Vector((0, 0, -1))
            u = ref - d * ref.dot(d)
            u = u.normalized() if u.length > 1e-3 else d.orthogonal().normalized()
            v = d.cross(u)
            rings.append([c + r * (u * math.cos(2 * math.pi * k / seg) + v * math.sin(2 * math.pi * k / seg)) for k in range(seg)])
            w += [bones[i]] * seg
        if not name.startswith("Thumb_Turn"):                      # crimp bead at the fingertip end
            pass
        ob = H.stack(rings)
        ob.data.transform(Matrix.Scale(MM, 4))
        weights = np.zeros((len(w), len(BONES)))
        weights[np.arange(len(w)), w] = 1
        skinned(ob, "Tendon_" + name, "Hand", ["Tendon_White" if ("Extensor" in name or name.endswith("B")) else "Tendon_Red"], weights)
        for q in ob.data.polygons:
            q.use_smooth = True


# ----------------------------------------------------------------------- the skin
def smin(a, b, k):
    h = np.clip(0.5 + 0.5 * (b - a) / k, 0, 1)
    return b + (a - b) * h - k * h * (1 - h)


def cone(p, a, b, ra, rb):
    """Distance to a tapered capsule."""
    a, b = np.asarray(a, np.float32), np.asarray(b, np.float32)
    ab = b - a
    t = np.clip(((p - a) @ ab) / float(ab @ ab), 0, 1)
    return np.linalg.norm(p - a - t[..., None] * ab, axis=-1) - (ra + (rb - ra) * t)


def digit_chain(n, inv):
    """Centre line of a digit in palm coordinates: [(point, radius)], joints, segment frames."""
    dia, L, eye, side = digits()[n]
    k = {"Index": 1.0, "Middle": 1.02, "Ring": 0.98, "Little": 0.915, "Thumb": 1.15}[n]
    rad = [[(0.0, 10.5), (0.45, 9.9)], [(0.0, 9.95), (0.5, 9.3)], [(0.0, 9.45), (None, 9.2)]]
    pts, frames = [], []
    for i in range(3):
        m = inv @ STATE["rest"][f"{n}_{i + 1}"]
        m = Matrix.Translation(m.translation / MM) @ m.to_3x3().to_4x4()
        frames.append(m)
        for f, r in rad[i]:
            r *= k
            s = (L[2] + 0.9 - r) if f is None else f * L[i]
            pts.append((np.array(m @ Vector((0, 0, -s))), r))
    m, s, k = frames[2], digits()[n][3], digits()[n][0] / 18
    off, back = (2.9, 7.0) if n != "Thumb" else (3.2, 10.0)
    PULP[n] = (np.array(m @ Vector((s * off, 0, -(L[2] - back + 1.5)))), np.array(m @ Vector((s * off, 0, -(L[2] - back - 2)))), 7.0 * k,
               [(np.array(frames[i] @ Vector((-s * (1.9 if i == 1 else 1.5), 0, 3.5))), np.array(frames[i] @ Vector((-s * (1.9 if i == 1 else 1.5), 0, -3.0))),
                 (9.7 if i == 1 else 9.0) * k * (1.02 if n != "Thumb" else 1.0)) for i in (1, 2)])
    return pts, frames


PULP = {}


def digit_sdf(p, pts, pulp=None):
    d = None
    for (a, ra), (b, rb) in zip(pts, pts[1:]):
        c = cone(p, a, b, ra, rb)
        d = c if d is None else smin(d, c, 2.0)
    if pulp is not None:                                             # soft pad of the fingertip
        d = smin(d, cone(p, pulp[0], pulp[1], pulp[2], pulp[2]), 3.0)
        for a, b, rad in pulp[3]:                                    # the bulge on the back of each knuckle
            d = smin(d, cone(p, a, b, rad, rad), 2.5)
    return d


def local(p, m):
    r = np.array(m.to_3x3(), np.float32)
    return (p - np.array(m.translation, np.float32)) @ r


def bump(x, w):
    return np.exp(-(x / w) ** 2)


def hand_sdf(p, inv):
    x, y, z = p[..., 0], p[..., 1], p[..., 2]
    t = np.clip(-z / 66, 0, 1)                                      # palm: tapered rounded slab
    hy, hx, r = 34.8 + 7.2 * t + 1.2, 13.6 + 0.4 * t + 1.2, 11.0
    qx, qy = np.abs(x) - hx + r, np.abs(y) - hy + r
    d = np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0) - r
    ql = np.maximum(-z - 76.5, z - 6)
    d = np.where(ql > -6, np.hypot(np.maximum(d + 6, 0), np.maximum(ql + 6, 0)) + np.minimum(np.maximum(d, ql) + 6, 0) - 6, d)
    bx, by, bz = P.THUMB_BASE[0], P.THUMB_BASE[1], P.THUMB_BASE[2] - P.PALM_Z[1]
    thenar = smin(cone(p, (3, -27, -4), (bx + 2, by + 4, bz + 30), 13, 13.2), cone(p, (bx + 1, by, bz + 30), (bx, by, bz), 13.4, 12.6), 6)
    thenar = smin(thenar, cone(p, (8, -24, -22), (5, -44, -60), 12.5, 12.5), 10)     # thumb muscle
    thenar = smin(thenar, cone(p, (1, -28, 1), (bx + 1, by + 3, bz + 30), 12.6, 12.6), 8)
    thenar = smin(thenar, cone(p, (-2, -36, -22), (-3, -48, -56), 14, 12.5), 9)      # fills the web behind the thumb
    d = smin(d, thenar, 13)
    d = smin(d, cone(p, (6, 27, -12), (5, 31.5, -60), 12, 12.5), 10)                 # little finger side
    d = smin(d, cone(p, (7, -27, -73), (7, 29, -71), 10.5, 10.5), 8)                 # pad below the fingers
    for n, (yk, *_r) in P.FINGERS.items():
        d = smin(d, cone(p, (-12.6, yk * 0.5, -6), (-9, yk, -80), 2.4, 3.2), 5)      # back of hand tendons
        d = smin(d, smin(cone(p, (-2.2, yk, -52), (-2.6, yk, -84), 12.6, 12.4), cone(p, (-2.6, yk, -84), (-0.8, yk, -97), 12.4, 10.2), 3), 7)        # hand bone and knuckle
    out = None
    for n in digits():
        pts, frames = digit_chain(n, inv)
        f = digit_sdf(p, pts, PULP[n])
        side, L = digits()[n][3], digits()[n][1]
        near = f < 4
        if near.any():
            q = p[near]
            c = np.zeros(len(q), np.float32)
            for i in (0, 1, 2):
                l = local(q, frames[i])
                front = 1 / (1 + np.exp(-l[:, 0] * side / 2.0))
                s = -l[:, 2]
                if i:
                    c += front * (0.95 * bump(s - 0.8, 0.95) + (0.6 * bump(s + 2.6, 0.8) if i == 1 else 0))   # palm side creases
                    for off, a in ((-3.0, 0.32), (-0.6, 0.45), (1.9, 0.36), (4.0, 0.2)):                         # knuckle wrinkles
                        c += (1 - front) * a * bump(s - off - 0.05 * l[:, 1] ** 2 * np.sign(off + 0.1) * 0.25, 0.6)
                elif n != "Thumb":
                    c += front * 0.8 * bump(s - 13.5, 0.95)
            l = local(q, frames[2])
            k = digits()[n][0] / 18
            s = -l[:, 2] - (L[2] - NAIL_BACK * k)                    # groove around the nail
            wn = 5.9 * k
            e = (np.abs(l[:, 1]) / wn) ** 3 + (np.abs(s) / (5.9 * k)) ** 3
            c += (l[:, 0] * side < 0) * 0.55 * bump(e - 1.05, 0.28)
            f[near] += c
        g = smin(d, f, 6.5 if n != "Thumb" else 7.0)
        out = g if out is None else np.minimum(out, g)
    # palm lines, drawn as shallow furrows on the front of the palm
    lines = [([(-37, -61), (-20, -57), (0, -61), (18, -68), (30, -70)], 0.95), ([(-39, -56), (-18, -47), (6, -46), (28, -36)], 0.8),
             ([(-38, -55), (-22, -44), (-13, -28), (-11, -8)], 1.0), ([(4, -40), (8, -20), (10, -10)], 0.4), ([(-30, -3), (0, -4.5), (30, -3)], 0.8)]
    face = 1 / (1 + np.exp(-(x - 5) / 1.2))
    near = (np.abs(out) < 4) & (x > 0)
    q, add = p[near][:, 1:], 0
    for poly, amp in lines:
        dist = np.full(len(q), 99.0, np.float32)
        for a, b in zip(poly, poly[1:]):
            a, b = np.array(a, np.float32), np.array(b, np.float32)
            t = np.clip((q - a) @ (b - a) / float((b - a) @ (b - a)), 0, 1)
            dist = np.minimum(dist, np.linalg.norm(q - a - t[:, None] * (b - a), axis=1))
        add = add + amp * bump(dist, 1.05)
    out[near] += add * face[near]
    return np.maximum(out, z - 0.2)                                  # flat end under the wrist plate


def volume_mesh(fn, lo, hi, h):
    import openvdb
    ax = [np.arange(a, b, h, dtype=np.float32) for a, b in zip(lo, hi)]
    vals = np.empty([len(a) for a in ax], np.float32)
    for i in range(0, len(ax[0]), 24):                               # slabs keep memory low
        g = np.stack(np.meshgrid(ax[0][i:i + 24], ax[1], ax[2], indexing="ij"), -1)
        vals[i:i + 24] = fn(g)
    grid = openvdb.FloatGrid(4.0)
    grid.copyFromArray(np.clip(vals, -4, 4))
    v, q = grid.convertToQuads(isovalue=0.0)
    return v * h + np.array(lo), q[:, ::-1]


def relax(v, q, n=4):
    """A little smoothing that keeps volume (Taubin)."""
    e = np.concatenate([q[:, [0, 1]], q[:, [1, 2]], q[:, [2, 3]], q[:, [3, 0]]])
    e = np.unique(np.sort(e, 1), axis=0)
    cnt = np.bincount(e.ravel(), minlength=len(v)).astype(float)

    def step(a, f):
        s = np.stack([np.bincount(e[:, 0], a[e[:, 1], k], len(v)) + np.bincount(e[:, 1], a[e[:, 0], k], len(v)) for k in range(a.shape[1])], 1)
        return a + f * (s / cnt[:, None] - a)
    for _ in range(n):
        v = step(step(v, 0.5), -0.52)
    return v, step


def sstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def mesh_object(name, v, q):
    me = bpy.data.meshes.new(name)
    me.vertices.add(len(v))
    me.vertices.foreach_set("co", v.astype(np.float32).ravel())
    me.loops.add(q.size)
    me.loops.foreach_set("vertex_index", q.astype(np.int32).ravel())
    me.polygons.add(len(q))
    me.polygons.foreach_set("loop_start", np.arange(0, q.size, 4, dtype=np.int32))
    me.update(calc_edges=True)
    me.validate()
    bm = bmesh.new()
    bm.from_mesh(me)
    if bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    me.polygons.foreach_set("use_smooth", np.ones(len(me.polygons), bool))
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def stage_skin():
    palm = STATE["rest"]["Palm"]
    inv = palm.inverted()
    chains = {n: digit_chain(n, inv) for n in digits()}
    allp = np.array([p for c, _ in chains.values() for p, _ in c])
    lo = np.minimum(allp.min(0), (-14, -60, -80)) - 15
    hi = np.maximum(allp.max(0), (18, 42, 0)) + 15
    hi[2] = 3
    v, q = volume_mesh(lambda g: hand_sdf(g, inv), lo, hi, SKIN_VOXEL)
    v, step = relax(v, q, 2)
    # how much each vertex follows each bone
    W = np.zeros((len(v), len(BONES)))
    ds = {n: digit_sdf(v.astype(np.float32), c, PULP[n]) for n, (c, _) in chains.items()}
    names = list(ds)
    own = np.argmin(np.stack([ds[n] for n in names]), 0)
    for k, n in enumerate(names):
        m = own == k
        fr, L = chains[n][1], digits()[n][1]
        s = [-local(v[m], f)[:, 2] for f in fr]
        spread = (-9, 9) if n != "Thumb" else (-13, 11)
        a1 = sstep(*spread, s[0])
        far = np.clip((ds[n][m] - 3) / 6, 0, 1)                      # skin far from the finger stays with the palm
        a1 = a1 * (1 - far)
        a2, a3 = sstep(-4.5, 4.5, s[1]) * a1, sstep(-4, 4, s[2])
        a3 = a3 * a2
        idx = [BONES.index(b) for b in ("Palm", f"{n}_1", f"{n}_2", f"{n}_3")]
        W[np.ix_(m, idx)] = np.stack([1 - a1, a1 - a2, a2 - a3, a3], 1)
    for _ in range(6):
        W = step(W, 0.5)
    W = np.clip(W, 0, 1)
    W[W < 0.01] = 0
    W /= W.sum(1, keepdims=True)
    world = np.array(Matrix.Scale(1, 4) @ palm)
    vw = (v * MM) @ world[:3, :3].T + world[:3, 3]
    ob = mesh_object("Human_Skin", vw, q)
    # colour: redder at fingertips, knuckles and palm; paler in between
    red = np.zeros(len(v))
    for n, (_, fr) in chains.items():
        side, L = digits()[n][3], digits()[n][1]
        near = np.exp(-np.maximum(ds[n], 0) / 2)
        for i, f in enumerate(fr):
            l = local(v, f)
            red += near * (0.32 if i else 0.2) * bump(-l[:, 2], 6) * np.where(l[:, 0] * side < 0, 1, 0.6)
        l = local(v, fr[2])
        red += near * 0.5 * sstep(L[2] - 15, L[2] - 1, -l[:, 2])
    red += 0.35 * sstep(4, 14, v[:, 0]) * (own >= 0)
    at = ob.data.color_attributes.new("Blush", "FLOAT_COLOR", "POINT")
    c = np.clip(red, 0, 1)
    at.data.foreach_set("color", np.stack([c, c, c, np.ones_like(c)], 1).astype(np.float32).ravel())
    skinned(ob, "Human_Skin", "Hand", ["Skin"], W)
    # nails: thin curved plates, one per digit, fixed to the last segment
    for n, (c, fr) in chains.items():
        dia, L, eye, side = digits()[n]
        tip = [(np.array(fr[2].inverted() @ Vector(p)), r) for p, r in c[-3:]]
        k = dia / 18
        wn = 5.6 * k

        def nail(g):
            s = -g[..., 2] - (L[2] - NAIL_BACK * k)
            shell = np.abs(digit_sdf(g, tip) + 0.08 - 0.5 * sstep(2, 6, s)) - 0.4
            e = (np.abs(g[..., 1]) / wn) ** 3 + (np.abs(s) / ((5.6 + 0.6 * (s > 0)) * k)) ** 3
            return np.maximum(np.maximum(shell, (e - 1) * 1.6), g[..., 0] * side + 1.0)
        z0 = -L[2]
        nv, nq = volume_mesh(nail, (-15, -9, z0 - 4), (15, 9, z0 + 15), 0.3)
        nv, _ = relax(nv, nq, 3)
        o = mesh_object(f"{n}_Nail", nv * MM, nq)
        o.data.materials.append(H.MAT["Nail"])
        H.place(o, "Hand", H.OBJ[f"{n}_3"], (0, 0, 0))
        H.OBJ[f"{n}_Nail"] = o


def node(tree, kind, **inputs):
    n = tree.nodes.new(kind)
    for k, v in inputs.items():
        n.inputs[k].default_value = v
    return n


def drive_value(sock, prop):
    d = sock.driver_add("default_value").driver
    v = d.variables.new()
    v.name, v.type = "v", "SINGLE_PROP"
    v.targets[0].id = H.OBJ["SCARA_CTRL"]
    v.targets[0].data_path = f'["{prop}"]'
    d.expression = "min(max(v,0),1)"


def stage_look():
    ctrl = H.OBJ["SCARA_CTRL"]
    for k, tip in (("skin", "1 = human skin, 0.3 = see-through, 0 = bare mechanism"), ("cover", "1 = closed covers, 0.15 = see the motors")):
        ctrl[k] = 1.0
        ctrl.id_properties_ui(k).update(min=0.0, max=1.0, soft_min=0.0, soft_max=1.0, default=1.0, description=tip)
    ctrl.update_tag()
    bpy.context.view_layer.update()                                   # register the new sliders before linking to them
    m = H.MAT["Skin"]
    t = m.node_tree
    b = next(n for n in t.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Subsurface Weight"].default_value = 0.22
    b.inputs["Subsurface Radius"].default_value = (1.0, 0.35, 0.2)
    b.inputs["Subsurface Scale"].default_value = 0.004
    b.inputs["Specular IOR Level"].default_value = 0.4
    at = t.nodes.new("ShaderNodeVertexColor")
    at.layer_name = "Blush"
    mix = t.nodes.new("ShaderNodeMix")
    mix.data_type = "RGBA"
    ci = [s for s in mix.inputs if s.type == "RGBA"]
    ci[0].default_value, ci[1].default_value = (0.61, 0.355, 0.245, 1), (0.66, 0.235, 0.165, 1)
    t.links.new(at.outputs["Color"], next(s for s in mix.inputs if s.type == "VALUE"))
    tc = t.nodes.new("ShaderNodeTexCoord")
    mott = node(t, "ShaderNodeTexNoise", Scale=90.0, Detail=4.0)
    pores = node(t, "ShaderNodeTexVoronoi", Scale=1100.0)
    bright = t.nodes.new("ShaderNodeMix")
    bright.data_type, bright.blend_type = "RGBA", "SOFT_LIGHT"
    next(s for s in bright.inputs if s.type == "VALUE").default_value = 0.35
    bi = [s for s in bright.inputs if s.type == "RGBA"]
    out = lambda n: next(s for s in n.outputs if s.type == "RGBA")
    bp = node(t, "ShaderNodeBump", Strength=0.16, Distance=0.0002)
    t.links.new(tc.outputs["Object"], mott.inputs["Vector"])
    t.links.new(tc.outputs["Object"], pores.inputs["Vector"])
    t.links.new(out(mix), bi[0])
    t.links.new(mott.outputs[0], bi[1])
    t.links.new(out(bright), b.inputs["Base Color"])
    t.links.new(pores.outputs["Distance"], bp.inputs["Height"])
    t.links.new(bp.outputs["Normal"], b.inputs["Normal"])
    for name, prop in (("Skin", "skin"), ("Nail", "skin"), ("Cover_DarkGrey", "cover"), ("Cover_Clear", "cover")):
        mt = H.MAT[name]
        bs = next(n for n in mt.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        drive_value(bs.inputs["Alpha"], prop)
        mt.surface_render_method = "DITHERED"
    H.MAT["Nail"].node_tree.nodes["Principled BSDF"].inputs["Coat Weight"].default_value = 0.35
    for n in ["Human_Skin"] + [f"{d}_Nail" for d in digits()]:       # fully off at 0
        for path in ("hide_viewport", "hide_render"):
            d = H.OBJ[n].driver_add(path).driver
            v = d.variables.new()
            v.name, v.type = "v", "SINGLE_PROP"
            v.targets[0].id = ctrl
            v.targets[0].data_path = '["skin"]'
            d.expression = "v<0.02"
    refresh_drivers()


def refresh_drivers():
    """Blender marks a driver invalid if it ran before its slider was registered; setting it again clears that."""
    holders = [o for o in bpy.context.scene.objects] + [H.MAT[n].node_tree for n in ("Skin", "Nail", "Cover_DarkGrey", "Cover_Clear")]
    curves = [f for h in holders if h.animation_data for f in h.animation_data.drivers]
    for _ in range(2):
        H.OBJ["SCARA_CTRL"].update_tag()
        for f in curves:
            f.driver.expression = f.driver.expression
        bpy.context.view_layer.update()
    return [f.data_path for f in curves if not f.driver.is_valid]


def show(skin=1.0, cover=1.0, **k):
    c = H.OBJ["SCARA_CTRL"]
    c["skin"], c["cover"] = float(skin), float(cover)
    H.pose(**k)


# ---------------------------------------------------------------------- build
def stages(sc):
    return [("base, motor and bearings", lambda: stage_arm(("base",))), ("link 1", lambda: stage_arm(("link1",))),
            ("link 2, elbow and Z drive", lambda: stage_arm(("link2",))), ("quill, wrist and servos", lambda: stage_arm(("quill",))),
            ("palm", stage_palm), ("fingers", lambda: [digit(n, H.OBJ["Palm"], (0, y, P.PALM_Z[0] - P.PALM_Z[1]), d, L, e, 1, P.PAD)
                                                       for n, (y, d, L, e) in P.FINGERS.items()]),
            ("thumb", stage_thumb), ("rig", H.stage_rig), ("tendons", lambda: (H.pose(grip=0.5), stage_armature(sc), stage_tendons())),
            ("skin", stage_skin), ("look", stage_look), ("studio", lambda: H.stage_studio(sc))]


def setup():
    H.OBJ.clear(), H.GROUP.clear(), H.COLL.clear(), H.MAT.clear(), _bolts.clear()
    sc = H.setup()
    sc.name = "SCARA_Human"
    return sc


# fast collision test: whole-mesh transforms with numpy, trees only where boxes meet
_local = {}


def fast_collisions(names):
    names = list(names)
    co, bx, trees = {}, {}, {}
    for n in names:
        me = H.OBJ[n].data
        if n not in _local or _local[n][0] != len(me.vertices):
            a = np.empty(len(me.vertices) * 3, np.float32)
            me.vertices.foreach_get("co", a)
            _local[n] = (len(me.vertices), a.reshape(-1, 3), [tuple(p.vertices) for p in me.polygons])
        m = np.array(H.OBJ[n].matrix_world)
        co[n] = (_local[n][1] @ m[:3, :3].T + m[:3, 3]) / MM
        bx[n] = (co[n].min(0), co[n].max(0))

    def tree(n):
        if n not in trees:
            trees[n] = BVHTree.FromPolygons(co[n].tolist(), _local[n][2])
        return trees[n]
    out = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if H.GROUP[a] == H.GROUP[b] or {a, b} in H.CONTACTS:
                continue
            if (bx[a][0] > bx[b][1]).any() or (bx[b][0] > bx[a][1]).any():
                continue
            if tree(a).overlap(tree(b)):
                out.append((a, b))
    return out


H.collisions = fast_collisions


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    sc = setup()
    for name, fn in stages(sc):
        fn()
        print("built", name, flush=True)
    if "--checks-only" in argv:
        H.run_checks()
        return
    import human_deliver
    human_deliver.run(sys.modules[__name__], sc, argv)


if __name__ == "__main__":
    main()
