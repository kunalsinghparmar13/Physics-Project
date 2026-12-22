"""Build the SCARA arm with a mechanical human-shaped hand in Blender.

  Blender -b --factory-startup --python cad/build_scara_hand.py -- [options]
    --until STAGE   stop after: base links quill palm finger fingers thumb rig
    --preview FILE  render one quick picture of what has been built
    --grip G        grip value for the preview
    --no-render     skip the final pictures and the video
    --no-video      skip only the video

Every dimension is in the constants block below, in mm and degrees.
build_step_hand.py and drawing_hand.py read the same block, so nothing is typed twice.
"""
# === CONSTANTS START ===
# ---- arm ----
L1, L2 = 300.0, 200.0                    # shoulder-elbow, elbow-tool axis (critical)
ARM_PIN_D, ARM_HOLE_D = 16.0, 16.5
BASE_SIZE, BASE_T, BASE_CORNER_R = 200.0, 15.0, 12.0
BOLT_D, BOLT_INSET = 9.0, 20.0
COLUMN_D, COLUMN_TOP = 90.0, 290.0
FLANGE_D, FLANGE_T = 104.0, 6.0
SHOULDER_SPACER_D, SHOULDER_SPACER_Z = 60.0, (290.0, 295.0)
LINK1_W, LINK1_Z = 70.0, (295.0, 325.0)
ELBOW_SPACER_D, ELBOW_SPACER_Z = 50.0, (325.0, 330.0)
LINK2_W, LINK2_Z = 56.0, (330.0, 355.0)
SHOULDER_PIN_Z, ELBOW_PIN_Z = (270.0, 327.0), (295.0, 357.0)
SHAFT_D, SHAFT_Z = 16.0, (250.0, 420.0)
COLLAR_OD, COLLAR_ID, COLLAR_Z = 34.0, 16.5, (355.0, 375.0)
Z_TRAVEL = (-40.0, 0.0)
THETA1_LIM, THETA2_LIM = (-90.0, 180.0), (-150.0, 150.0)
# ---- hand: a right hand, fingers down, palm facing +X, thumb on the -Y side ----
WRIST_Z = (230.0, 250.0)
PALM_W, PALM_T, PALM_Z = 84.0, 28.0, (145.0, 230.0)   # lower limit = knuckle axis
PALM_BODY_BOTTOM = 155.0                 # solid palm stops here; hinge lugs continue
FINGER_PITCH = 21.0
FINGER_TAPER = 1.5                       # radius lost from knuckle to tip
HAND_PIN_D, HAND_HOLE_D = 5.0, 5.3
JOINT_GAP = 0.8                          # clearance around a knuckle
TONGUE_W, SLOT_W = 7.0, 7.8              # hinge tongue and the slot it turns in
#          y on palm, base diameter, segment lengths, hinge eye radius
FINGERS = {
    "Index":  (-1.5 * FINGER_PITCH, 18.0, (36.0, 23.0, 19.0), 5.5),
    "Middle": (-0.5 * FINGER_PITCH, 18.0, (40.0, 25.0, 20.0), 5.5),
    "Ring":   (0.5 * FINGER_PITCH, 18.0, (37.0, 24.0, 19.0), 5.5),
    "Little": (1.5 * FINGER_PITCH, 16.0, (29.0, 18.0, 17.0), 5.2),
}
THUMB_D, THUMB_LEN, THUMB_EYE_R = 20.0, (40.0, 30.0, 25.0), 6.0
THUMB_BASE = (-6.95, -59.0, 171.45)       # first hinge: x, y from palm centre, world Z
#      centre from tip, half length, half width, half depth, how far it stands proud
PAD = (7.0, 5.2, 5.4, 3.0, 1.2)
THUMB_PAD = (10.0, 8.0, 6.5, 3.5, 1.3)
PALM_OFFSET = (-57.09, 29.99)            # palm centre from tool axis (puts pinch on axis)
PINCH_Z = 117.25                         # height of the pinch point, hand raised
# ---- joint angles, degrees of bend toward the palm: (open, pinch) ----
# Thumb "turn" is the base rotation: -90 = out to the side, 0 = straight forward.
POSES = {
    "Index":  ((10, 35.0), (10, 38.0), (5, 17.0)),
    "Middle": ((10, 44.0), (10, 46.0), (5, 25.0)),
    "Ring":   ((10, 52.0), (10, 54.0), (5, 32.0)),
    "Little": ((10, 60.0), (10, 62.0), (5, 40.0)),
    "Thumb":  ((50, 25.0), (10, 10.0), (5, 5.0)),
    "Thumb_turn": (-90, 24.13),
}
HAND_RADIUS_MAX = 110.0
# === CONSTANTS END ===

import json
import math
import os
import struct
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
MM = 0.001
COLORS = {  # name: (rgb, metallic, roughness)
    "Base_DarkGrey": ((0.045, 0.05, 0.058), 0.2, 0.45),
    "Link1_Blue": ((0.02, 0.13, 0.50), 0.1, 0.35),
    "Link2_Orange": ((0.85, 0.20, 0.015), 0.1, 0.35),
    "Steel": ((0.62, 0.64, 0.67), 1.0, 0.25),
    "Hand_LightGrey": ((0.60, 0.62, 0.65), 0.1, 0.40),
    "Joint_Dark": ((0.03, 0.032, 0.036), 0.3, 0.45),
    "Rubber": ((0.012, 0.012, 0.013), 0.0, 0.85),
    "Studio_Backdrop": ((0.62, 0.64, 0.67), 0.0, 0.9),
}
OBJ = {}          # name -> object
GROUP = {}        # mesh name -> rigid body it moves with
COLL, MAT = {}, {}  # looked up here, so same-named items already in the file are left alone


# ------------------------------------------------------------------ mesh tools
# Solids are made in mm as temporary objects, combined, then scaled to metres.
def solid(verts, faces):
    me = bpy.data.meshes.new("tmp")
    me.from_pydata([tuple(v) for v in verts], [], faces)
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new("tmp", me)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def stack(rings):
    """Closed solid through a list of rings with equal point counts."""
    n = len(rings[0])
    verts = [p for r in rings for p in r]
    faces = [tuple(range(n)), tuple(range((len(rings) - 1) * n, len(rings) * n))]
    for k in range(len(rings) - 1):
        a, b = k * n, (k + 1) * n
        faces += [(a + i, a + (i + 1) % n, b + (i + 1) % n, b + i) for i in range(n)]
    return solid(verts, faces)


def lathe(profile, seg=64, at=(0, 0)):
    """Turn (radius, z) points about a vertical axis. Radius 0 ends make a pole."""
    verts, rows, faces = [], [], []
    for r, z in profile:
        if r < 1e-6:
            rows.append([len(verts)])
            verts.append((at[0], at[1], z))
        else:
            rows.append(list(range(len(verts), len(verts) + seg)))
            verts += [(at[0] + r * math.cos(2 * math.pi * i / seg),
                       at[1] + r * math.sin(2 * math.pi * i / seg), z) for i in range(seg)]
    for a, b in zip(rows, rows[1:]):
        for i in range(seg):
            j = (i + 1) % seg
            f = [a[i % len(a)], a[j % len(a)], b[j % len(b)], b[i % len(b)]]
            faces.append(tuple(dict.fromkeys(f)))
    for row in (rows[0], rows[-1]):
        if len(row) > 1:
            faces.append(tuple(row))
    return solid(verts, faces)


def cyl(d, z0, z1, at=(0, 0), ch=0.0, seg=64):
    r = d / 2
    if ch:
        return lathe([(r - ch, z0), (r, z0 + ch), (r, z1 - ch), (r - ch, z1)], seg, at)
    return lathe([(r, z0), (r, z1)], seg, at)


def cyl_y(d, length, z=0.0, ch=0.0, seg=48):
    ob = cyl(d, -length / 2, length / 2, ch=ch, seg=seg)
    ob.data.transform(Matrix.Translation((0, 0, z)) @ Matrix.Rotation(math.pi / 2, 4, "X"))
    return ob


def box(x, y, z):
    v = [(a, b, c) for a in x for b in y for c in z]
    return solid(v, [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)])


def rrect(hx, hy, r, z, n=10):
    pts = []
    for cx, cy, a0 in ((hx - r, hy - r, 0), (r - hx, hy - r, 90), (r - hx, r - hy, 180), (hx - r, r - hy, 270)):
        pts += [(cx + r * math.cos(math.radians(a0 + 90 * i / n)),
                 cy + r * math.sin(math.radians(a0 + 90 * i / n)), z) for i in range(n + 1)]
    return pts


def capsule(p, q, r, z0, z1, ch=0.0, n=32):
    """Flat bar with fully rounded ends between points p and q."""
    a = math.atan2(q[1] - p[1], q[0] - p[0])

    def ring(rad, z):
        out = []
        for c, start in ((q, a - math.pi / 2), (p, a + math.pi / 2)):
            out += [(c[0] + rad * math.cos(start + math.pi * i / n),
                     c[1] + rad * math.sin(start + math.pi * i / n), z) for i in range(n + 1)]
        return out
    if ch:
        return stack([ring(r - ch, z0), ring(r, z0 + ch), ring(r, z1 - ch), ring(r - ch, z1)])
    return stack([ring(r, z0), ring(r, z1)])


def ellipsoid(c, s, seg=40, rows=20):
    ob = lathe([(math.sin(math.pi * i / rows) if 0 < i < rows else 0.0, -math.cos(math.pi * i / rows))
                for i in range(rows + 1)], seg)
    ob.data.transform(Matrix.Translation(c) @ Matrix.Diagonal((*s, 1)))
    return ob


def prism_y(outline, width):
    """Extrude an (x, z) outline along Y, centred on y = 0."""
    return stack([[(x, y, z) for x, z in outline] for y in (-width / 2, width / 2)])


def boolean(a, op, *others):
    for b in others:
        m = a.modifiers.new("b", "BOOLEAN")
        m.operation, m.solver, m.object = op, "EXACT", b
        me = bpy.data.meshes.new_from_object(a.evaluated_get(bpy.context.evaluated_depsgraph_get()))
        a.modifiers.clear()
        old, a.data = a.data, me
        bpy.data.meshes.remove(old)
        bpy.data.meshes.remove(b.data)
    return a


def cut(a, *b):
    return boolean(a, "DIFFERENCE", *b)


def join(a, *b):
    return boolean(a, "UNION", *b)


def finish(ob, name, coll, parent, loc, mats, group, pick=None):
    """Clean, scale to metres, name, colour and parent one part."""
    me = ob.data
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-3)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-3)
    gaps = [e for e in bm.edges if e.is_boundary]            # sliver faces a boolean dropped
    if gaps:
        bmesh.ops.holes_fill(bm, edges=gaps, sides=6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    for f in bm.faces:
        f.smooth = True
        f.material_index = pick(f.calc_center_median()) if pick else 0
    bmesh.ops.scale(bm, vec=(MM,) * 3, verts=bm.verts)
    me.materials.clear()
    bm.to_mesh(me)
    bm.free()
    for m in mats:
        me.materials.append(MAT[m])
    me.set_sharp_from_angle(angle=math.radians(32))
    wn = ob.modifiers.new("Clean_Shading", "WEIGHTED_NORMAL")   # shading only, shape unchanged
    wn.keep_sharp = True
    ob.name = me.name = name
    place(ob, coll, parent, loc)
    OBJ[name], GROUP[name] = ob, group
    return ob


def place(ob, coll, parent, loc):
    for c in list(ob.users_collection):
        c.objects.unlink(ob)
    COLL[coll].objects.link(ob)
    ob.parent = parent
    ob.location = Vector(loc) * MM


def empty(name, parent, loc, size=30.0, kind="ARROWS"):
    ob = bpy.data.objects.new(name, None)
    ob.empty_display_type, ob.empty_display_size = kind, size * MM
    place(ob, "Rig", parent, loc)
    OBJ[name] = ob
    return ob


# ---------------------------------------------------------------------- stages
def setup():
    sc = bpy.data.scenes.new("SCARA_Hand")       # new scene: nothing is deleted
    bpy.context.window.scene = sc
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.scale_length = 1.0
    sc.unit_settings.length_unit = "MILLIMETERS"
    for c in ("Base", "Link1", "Link2", "Hand", "Rig", "Studio"):
        COLL[c] = bpy.data.collections.new(c)
        sc.collection.children.link(COLL[c])
    for name, (rgb, metal, rough) in COLORS.items():
        m = MAT[name] = bpy.data.materials.new(name)
        m.use_nodes = True
        m.diffuse_color = (*rgb, 1)
        b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Base Color"].default_value = (*rgb, 1)
        b.inputs["Metallic"].default_value = metal
        b.inputs["Roughness"].default_value = rough
    return sc


def stage_base():
    h, c = BASE_SIZE / 2, 1.0
    plate = stack([rrect(h - c, h - c, BASE_CORNER_R - c, 0), rrect(h, h, BASE_CORNER_R, c),
                   rrect(h, h, BASE_CORNER_R, BASE_T - c), rrect(h - c, h - c, BASE_CORNER_R - c, BASE_T)])
    b = h - BOLT_INSET
    plate = cut(plate, *[cyl(BOLT_D, -5, BASE_T + 5, (x, y)) for x in (-b, b) for y in (-b, b)])
    base = finish(plate, "Base", "Base", None, (0, 0, 0), ["Base_DarkGrey"], "base")
    r, f = COLUMN_D / 2, FLANGE_D / 2
    col = lathe([(f, BASE_T), (f, BASE_T + FLANGE_T - 1), (f - 1, BASE_T + FLANGE_T),
                 (r + 2, BASE_T + FLANGE_T), (r, BASE_T + FLANGE_T + 2), (r, COLUMN_TOP - 1.5), (r - 1.5, COLUMN_TOP)], 128)
    col = cut(col, cyl(ARM_HOLE_D, SHOULDER_PIN_Z[0], COLUMN_TOP + 5))
    finish(col, "Column", "Base", base, (0, 0, 0), ["Base_DarkGrey"], "base")
    z = SHOULDER_SPACER_Z
    finish(cut(cyl(SHOULDER_SPACER_D, *z, seg=96), cyl(ARM_HOLE_D, z[0] - 5, z[1] + 5)),
           "Shoulder_Spacer", "Base", base, (0, 0, 0), ["Steel"], "base")
    finish(cyl(ARM_PIN_D, *SHOULDER_PIN_Z, ch=0.8), "Shoulder_Pin", "Base", base, (0, 0, 0), ["Steel"], "base")


def stage_links():
    z1, z2 = LINK1_Z[0], LINK2_Z[0]
    j1 = empty("J1_Shoulder", OBJ["Base"], (0, 0, z1), 60)
    t = LINK1_Z[1] - z1
    bar = cut(capsule((0, 0), (L1, 0), LINK1_W / 2, 0, t, 1.5),
              cyl(ARM_HOLE_D, -5, t + 5), cyl(ARM_HOLE_D, -5, t + 5, (L1, 0)))
    l1 = finish(bar, "Link_1", "Link1", j1, (0, 0, 0), ["Link1_Blue"], "link1")
    a, b = (v - z1 for v in ELBOW_SPACER_Z)
    finish(cut(cyl(ELBOW_SPACER_D, a, b, seg=96), cyl(ARM_HOLE_D, a - 5, b + 5)),
           "Elbow_Spacer", "Link1", l1, (L1, 0, 0), ["Steel"], "link1")
    a, b = (v - z1 for v in ELBOW_PIN_Z)
    finish(cyl(ARM_PIN_D, a, b, ch=0.8), "Elbow_Pin", "Link1", l1, (L1, 0, 0), ["Steel"], "link1")
    j2 = empty("J2_Elbow", l1, (L1, 0, z2 - z1), 60)
    t = LINK2_Z[1] - z2
    bar = cut(capsule((0, 0), (L2, 0), LINK2_W / 2, 0, t, 1.5),
              cyl(ARM_HOLE_D, -5, t + 5), cyl(ARM_HOLE_D, -5, t + 5, (L2, 0)))
    finish(bar, "Link_2", "Link2", j2, (0, 0, 0), ["Link2_Orange"], "link2")


def stage_quill():
    l2, z2 = OBJ["Link_2"], LINK2_Z[0]
    a, b = (v - z2 for v in COLLAR_Z)
    finish(cut(cyl(COLLAR_OD, a, b, ch=1), cyl(COLLAR_ID, a - 5, b + 5)),
           "Guide_Collar", "Link2", l2, (L2, 0, 0), ["Steel"], "link2")
    j3 = empty("J3_Quill", l2, (L2, 0, 0), 40)
    finish(cyl(SHAFT_D, *(v - z2 for v in SHAFT_Z), ch=0.8), "Quill_Shaft", "Link2", j3, (0, 0, 0), ["Steel"], "quill")
    px, py = PALM_OFFSET
    h = WRIST_Z[1] - WRIST_Z[0]
    w = join(capsule((0, 0), (px, py), 16, 7, h, 1.2),
             stack([[(x + px, y + py, z) for x, y, z in rrect(11, 30, 9, zz)] for zz in (0, 9)]))
    finish(w, "Wrist", "Hand", j3, (0, 0, WRIST_Z[0] - z2), ["Joint_Dark"], "quill")
    empty("TCP", j3, (0, 0, PINCH_Z - z2), 15, "SPHERE")


def tongue(eye_r, z_eye, z_root, width=TONGUE_W):
    """Hinge tongue: rounded eye at z_eye, straight strip to z_root."""
    s = 1 if z_root > z_eye else -1
    arc = [(eye_r * math.cos(math.pi * i / 24), z_eye - s * eye_r * math.sin(math.pi * i / 24)) for i in range(25)]
    return prism_y([(eye_r, z_root)] + arc + [(-eye_r, z_root)], width)


def stage_palm():
    zp = PALM_Z[1]
    w, t = PALM_W / 2, PALM_T / 2
    low = PALM_BODY_BOTTOM - zp
    sect = [(0, t - 2.5, w - 9), (-2.5, t - 1, w - 7), (-35, t, w - 3), (low + 11, t, w),
            (low + 3, t, w), (low + 0.8, t - 1, w - 1), (low, t - 2.6, w - 2.6)]
    palm = stack([rrect(hx, hy, 9.5, z) for z, hx, hy in sect])
    palm = join(palm, ellipsoid((5, -19, -45), (14, 18, 29)))          # raised thumb pad
    bx, by, bz = THUMB_BASE
    z0, z1 = bz + 14.5 - zp, bz + 28 - zp                                # thumb bearing boss
    palm = join(palm, capsule((bx, by), (-1, -28), 11, z0, z1, 1))
    palm = cut(palm, cyl(10.5, z0 - 5, z1 + 5, (bx, by)))
    zk = PALM_Z[0] - zp
    for y, d, seg, eye in FINGERS.values():
        lug = tongue(eye, zk, low + 3)
        lug.data.transform(Matrix.Translation((0, y, 0)))
        hole = cyl_y(HAND_HOLE_D, 14, zk)
        hole.data.transform(Matrix.Translation((0, y, 0)))
        palm = cut(join(palm, lug), hole)
    finish(palm, "Palm", "Hand", OBJ["Wrist"], (*PALM_OFFSET, 0), ["Hand_LightGrey", "Joint_Dark"], "quill",
           lambda c: int(c.z < low - 0.05))


def segment(name, parent, loc, length, r0, r1, eye, side, pad=None):
    """One finger segment. Origin = its hinge axis (local Y); it points along -Z.
    side = +1 when it bends toward local +X, -1 toward -X. The last one has a pad."""
    slot = eye + 0.7
    if pad:                                            # rounded tip
        prof = [(r0, r0), (r1, -(length - r1))]
        prof += [(r1 * math.cos(math.pi / 2 * i / 12) if i < 12 else 0.0,
                  -(length - r1) - r1 * math.sin(math.pi / 2 * i / 12)) for i in range(1, 13)]
        end = None
    else:                                              # stops clear of the next knuckle
        end = length - (r1 + JOINT_GAP)
        prof = [(r0, r0), (r1, -(end - 0.7)), (r1 - 0.7, -end)]
    body = lathe(prof, 64)
    rk = r0 + 0.02                                     # round the knuckle in side view
    arc = [(rk * math.cos(math.pi * i / 32), rk * math.sin(math.pi * i / 32)) for i in range(33)]
    body = boolean(body, "INTERSECT", prism_y(arc + [(-rk - 3, -3), (-rk - 3, -length - 5), (rk + 3, -length - 5), (rk + 3, -3)], 40))
    body = cut(body, box((-30, 30), (-SLOT_W / 2, SLOT_W / 2), (-slot, 30)))
    if not pad:
        body = join(body, tongue(eye, -length, -(end - 1.5)))
        body = cut(body, cyl_y(HAND_HOLE_D, 40, -length))
    body = cut(body, cyl_y(HAND_HOLE_D, 40))
    if pad:
        back, a, b, c, proud = pad
        s = length - back
        rs = r0 + (r1 - r0) * min(1, s / (length - r1))
        centre = (side * (rs + proud - c), 0, -s)
        body = cut(body, ellipsoid(centre, (c + 0.05, b + 0.05, a + 0.05)))
    ob = finish(body, name, "Hand", parent, loc, ["Hand_LightGrey", "Joint_Dark"], name,
                (lambda c: int(c.z < -end - 0.05)) if not pad else None)
    finish(cyl_y(HAND_PIN_D, 2 * r0 + 0.8, ch=0.4), name + "_Pin", "Hand", ob, (0, 0, 0), ["Steel"], name)
    if pad:
        finish(ellipsoid(centre, (c, b, a)), name.replace("_3", "_Pad"), "Hand", ob, (0, 0, 0), ["Rubber"], name)
    return ob


def digit(name, parent, loc, dia, lengths, eye, side, pad):
    total, s, r = sum(lengths), 0.0, dia / 2
    for i, length in enumerate(lengths):
        ra = r - FINGER_TAPER * s / total
        s += length
        parent = segment(f"{name}_{i + 1}", parent, loc, length, ra, r - FINGER_TAPER * s / total, eye, side,
                         pad if i == len(lengths) - 1 else None)
        loc = (0, 0, -length)


def stage_finger(names=("Index",)):
    for n in names:
        y, d, lengths, eye = FINGERS[n]
        digit(n, OBJ["Palm"], (0, y, PALM_Z[0] - PALM_Z[1]), d, lengths, eye, 1, PAD)


def stage_thumb():
    x, y, z = THUMB_BASE
    b = join(tongue(THUMB_EYE_R, 0, 12), lathe([(9.5, 11), (9.5, 14), (5, 14), (5, 28.4), (8, 28.4), (8, 30.5), (7, 31.5)]))
    b = cut(b, cyl_y(HAND_HOLE_D, 40))
    base = finish(b, "Thumb_Base", "Hand", OBJ["Palm"], (x, y, z - PALM_Z[1]), ["Joint_Dark"], "Thumb_Base")
    digit("Thumb", base, (0, 0, 0), THUMB_D, THUMB_LEN, THUMB_EYE_R, -1, THUMB_PAD)


# ------------------------------------------------------------------------- rig
def drive(ob, path, index, expr, prop):
    d = ob.driver_add(path, index).driver
    d.type = "SCRIPTED"
    v = d.variables.new()
    v.name, v.type = "v", "SINGLE_PROP"
    v.targets[0].id = OBJ["SCARA_CTRL"]
    v.targets[0].data_path = f'["{prop}"]'
    d.expression = expr              # simple expression: works with auto-run scripts off


def joint_table():
    """joint object -> (open, pinch, axis index, sign, offset) in degrees."""
    out = {f"{f}_{i + 1}": (*POSES[f][i], 1, -1, 0) for f in FINGERS for i in range(3)}
    out["Thumb_Base"] = (*POSES["Thumb_turn"], 2, 1, 0)
    for i in range(3):               # Thumb_1 at 0 bend points straight out from its base
        out[f"Thumb_{i + 1}"] = (*POSES["Thumb"][i], 1, 1, -90 if i == 0 else 0)
    return out


def stage_rig():
    ctrl = empty("SCARA_CTRL", None, (-160, 0, 60), 40, "CUBE")
    for k, (lo, hi, val, tip) in {
        "theta1_deg": (*THETA1_LIM, 0.0, "Shoulder angle, degrees"),
        "theta2_deg": (*THETA2_LIM, 0.0, "Elbow angle, degrees"),
        "z_mm": (*Z_TRAVEL, 0.0, "Quill height, mm (0 = raised)"),
        "grip": (0.0, 1.0, 0.0, "0 = open hand, 1 = pinch")}.items():
        ctrl[k] = val
        ctrl.id_properties_ui(k).update(min=lo, max=hi, soft_min=lo, soft_max=hi, default=val, description=tip)
    lim = "min(max(v,{}),{})"
    drive(OBJ["J1_Shoulder"], "rotation_euler", 2, f"radians({lim.format(*THETA1_LIM)})", "theta1_deg")
    drive(OBJ["J2_Elbow"], "rotation_euler", 2, f"radians({lim.format(*THETA2_LIM)})", "theta2_deg")
    drive(OBJ["J3_Quill"], "location", 2, f"{lim.format(*Z_TRAVEL)}*0.001", "z_mm")
    for n, (o, p, axis, sign, off) in joint_table().items():
        # smoothstep blend between the two poses: starts and stops gently
        drive(OBJ[n], "rotation_euler", axis,
              f"radians({off + sign * o}+({sign * (p - o)})*smoothstep(0,1,v))", "grip")


def pose(t1=0.0, t2=0.0, z=0.0, grip=0.0):
    c = OBJ["SCARA_CTRL"]
    c["theta1_deg"], c["theta2_deg"], c["z_mm"], c["grip"] = float(t1), float(t2), float(z), float(grip)
    c.update_tag()
    bpy.context.view_layer.update()


# --------------------------------------------------------------------- measure
def pos(name):
    return OBJ[name].matrix_world.translation / MM


def world_verts(name):
    ob = OBJ[name]
    return [ob.matrix_world @ v.co / MM for v in ob.data.vertices]


def tree(name):
    me = OBJ[name].data
    return BVHTree.FromPolygons(world_verts(name), [tuple(p.vertices) for p in me.polygons], epsilon=0.0)


def gap(a, b):
    """Smallest distance between two parts, and the midpoint there."""
    ta, tb, best = tree(a), tree(b), (1e9, None)
    for src, dst in ((a, tb), (b, ta)):
        for v in world_verts(src):
            hit = dst.find_nearest(v)
            if hit[3] < best[0]:
                best = (hit[3], (v + hit[0]) / 2)
    return best


# Faces designed to touch: thrust faces of the two arm joints
CONTACTS = [{"Shoulder_Spacer", "Link_1"}, {"Elbow_Spacer", "Link_2"}]


def collisions(names):
    """Pairs of parts from different rigid bodies whose surfaces cross."""
    trees = {n: tree(n) for n in names}
    boxes = {}
    for n in names:
        vs = world_verts(n)
        boxes[n] = [(min(v[i] for v in vs), max(v[i] for v in vs)) for i in range(3)]
    out = []
    names = list(names)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if GROUP[a] == GROUP[b] or {a, b} in CONTACTS:
                continue
            if any(boxes[a][k][0] > boxes[b][k][1] or boxes[b][k][0] > boxes[a][k][1] for k in range(3)):
                continue
            if trees[a].overlap(trees[b]):
                out.append((a, b))
    return out


def run_checks():
    rows, notes = [], {}

    def row(no, what, want, got, ok):
        rows.append((no, what, want, got, "PASS" if ok else "FAIL"))

    def near(no, what, want, got, tol, unit="mm"):
        row(no, what, f"{want:.2f} ± {tol:g} {unit}", f"{got:.4f}", abs(got - want) <= tol)

    hand = [n for n, o in OBJ.items() if n in GROUP and o.users_collection[0] == COLL["Hand"]]
    flat = lambda v: math.hypot(v.x, v.y)
    pose()
    near(1, "Shoulder to elbow", L1, flat(pos("J2_Elbow") - pos("J1_Shoulder")), 0.01)
    near(1, "Elbow to tool axis", L2, flat(pos("J3_Quill") - pos("J2_Elbow")), 0.01)
    for t2, want in ((0, 500.0), (90, 360.5551), (150, 161.4836)):
        pose(t2=t2)
        near(2, f"Shoulder to TCP, theta2 = {t2}", want, flat(pos("TCP")), 0.01)
    rows.append((3, "Fully folded, theta2 = 180", "100.00 mm", f"{abs(L1 - L2):.4f}", "THEORETICAL"))
    pose(30, 60)
    near(4, "TCP x, theta1 = 30, theta2 = 60", 259.8076, pos("TCP").x, 0.01)
    near(4, "TCP y, theta1 = 30, theta2 = 60", 350.0, pos("TCP").y, 0.01)
    pose()
    table = {n: v[2] for n, v in FINGERS.items()} | {"Thumb": THUMB_LEN}
    for f, lengths in table.items():
        got = [(pos(f"{f}_{i + 1}") - pos(f"{f}_{i}")).length for i in (1, 2)]
        got.append(max(-v.co.z for v in OBJ[f"{f}_3"].data.vertices) / MM)
        row(5, f"{f} segment lengths", " / ".join(f"{x:.0f}" for x in lengths),
            " / ".join(f"{x:.3f}" for x in got), all(abs(a - b) < 0.01 for a, b in zip(lengths, got)))
    pose(grip=1)
    d, mid = gap("Index_Pad", "Thumb_Pad")
    hit = [p for p in collisions(["Index_3", "Index_Pad", "Thumb_3", "Thumb_Pad"])]
    row(6, "Pinch gap, thumb pad to index pad", "0 to 1 mm, no overlap", f"{d:.3f}", 0 <= d <= 1 and not hit)
    tcp = pos("TCP")
    row(6, "Pinch point from tool axis (X, Y)", "within 1 mm", f"{flat(mid - tcp):.3f}", flat(mid - tcp) <= 1)
    row(6, "Pinch point height from TCP", "within 1 mm", f"{mid.z - tcp.z:+.3f}", abs(mid.z - tcp.z) <= 1)
    notes["pinch_point_from_palm"] = [round(x, 3) for x in (mid - Vector((tcp.x + PALM_OFFSET[0], tcp.y + PALM_OFFSET[1], 0)))]
    far = (0, "", 0)
    for i in range(21):
        pose(grip=i / 20)
        c = pos("TCP")
        far = max(far, max((flat(v - c), n, i / 20) for n in hand for v in world_verts(n)))
    row(6, f"Hand reach from tool axis ({far[1]}, grip {far[2]:.2f})", f"up to {HAND_RADIUS_MAX:.0f} mm", f"{far[0]:.2f}", far[0] <= HAND_RADIUS_MAX)
    worst = max(abs(a) for f in ("Index", "Middle", "Ring", "Little", "Thumb") for p in POSES[f] for a in p)
    least = min(a for f in ("Index", "Middle", "Ring", "Little", "Thumb") for p in POSES[f] for a in p)
    row(6, "Hinge bend range, all joints", "0 to 90 deg", f"{least:g} to {worst:g}", least >= 0 and worst <= 90)

    pose(z=Z_TRAVEL[0])                                  # straight fingers, drivers muted
    joints = [f"{f}_{i}" for f in FINGERS for i in (1, 2, 3)]
    for n in joints:
        OBJ[n].animation_data.drivers[0].mute = True
        OBJ[n].rotation_euler = (0, 0, 0)
    bpy.context.view_layer.update()
    low = {f: min(v.z for v in world_verts(f + "_3")) for f in FINGERS}
    near(7, f"Lowest straight fingertip ({min(low, key=low.get)}), z_mm = -40", 20.0, min(low.values()), 0.05)
    for n in joints:
        OBJ[n].animation_data.drivers[0].mute = False
    bpy.context.view_layer.update()

    bad = {}
    for i in range(11):
        pose(grip=i / 10)
        for p in collisions(hand):
            bad.setdefault(" / ".join(p), []).append(i / 10)
    row(8, "Finger, thumb, palm crossings, grip 0 to 1 in 10 steps", "0", str(len(bad)), not bad)
    notes["check8"] = bad
    bad = {}
    for t2 in (-150, -90, 0, 90, 150):
        for z in (0, -40):
            for g in (0, 1):
                pose(0, t2, z, g)
                for p in collisions(list(GROUP)):
                    bad.setdefault(" / ".join(p), []).append((t2, z, g))
    row(9, "Collisions over 20 arm and hand poses", "0", str(len(bad)), not bad)
    notes["check9"] = bad
    broken = []
    for n in GROUP:
        bm = bmesh.new()
        bm.from_mesh(OBJ[n].data)
        if any(not e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True) <= 0 or tuple(OBJ[n].scale) != (1, 1, 1):
            broken.append(n)
        bm.free()
    row("+", f"Closed, outward, unit-scale meshes ({len(GROUP)} parts)", "all", f"{len(GROUP) - len(broken)}", not broken)
    notes["broken"] = broken
    pose()
    w = [max(len(str(r[i])) for r in rows + [("#", "Check", "Expected", "Measured", "Result")]) for i in range(5)]
    print("\nCHECKS")
    for r in [("#", "Check", "Expected", "Measured", "Result")] + rows:
        print("  ".join(str(c).ljust(w[i]) for i, c in enumerate(r)))
    print("notes:", json.dumps(notes))
    return rows, notes


# ---------------------------------------------------------------------- studio
def look_at(ob, target):
    ob.rotation_euler = (Vector(target) * MM - ob.location).to_track_quat("-Z", "Y").to_euler()


def stage_studio(sc):
    y, w = 900.0, 4000.0                                  # floor curving up into a wall
    prof = [(-3000, -0.5), (y, -0.5)] + [(y + 500 * math.sin(a), 499.5 - 500 * math.cos(a)) for a in
                                         [math.pi / 2 * i / 16 for i in range(1, 17)]] + [(y + 500, 3000)]
    me = bpy.data.meshes.new("Backdrop")
    me.from_pydata([(x * MM, a * MM, z * MM) for a, z in prof for x in (-w, w)], [],
                   [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(prof) - 1)])
    for p in me.polygons:
        p.use_smooth = True
    me.materials.append(MAT["Studio_Backdrop"])
    bd = bpy.data.objects.new("Backdrop", me)
    COLL["Studio"].objects.link(bd)
    for n, loc, size, power in (("Key", (-500, -1100, 1300), 900, 26), ("Fill", (1300, -900, 700), 1100, 11),
                                ("Rim", (600, 800, 1200), 700, 18)):
        li = bpy.data.lights.new("Light_" + n, "AREA")
        li.size, li.energy = size * MM, power
        ob = bpy.data.objects.new("Light_" + n, li)
        COLL["Studio"].objects.link(ob)
        ob.location = Vector(loc) * MM
        look_at(ob, (250, 0, 180))
    wd = bpy.data.worlds.new("Studio_World")
    wd.use_nodes = True
    bg = next(n for n in wd.node_tree.nodes if n.type == "BACKGROUND")
    bg.inputs[0].default_value, bg.inputs[1].default_value = (0.8, 0.85, 0.9, 1), 0.45
    sc.world = wd
    sc.render.resolution_x, sc.render.resolution_y = 1920, 1080
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    cx = L1 + L2
    for n, loc, tgt, ortho, lens in (
            ("Front", (200, -1500, 225), (200, 0, 225), 900, 0),
            ("Top", (200, 0, 1500), (200, 0, 0), 860, 0),
            ("Iso", (1150, -1250, 900), (225, 0, 190), 0, 62),
            ("Hand", (cx + 330, -400, 235), (cx - 40, 0, 148), 0, 58),
            ("Video", (1150, -1350, 850), (170, 60, 190), 0, 46)):
        cam = bpy.data.cameras.new("Cam_" + n)
        cam.clip_end = 20
        if ortho:
            cam.type, cam.ortho_scale = "ORTHO", ortho * MM
        else:
            cam.lens = lens
        ob = bpy.data.objects.new("Cam_" + n, cam)
        COLL["Studio"].objects.link(ob)
        ob.location = Vector(loc) * MM
        look_at(ob, tgt)
        if n == "Top":
            ob.rotation_euler = (0, 0, 0)
        OBJ["Cam_" + n] = ob
    sc.camera = OBJ["Cam_Iso"]


def render(sc, cam, path, size=(1920, 1080)):
    sc.camera = OBJ[cam]
    sc.render.resolution_x, sc.render.resolution_y = size
    sc.render.image_settings.file_format = "PNG"
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)


# --------------------------------------------------------------------- outputs
def write_stl(ob, path):
    """Binary STL in mm, in the part's own coordinates."""
    me = ob.data
    me.calc_loop_triangles()
    with open(path, "wb") as f:
        f.write(b"SCARA hand part, units mm".ljust(80, b" ") + struct.pack("<I", len(me.loop_triangles)))
        for t in me.loop_triangles:
            f.write(struct.pack("<3f", *t.normal))
            for v in t.vertices:
                f.write(struct.pack("<3f", *(me.vertices[v].co / MM)))
            f.write(b"\0\0")


ANIMATION = [  # seconds: theta1, theta2, z, grip
    (0.0, 0, 0, 0, 0), (1.6, 40, 50, 0, 0), (2.5, 40, 50, -40, 0), (3.5, 40, 50, -40, 1),
    (4.4, 40, 50, 0, 1), (6.4, -30, 80, 0, 1), (7.3, -30, 80, 0, 0), (8.0, -30, 80, 0, 0)]


def stage_animation(sc):
    sc.render.fps, sc.frame_start, sc.frame_end = 30, 1, 240
    c = OBJ["SCARA_CTRL"]
    for t, *vals in ANIMATION:
        for k, v in zip(("theta1_deg", "theta2_deg", "z_mm", "grip"), vals):
            c[k] = float(v)
            c.keyframe_insert(f'["{k}"]', frame=max(1, round(t * 30)))
    c.animation_data.action.name = "Pick_Demo"
    sc.frame_set(1)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    opt = lambda k, d=None: argv[argv.index(k) + 1] if k in argv else d
    sc = setup()
    stages = [("base", stage_base), ("links", stage_links), ("quill", stage_quill), ("palm", stage_palm),
              ("finger", stage_finger), ("fingers", lambda: stage_finger(("Middle", "Ring", "Little"))),
              ("thumb", stage_thumb), ("rig", stage_rig)]
    until = opt("--until", "rig")
    for name, fn in stages:
        fn()
        print("built", name)
        if name == until:
            break
    stage_studio(sc)
    bpy.context.view_layer.update()
    if "--preview" in argv:
        if "SCARA_CTRL" in OBJ:
            pose(grip=float(opt("--grip", 0)))
        elif "Index_1" in OBJ:                            # bend test before the rig exists
            for i in range(3):
                OBJ[f"Index_{i + 1}"].rotation_euler.y = -math.radians(POSES["Index"][i][1]) * float(opt("--grip", 0))
        render(sc, opt("--cam", "Cam_Iso"), os.path.abspath(opt("--preview")), (1200, 675))
        if until != "rig":
            return
    if until != "rig":
        return
    rows, notes = run_checks()
    if "--preview" in argv or "--checks-only" in argv:
        return
    json.dump({"rows": rows, "notes": notes}, open(os.path.join(HERE, "hand_checks.json"), "w"), indent=1)
    deliver(sc, argv)


def export_glb(sc, path):
    """glTF cannot store drivers, so bake the joints to keyframes first. This runs last,
    after the .blend is saved, so the saved file keeps its live drivers."""
    joints = [OBJ[n] for n in ("J1_Shoulder", "J2_Elbow", "J3_Quill", *joint_table())]
    frames = range(sc.frame_start, sc.frame_end + 1)
    samples = {ob: [] for ob in joints}
    for f in frames:
        sc.frame_set(f)
        for ob in joints:
            samples[ob].append((ob.location.copy(), ob.rotation_euler.copy()))
    for ob, vals in samples.items():
        ob.animation_data_clear()
        what = "location" if ob is OBJ["J3_Quill"] else "rotation_euler"
        for f, (loc, rot) in zip(frames, vals):
            ob.location, ob.rotation_euler = loc, rot
            ob.keyframe_insert(what, frame=f)
    bpy.ops.object.select_all(action="DESELECT")
    for n, o in OBJ.items():
        if not n.startswith("Cam_"):
            o.select_set(True)
    bpy.ops.export_scene.gltf(filepath=path, use_selection=True, export_format="GLB", export_apply=True,
                              export_animations=True, export_animation_mode="ACTIVE_ACTIONS")


def deliver(sc, argv):
    rend, stl = os.path.join(HERE, "renders_hand"), os.path.join(HERE, "stl_hand")
    os.makedirs(rend, exist_ok=True)
    os.makedirs(stl, exist_ok=True)
    seen = set()
    for n in GROUP:                                       # identical hinge pins once per length
        name = n
        if n.endswith("_Pin") and n not in ("Shoulder_Pin", "Elbow_Pin"):
            name = f"Hinge_Pin_{OBJ[n].dimensions.y / MM:.1f}mm"
            if name in seen:
                continue
            seen.add(name)
        write_stl(OBJ[n], os.path.join(stl, name + ".stl"))
    if "--no-render" not in argv:
        for f, cam, p in (("front", "Cam_Front", {}), ("top", "Cam_Top", {}), ("isometric", "Cam_Iso", dict(t1=-20, t2=50)),
                          ("hand_open", "Cam_Hand", {}), ("hand_pinch", "Cam_Hand", dict(grip=1))):
            pose(**p)
            render(sc, cam, os.path.join(rend, f + ".png"))
    pose()
    stage_animation(sc)
    sc.camera = OBJ["Cam_Video"]
    sc.frame_set(1)
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.view_layer.objects.active = OBJ["SCARA_CTRL"]
    OBJ["SCARA_CTRL"].select_set(True)
    sc.render.filepath = "//renders_hand/"
    if bpy.app.background and not bpy.data.filepath:      # drop only Blender's own empty start scene
        for other in [x for x in bpy.data.scenes if x != sc]:
            for ob in list(other.objects):
                bpy.data.objects.remove(ob)
            bpy.data.scenes.remove(other)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces[0].shading.type = "MATERIAL"
                area.spaces[0].region_3d.view_perspective = "CAMERA"
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "scara_hand.blend"))
    if "--no-render" not in argv and "--no-video" not in argv:
        sc.eevee.taa_render_samples = 16
        s = sc.render.image_settings
        s.media_type = "VIDEO"
        s.file_format = "FFMPEG"
        sc.render.ffmpeg.format, sc.render.ffmpeg.codec = "MPEG4", "H264"
        sc.render.ffmpeg.constant_rate_factor = "HIGH"
        sc.render.resolution_x, sc.render.resolution_y = 1280, 720
        sc.render.filepath = os.path.join(rend, "scara_hand_demo.mp4")
        bpy.ops.render.render(animation=True)
    export_glb(sc, os.path.join(HERE, "scara_hand.glb"))


if __name__ == "__main__":
    main()
