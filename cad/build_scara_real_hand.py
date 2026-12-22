"""SCARA arm with a real-size human hand and its full mechanism, built in Blender.

  Blender -b --factory-startup --python cad/build_scara_real_hand.py -- [options]
      --until arm|forearm|hand|tendons|skin|rig     stop after a phase
      --save file.blend                             finished file with studio and demo
      --check size|static|motion                    measure the model
      --shot name:cam_x,y,z:target_x,y,z:lens:file  quick picture (mm; lens < 0 = ortho width)

Arm parts come from real_parts.py. A new scene is made; nothing in the file is deleted.
"""
import math
import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_scara_hand as H     # noqa: E402  mesh tools
import real_parts as P           # noqa: E402
import real_hand as R            # noqa: E402

MM = 0.001
COLORS = dict(H.COLORS, **{
    "Cover_DarkGrey": ((0.055, 0.06, 0.07), 0.2, 0.45), "Bearing_Steel": ((0.72, 0.74, 0.77), 1.0, 0.18), "Brass": ((0.72, 0.44, 0.13), 1.0, 0.3),
    "Alu": ((0.52, 0.54, 0.57), 0.9, 0.38), "Motor_Black": ((0.018, 0.018, 0.02), 0.4, 0.4), "Red": ((0.55, 0.02, 0.015), 0.1, 0.4),
    "Screw_Black": ((0.03, 0.03, 0.033), 0.9, 0.35), "Bone": ((0.74, 0.66, 0.50), 0.0, 0.5), "PCB": ((0.01, 0.16, 0.06), 0.1, 0.4),
    "Tendon_Red": ((0.60, 0.012, 0.01), 0.0, 0.5), "Tendon_Blue": ((0.015, 0.09, 0.62), 0.0, 0.5)})
COLLECTIONS = ("Base", "Link1", "Link2", "Quill", "Forearm", "Hand", "Tendons", "Skin", "Fasteners", "Rig", "Studio")
FRAME_COLL = {"Base": "Base", "J1_Shoulder": "Link1", "J2_Elbow": "Link2", "J3_Quill": "Quill"}
EXPLODE = {}           # object name -> vector in mm, parent axes
T = None               # parts table


def align(axis):
    return Vector((0, 0, 1)).rotation_difference(Vector(axis)).to_matrix().to_4x4()


# ---------------------------------------------------------- shapes from the table
def prim(p, seg=48, hole=False):
    k = p[0]
    if k == "rod":
        a, b = Vector(p[2]), Vector(p[3])
        n = max(16, min(96, int(12 + p[1] * 1.6)))
        ob = H.cyl(p[1] / math.cos(math.pi / n) if hole else p[1], 0, (b - a).length, seg=n)      # flats of a hole never cut inside its true size
        ob.data.transform(Matrix.Translation(a) @ align(b - a))
        return ob
    if k == "rev":
        prof, o, axis = p[1:]
        ob = closed_rev(prof, 96 if max(r for r, _ in prof) > 20 else seg)
        ob.data.transform(Matrix.Translation(o) @ align(axis))
        return ob
    if k == "box":
        x0, x1, y0, y1, z0, z1, r = p[1:]
        if not r:
            return H.box((x0, x1), (y0, y1), (z0, z1))
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        return H.stack([[(x + cx, y + cy, z) for x, y, z in H.rrect((x1 - x0) / 2, (y1 - y0) / 2, r, zz)] for zz in (z0, z1)])
    if k == "bar":
        return H.capsule(p[1], p[2], p[3] / 2, p[4], p[5], 1.0)
    if k == "sector":
        r0, r1, a0, a1, z0, z1, x, y = p[1:]
        n = max(6, int((a1 - a0) / 4))
        an = [math.radians(a0 + (a1 - a0) * i / n) for i in range(n + 1)]
        pts = [(x + r1 * math.cos(a), y + r1 * math.sin(a)) for a in an] + [(x + r0 * math.cos(a), y + r0 * math.sin(a)) for a in reversed(an)]
        return H.stack([[(*q, z) for q in pts] for z in (z0, z1)])
    if k == "xf":                          # shapes moved to o and turned about X
        m = Matrix.Translation(p[1]) @ Matrix.Rotation(math.radians(p[2]), 4, "X")
        ob = None
        parts = [prim(q, hole=hole) for q in p[3]]
        ob = merge(parts)
        ob.data.transform(m)
        return ob
    raise ValueError(k)


def closed_rev(prof, seg):
    """Revolve a closed (r, z) outline; points at r = 0 become poles."""
    if any(r < 1e-6 for r, _ in prof):
        i = next(i for i, (r, _) in enumerate(prof) if r < 1e-6 and prof[i - 1][0] < 1e-6)   # start at the axis
        prof = prof[i:] + prof[:i]
        return H.lathe(prof, seg)
    v, f, n = [], [], len(prof)
    for r, z in prof:
        v += [(r * math.cos(2 * math.pi * j / seg), r * math.sin(2 * math.pi * j / seg), z) for j in range(seg)]
    for i in range(n):
        a, b = i * seg, (i + 1) % n * seg
        f += [(a + j, a + (j + 1) % seg, b + (j + 1) % seg, b + j) for j in range(seg)]
    return H.solid(v, f)


def merge(obs):
    """Put several loose solids in one mesh without a boolean."""
    bm = bmesh.new()
    for o in obs:
        bm.from_mesh(o.data)
        bpy.data.meshes.remove(o.data)
    me = bpy.data.meshes.new("tmp")
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new("tmp", me)
    bpy.context.scene.collection.objects.link(ob)
    return ob


FALLBACKS = []


def boolean(a, op, b):
    """One boolean with the fast watertight solver; the exact solver is the fallback."""
    before = (len(a.data.vertices), len(a.data.polygons))
    for solver in ("MANIFOLD", "EXACT"):
        m = a.modifiers.new("b", "BOOLEAN")
        m.operation, m.solver, m.object = op, solver, b
        me = bpy.data.meshes.new_from_object(a.evaluated_get(bpy.context.evaluated_depsgraph_get()))
        a.modifiers.clear()
        if me.polygons and (len(me.vertices), len(me.polygons)) != before:
            break
        if solver == "MANIFOLD":
            bpy.data.meshes.remove(me)
    else:
        FALLBACKS.append((op, [round(v, 1) for v in b.bound_box[0]], [round(v, 1) for v in b.bound_box[6]]))
    old, a.data = a.data, me
    bpy.data.meshes.remove(old)
    bpy.data.meshes.remove(b.data)
    return a


def flat_prims(shapes):
    """Shapes one by one, with moved groups opened up."""
    for q in shapes:
        if q[0] == "xf":
            yield from (("xf", q[1], q[2], (w,)) for w in q[3])
        else:
            yield q


def make(add, cut=()):
    add = list(flat_prims(add))
    ob = prim(add[0])
    for q in add[1:]:
        ob = boolean(ob, "UNION", prim(q))
    for q in flat_prims(cut):
        ob = boolean(ob, "DIFFERENCE", prim(q, hole=True))
    return ob


def build_part(p):
    ob = make(p["add"], p["cut"])
    o = Vector(P.FRAMES[p["frame"]])
    ob.data.transform(Matrix.Translation(Vector(p.get("move", (0, 0, 0))) - o))
    H.finish(ob, p["name"], p.get("coll") or FRAME_COLL[p["frame"]], H.OBJ[p["frame"]], (0, 0, 0), [p["mat"]], p["frame"])
    EXPLODE[p["name"]] = Vector(p["ex"])
    return ob


SCREWS = {}


def screw_mesh(kind, d, length):
    """One mesh per size, shared by every screw of that size. Origin = seat, head up +Z."""
    key = (kind, d, round(length, 2))
    if key not in SCREWS:
        r = d / 2
        if kind == "grub":
            ob = make([P.cyl(d, -length, 0)], [P.cyl(d * 0.5, -d * 0.5, 1)])
        else:
            hd, hh = P.HEAD[kind](d)
            c = 0.12 * d
            top = [(hd / 2, 0), (hd / 2, hh - c), (hd / 2 - c, hh)] if kind == "cap" else [(hd / 2, 0), (hd / 2, hh * .25), (hd / 2 * .86, hh * .68), (hd / 2 * .55, hh)]
            body = [(0, -length), (r - c, -length), (r, -length + c), (r, 0)] + top + [(0, hh)]
            s = d * (0.46 if kind == "cap" else 0.34)
            hexa = H.stack([[(s * math.cos(math.pi / 3 * i), s * math.sin(math.pi / 3 * i), z) for i in range(6)] for z in (hh * .42, hh + 1)])
            ob = boolean(H.lathe(body, 32), "DIFFERENCE", hexa)
        name = f"Screw_{kind}_M{d:g}x{length:g}"
        H.finish(ob, name, "Fasteners", None, (0, 0, 0), ["Screw_Black"], "tmp")
        SCREWS[key] = ob.data
        for q in (H.OBJ, H.GROUP):
            q.pop(name)
        bpy.data.objects.remove(ob)
    return SCREWS[key]


def add_screw(s, parent=None, matrix=None):
    ob = bpy.data.objects.new(s["name"], screw_mesh(s["kind"], s["d"], s["len"]))
    H.COLL["Fasteners"].objects.link(ob)
    ob.modifiers.new("Clean_Shading", "WEIGHTED_NORMAL").keep_sharp = True
    ob.parent = parent or H.OBJ[s["frame"]]
    if matrix is None:
        matrix = Matrix.Translation(Vector(s["at"]) - Vector(P.FRAMES[s["frame"]])) @ align(s["out"])
    ob.matrix_local = Matrix.Diagonal((MM, MM, MM, 1)) @ matrix @ Matrix.Diagonal((1 / MM, 1 / MM, 1 / MM, 1))
    H.OBJ[s["name"]], H.GROUP[s["name"]] = ob, s["frame"]
    EXPLODE[s["name"]] = Vector(s["out"]) * s["ex"]
    return ob


# ------------------------------------------------------------------------ phases
def setup():
    sc = bpy.data.scenes.new("SCARA_Real_Hand")
    bpy.context.window.scene = sc
    u = sc.unit_settings
    u.system, u.scale_length, u.length_unit = "METRIC", 1.0, "MILLIMETERS"
    for d in (H.OBJ, H.GROUP, H.COLL, H.MAT, EXPLODE, SCREWS):
        d.clear()
    for c in COLLECTIONS:
        H.COLL[c] = bpy.data.collections.new(c)
        sc.collection.children.link(H.COLL[c])
    for name, (rgb, metal, rough) in COLORS.items():
        m = H.MAT[name] = bpy.data.materials.new(name)
        m.use_nodes = True
        m.diffuse_color = (*rgb, 1)
        b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Base Color"].default_value = (*rgb, 1)
        b.inputs["Metallic"].default_value, b.inputs["Roughness"].default_value = metal, rough
    F = P.FRAMES
    parent = None
    for name in ("Base", "J1_Shoulder", "J2_Elbow", "J3_Quill"):
        off = Vector(F[name]) - (Vector(F[parent]) if parent else Vector())
        H.empty(name, H.OBJ.get(parent), off, 40)
        parent = name
    return sc


def build(keep):
    """Build every part and screw of the table that belongs to this phase."""
    for p in T.parts.values():
        if p["name"] not in H.OBJ and keep(p.get("coll", "")):
            build_part(p)
    for s in T.screws:
        if s["name"] not in H.OBJ and s["frame"] in H.OBJ and (s["into"] in H.OBJ or s["into"] == "(table)"):
            add_screw(s)


def stage_arm():
    global T
    T = R.add_to(P.table())
    build(lambda c: not c)


def stage_forearm():
    for n, (parent, o, rot) in R.frames().items():
        if n.startswith("Spool"):
            H.empty(n, H.OBJ[parent], o, 8)
    build(lambda c: c == "Forearm")


def rot3(rot):
    x, y, z = (math.radians(v) for v in rot)
    return Matrix.Rotation(x, 4, "X") @ Matrix.Rotation(y, 4, "Y") @ Matrix.Rotation(z, 4, "Z")


def stage_hand():
    for n, (parent, o, rot) in R.frames().items():
        if not n.startswith("Spool"):
            H.empty(n, H.OBJ[parent], o, 6)
            H.OBJ[n].rotation_euler = rot3(rot).to_euler()
    build(lambda c: c == "Hand")
    pose(0)


def bend(j, g):
    """Joint angle in degrees about its own axis at grip g (0 to 1)."""
    e = g * g * (3 - 2 * g)
    if j == "Thumb_Base":
        a, b = R.POSES["Thumb_turn"]
        return a + (b - a) * e
    n, i = j.rsplit("_", 1)
    a, b = R.POSES[n][int(i) - 1]
    return a + (b - a) * e - (R.THUMB["zero"] if j == "Thumb_1" else 0)


JOINTS = [f"{n}_{i}" for n in R.DIGITS for i in (1, 2, 3)] + ["Thumb_Base"]


def pose(g=None, flat=None, **k):
    """Set the hand: directly while building, through the sliders once the rig exists."""
    if "SCARA_CTRL" in H.OBJ:
        c = H.OBJ["SCARA_CTRL"]
        c["grip"], c["straight"] = float(g or 0), 0.0 if flat is None else 1.0
        for q, v in k.items():
            c[q] = type(c[q])(v)
        c.update_tag()
        bpy.context.view_layer.update()
        return
    for j in JOINTS:
        a = bend(j, g) if flat is None or j.startswith("Thumb") else flat
        if flat is not None and j.startswith("Thumb"):
            a = bend(j, 0)
        H.OBJ[j].rotation_euler = (0, 0, math.radians(a)) if j == "Thumb_Base" else (0, -math.radians(a), 0)
    bpy.context.view_layer.update()


# ------------------------------------------------------------------ tendons (phase 7)
STEPS = 20
CORDS = {}             # cord name -> list of paths (one per grip step), world mm at the zero arm pose


def world(j):
    """Joint matrix in mm."""
    m = H.OBJ[j].matrix_world
    return Matrix.Translation(m.translation / MM) @ m.to_3x3().to_4x4()


def wrap(m, a, b, side, rad, n=9):
    """Points of a cord from a to b around the hinge at m (axis Y), on the +X or -X side.
    Straight when the direct line clears the hinge, otherwise laid on the round tongue."""
    inv = m.inverted()
    a, b = inv @ a, inv @ b
    A, Bq = Vector((a.x * side, a.z)), Vector((b.x * side, b.z))
    d = (Bq - A).normalized()
    left = Vector((-d.y, d.x))                 # distance of the hinge centre from the line, cord on its outside
    clear = -(Vector((0, 0)) - A).dot(left) if A.y > Bq.y else 0
    clear = abs((Vector((0, 0)) - A).dot(left)) if ((A + d * -A.dot(d)).x > 0) else -abs(A.dot(left))
    if clear >= rad:
        pts = [A + (Bq - A) * (0.3 + 0.4 * i / (n - 1)) for i in range(n)]
    else:
        ta = math.atan2(A.y, A.x) - math.acos(min(1, rad / A.length))       # arriving from above
        tb = math.atan2(Bq.y, Bq.x) + math.acos(min(1, rad / Bq.length))    # leaving below
        while tb > ta:
            tb -= 2 * math.pi
        if ta - tb > math.pi * 1.5:
            tb = ta
        pts = [Vector((rad * math.cos(ta + (tb - ta) * i / (n - 1)), rad * math.sin(ta + (tb - ta) * i / (n - 1)))) for i in range(n)]
    y = (a.y + b.y) / 2
    return [m @ Vector((p.x * side, y, p.y)) for p in pts]


def loops_of(n):
    """Cord guide heights on each bone, from the parts table shapes: joint -> list of z."""
    L, sz = R.digit(n)
    out = []
    for i in range(3):
        h0, h1 = R.HINGE[sz[i]], R.HINGE[sz[i + 1]] if i < 2 else None
        top = -(h0["eye"] + 1.6)
        if h1:
            low = -(L[i] - h1["cheek"] - .7)
            out.append([(top - 2.2, h0["cord"]), (low + 1.4, h1["cord"])] if L[i] >= 20 else [((top + low) / 2, h1["cord"])])
        else:
            out.append([(top - 1.0, h0["cord"])] if L[i] > 22 else [])
    return out


def finger_path(n, side):
    """Cord from the knuckle guide to the fingertip screw. side +1 palm, -1 back."""
    L, sz = R.digit(n)
    off = 0 if side > 0 else .1
    if n == "Thumb":
        h = R.HINGE["B"]
        a = world("Thumb_Base") @ Vector((R.THUMB_CORD[0], 0, R.THUMB_CORD[1]) if side > 0 else (-h["cord"] - .1, 0, 1.4))
    else:
        h = R.HINGE[sz[0]]
        a = world(f"{n}_Root") @ Vector((side * (h["cord"] + off), 0, h["cheek"] + 4.7))
    pts, guides = [a], [a]
    for i, zs in enumerate(loops_of(n)):
        m = world(f"{n}_{i + 1}")
        h = R.HINGE[sz[i]]
        stops = [m @ Vector((side * (c + off), 0, z)) for z, c in zs]
        end = m @ Vector((side * 3.75, 0, R.anchor_z(L[i]) + 2.3))
        nxt = stops[0] if stops else end
        pts += wrap(m, pts[-1], nxt, side, h["eye"] + R.CORD_D / 2 + .03)
        pts += stops
        guides += stops
        if i == 2:
            c = m @ Vector((side * 3.7, 0, R.anchor_z(L[i])))       # one turn under the screw head
            q = m.to_3x3()
            pts += [c + q @ Vector((0, 1.45 * math.sin(t), 1.45 * math.cos(t))) for t in [math.pi * 2 * k / 12 for k in range(12)]]
    return pts, guides


def spool_path(n):
    front, v, top, side = R.ROWS[n]
    c = Vector((R.ARM_C[0] + front + 3, R.ARM_C[1] + v, top + 5))
    r = R.SPOOL_R + R.CORD_D / 2
    pts = []
    for k in range(97):                       # three turns, leaving at the side of the drum
        a = 2 * math.pi * 3 * (1 - k / 96)
        pts.append(c + Vector((1.6 + 1.2 * k / 96 * 1.9, side * r * math.cos(a), r * math.sin(a))))
    w = R.WRIST[n]
    o = Vector((*R.PALM, 0))
    return pts + [o + Vector((*w[0], 267)), o + Vector((*w[0], 262)), o + Vector((*w[1], 250)), o + Vector((*w[2], 230))]


def arc_on(E, C, rad, sense, n=5):
    """Tangent point(s) from E to a pulley (circle in the YZ plane at x = C.x)."""
    d = Vector((E.y - C.y, E.z - C.z))
    a = math.atan2(d.y, d.x) + sense * math.acos(min(1, rad / d.length))
    return a


def cord_paths():
    out = {}
    o = Vector((*R.PALM, 0))
    for n in R.DIGITS:
        head = spool_path(n)
        tail, guides = finger_path(n, 1)
        if n == "Thumb":
            mid = [o + Vector(R.THUMB_GUIDE)]
        else:
            (py, pz), s = R.PULLEY[n]
            C, rad = o + Vector((R.PULLEY_X[n], py, pz)), R.PULLEY_R + R.CORD_D / 2
            a0 = arc_on(head[-1], C, rad, -s)
            a1 = arc_on(tail[0], C, rad, s)
            if s < 0:
                a0, a1 = a0 % (2 * math.pi), a1 % (2 * math.pi)
            if (a1 - a0) * -s < 0:            # cord passes without bending round the pulley
                a0 = a1 = (a0 + a1) / 2
            mid = [C + Vector((0, rad * math.cos(a0 + (a1 - a0) * i / 5), rad * math.sin(a0 + (a1 - a0) * i / 5))) for i in range(6)]
        out[f"Tendon_{n}"] = (head + mid + tail, guides, "Tendon_Red")
        back, g2 = finger_path(n, -1)
        if n == "Thumb":
            back = [world("Thumb_Base") @ Vector((-R.HINGE["B"]["cord"] - .1, 0, 3.4))] + back
        else:
            s0, d, _ = R.FINGER_META[n]
            c = o + Vector(s0) + Vector(d) * 16 + Vector((-3.95, 0, 0))
            back = [c + Vector((0, 1.45 * math.sin(t), -1.45 * math.cos(t))) for t in [math.pi * 2 * k / 12 for k in range(13)]] + back
        out[f"Return_{n}"] = (back, g2, "Tendon_Blue")
    root, turn = world("Thumb_Root"), math.radians(bend("Thumb_Base", CUR[0]))
    inv = root.inverted()
    far = math.radians(R.POSES["Thumb_turn"][1])
    for name, z, E, sense, col in (("Tendon_Thumb_turn", 6.6, spool_path("Thumb_turn")[-1], 1, "Tendon_Red"), ("Return_Thumb_turn", 8.6, o + Vector(R.TURN_ROOT), -1, "Tendon_Blue")):
        e = inv @ E
        rad = 6.2 + R.CORD_D / 2
        a = math.atan2(e.y, e.x) - sense * math.acos(rad / math.hypot(e.x, e.y))
        span = (math.radians(40) + far - turn) if sense > 0 else math.radians(25) + turn - math.radians(R.POSES["Thumb_turn"][0])
        arc = [root @ Vector((rad * math.cos(a - sense * span * i / 20), rad * math.sin(a - sense * span * i / 20), z)) for i in range(21)]
        start = spool_path("Thumb_turn") if sense > 0 else [E + Vector((0, 1.45 * math.sin(t), 1.45 * math.cos(t))) for t in [math.pi * 2 * k / 12 for k in range(13)]]
        out[name] = (start + arc, [], col)
    return out


CUR = [0.0]


def tube(pts, r, sides=8):
    """Vertices of a tube along pts with a steady, twist-free frame."""
    n = len(pts)
    tan = [((pts[min(i + 1, n - 1)] - pts[i]).normalized() + (pts[i] - pts[max(i - 1, 0)]).normalized()) for i in range(n)]
    tan = [t.normalized() if t.length > 1e-6 else Vector((0, 0, 1)) for t in tan]
    u = tan[0].orthogonal().normalized()
    v = []
    for i in range(n):
        if i:
            u = tan[i - 1].rotation_difference(tan[i]) @ u
        u = (u - tan[i] * u.dot(tan[i])).normalized()
        w = tan[i].cross(u)
        v += [pts[i] + (u * math.cos(2 * math.pi * k / sides) + w * math.sin(2 * math.pi * k / sides)) * r for k in range(sides)]
    return v


def stage_tendons():
    """Cords as thin tubes with one shape key per grip step, all worked out from the joints."""
    base = Vector(P.FRAMES["J3_Quill"])
    steps = []
    for k in range(STEPS + 1):
        CUR[0] = k / STEPS
        pose(CUR[0])
        steps.append(cord_paths())
    sides = 8
    for name, (pts, _, col) in steps[0].items():
        CORDS[name] = [([p.copy() for p in s[name][0]], s[name][1]) for s in steps]
        n = len(pts)
        f = [(i * sides + k, i * sides + (k + 1) % sides, (i + 1) * sides + (k + 1) % sides, (i + 1) * sides + k) for i in range(n - 1) for k in range(sides)]
        f += [tuple(reversed(range(sides))), tuple(range((n - 1) * sides, n * sides))]
        shapes = [np.array([(p - base)[:] for p in tube(s[name][0], R.CORD_D / 2, sides)], np.float32) * MM for s in steps]
        me = bpy.data.meshes.new(name)
        me.from_pydata(shapes[0].tolist(), [], f)
        me.materials.append(H.MAT[col])
        me.shade_smooth()
        ob = bpy.data.objects.new(name, me)
        H.COLL["Tendons"].objects.link(ob)
        ob.parent = H.OBJ["J3_Quill"]
        ob.shape_key_add(name="Basis")
        for k in range(1, STEPS + 1):
            key = ob.shape_key_add(name=f"grip_{k:02d}")
            key.data.foreach_set("co", shapes[k].ravel())
            key.value = 0.0
        H.OBJ[name], H.GROUP[name] = ob, name
    CUR[0] = 0.0
    pose(0)


def show_cords(g):
    for name in CORDS:
        for k in range(1, STEPS + 1):
            H.OBJ[name].data.shape_keys.key_blocks[f"grip_{k:02d}"].value = max(0.0, 1 - abs(g * STEPS - k))


def length(pts):
    return sum((b - a).length for a, b in zip(pts, pts[1:]))


def inside(tree, p):
    """True when p is inside a closed mesh: two of three rays must cross the surface an odd number of times."""
    return sum(odd_ray(tree, p, Vector(d)) for d in ((0.317, 0.541, 0.779), (-0.613, 0.287, 0.736), (0.191, -0.823, 0.535))) >= 2


def odd_ray(tree, p, d):
    d, n, q = d.normalized(), 0, p.copy()
    while n < 60:
        hit = tree.ray_cast(q, d)
        if hit[0] is None:
            break
        n += 1
        q = hit[0] + d * 1e-4
    return n % 2 == 1


def cord_report():
    """Closest distance of each cord to every solid it should pass, over all grip steps."""
    from mathutils.bvhtree import BVHTree
    rows = []
    names = [n for n, o in H.OBJ.items() if o.type == "MESH" and n not in CORDS and n in H.GROUP and (n in T.parts and T.parts[n].get("coll") in ("Hand", "Forearm"))]
    for k in (0, 5, 10, 15, 20):
        pose(k / STEPS)
        trees = {}
        for n in names:
            o = H.OBJ[n]
            m = o.matrix_world
            trees[n] = BVHTree.FromPolygons([(m @ v.co) / MM for v in o.data.vertices], [tuple(p.vertices) for p in o.data.polygons])
        for c, st in CORDS.items():
            pts = st[k][0]
            fine = [a + (b - a) * q / 4 for a, b in zip(pts, pts[1:]) for q in range(4)]
            for n, t in trees.items():
                worst = 9
                for p in fine:
                    hit = t.find_nearest(p, 3.0)
                    if hit[0] is not None:
                        d = (p - hit[0]).length
                        if (p - hit[0]).dot(hit[1]) < 0 and inside(t, p):
                            d = -d
                        if d < worst:
                            worst, where = d, p
                if worst < R.CORD_D / 2 - .06:
                    rows.append((c, n, k / STEPS, round(worst, 2), [round(q, 1) for q in where]))
    pose(0)
    return rows


def stage_skin():
    import real_skin as K
    K.stage_skin(sys.modules[__name__])


# ------------------------------------------------------------------ rig (phase 9)
#        slider: default, min, max, description
SLIDERS = {"theta1_deg": (0.0, -90.0, 180.0, "Shoulder angle"), "theta2_deg": (0.0, -150.0, 150.0, "Elbow angle"),
           "z_mm": (0.0, -40.0, 0.0, "Vertical axis: 0 raised, -40 lowered"), "grip": (0.0, 0.0, 1.0, "0 open hand, 1 thumb and index pinch"),
           "skin_mode": (2, 0, 2, "0 full skin, 1 cutaway, 2 no skin"), "explode": (0.0, 0.0, 1.0, "Separates every part along its assembly axis"),
           "explode_joint": (0.0, 0.0, 1.0, "Separates only the middle joint of the index finger"),
           "straight": (0.0, 0.0, 1.0, "Holds the four fingers straight (used to measure the hand)")}
GAP = {"J1_Shoulder": (0, 0, 190), "J2_Elbow": (0, 0, 70), "Palm": (0, 0, -150), "Thumb_Base": (0, 0, -22)}      # joints that move apart in explode
ALL_DRIVERS = []


def drive(ob, path, expr, index=-1, **vars_):
    f = ob.driver_add(path, index) if index >= 0 else ob.driver_add(path)
    d = f.driver
    d.type = "SCRIPTED"
    for v, prop in vars_.items():
        x = d.variables.new()
        x.name = v
        x.targets[0].id = H.OBJ["SCARA_CTRL"]
        x.targets[0].data_path = f'["{prop}"]'
    d.expression = expr
    ALL_DRIVERS.append(f)


def refresh_drivers():
    for _ in range(2):
        H.OBJ["SCARA_CTRL"].update_tag()
        for f in ALL_DRIVERS:
            f.driver.expression = f.driver.expression
        bpy.context.view_layer.update()
    return [f.data_path for f in ALL_DRIVERS if not f.driver.is_valid]


def stage_rig():
    pose(0)
    lengths = {n: [length(s[0]) for s in st] for n, st in CORDS.items()}
    c = H.empty("SCARA_CTRL", None, (-150, -150, 0), 60, "CIRCLE")
    for k, (v, lo, hi, text) in SLIDERS.items():
        c[k] = v
        c.id_properties_ui(k).update(min=lo, max=hi, soft_min=lo, soft_max=hi, description=text, default=v)
    c.update_tag()
    bpy.context.view_layer.update()
    H.empty("TCP", H.OBJ["J3_Quill"], (0, 0, R.PINCH[2] - P.FRAMES["J3_Quill"][2]), 15, "PLAIN_AXES")
    drive(H.OBJ["J1_Shoulder"], "rotation_euler", "radians(a)", 2, a="theta1_deg")
    drive(H.OBJ["J2_Elbow"], "rotation_euler", "radians(a)", 2, a="theta2_deg")
    z0 = H.OBJ["J3_Quill"].location.z
    drive(H.OBJ["J3_Quill"], "location", f"{z0:.6f}+a*.001", 2, a="z_mm")
    e = "g*g*(3-2*g)"
    for j in JOINTS:
        a, b = bend(j, 0), bend(j, 1)
        if j == "Thumb_Base":
            drive(H.OBJ[j], "rotation_euler", f"radians({a:.4f}+{b - a:.4f}*{e})", 2, g="grip")
        elif j.startswith("Thumb"):
            drive(H.OBJ[j], "rotation_euler", f"-radians({a:.4f}+{b - a:.4f}*{e})", 1, g="grip")
        else:
            drive(H.OBJ[j], "rotation_euler", f"-(1-s)*radians({a:.4f}+{b - a:.4f}*{e})", 1, g="grip", s="straight")
    for n in CORDS:
        for k in range(1, STEPS + 1):
            drive(H.OBJ[n].data.shape_keys.key_blocks[f"grip_{k:02d}"], "value", f"max(0,1-abs(g*{STEPS}-{k}))", g="grip")
        for q in ("hide_viewport", "hide_render"):
            drive(H.OBJ[n], q, "e>.01 or s>.01" + (" or j>.01" if n.endswith("Index") else ""), e="explode", s="straight", **({"j": "explode_joint"} if n.endswith("Index") else {}))
    for n, row in R.ROWS.items():                               # each drum winds in as much cord as its finger needs
        L = lengths[f"Tendon_{n}"]
        x = np.linspace(0, 1, STEPS + 1)
        k3 = np.linalg.lstsq(np.stack([x, x ** 2, x ** 3, x ** 4], 1), (L[0] - np.array(L)) / (R.SPOOL_R + R.CORD_D / 2), rcond=None)[0]
        drive(H.OBJ[f"Spool_{n}"], "rotation_euler", f"{-row[3]:d}*({k3[0]:.4f}*g+{k3[1]:.4f}*g**2+{k3[2]:.4f}*g**3+{k3[3]:.4f}*g**4)", 0, g="grip")
    for n in ("Skin", "Skin_Cutaway"):
        for q in ("hide_viewport", "hide_render"):
            drive(H.OBJ[n], q, f"m!={0 if n == 'Skin' else 1} or e>.01 or j>.01", m="skin_mode", e="explode", j="explode_joint")
    for n in R.DIGITS:
        for q in ("hide_viewport", "hide_render"):
            drive(H.OBJ[f"Nail_{n}"], q, "m==2 or e>.01 or j>.01", m="skin_mode", e="explode", j="explode_joint")
    gap = dict(EXPLODE)
    gap.update({k: Vector(v) for k, v in GAP.items()})
    gap.update({f"{n}_{i}": Vector((0, 0, -24)) for n in R.DIGITS for i in (1, 2, 3)})
    gap.update({f"Spool_{n}": Vector((0, 0, -45 if r[2] == 282 else -20)) for n, r in R.ROWS.items()})
    one = {n for n in gap if n == "Index_2" or n.startswith(("Index_2_Pin", "Index_2_Clip", "Index_2_Bearing"))}
    for n, v in gap.items():
        for i in range(3):
            if abs(v[i]) > 1e-6:
                if n in one:
                    drive(H.OBJ[n], "delta_location", f"{v[i] * MM:.5f}*max(e,j)", i, e="explode", j="explode_joint")
                else:
                    drive(H.OBJ[n], "delta_location", f"{v[i] * MM:.5f}*e", i, e="explode")
    print("DRIVERS", len(ALL_DRIVERS), "broken:", refresh_drivers())
    pose(0)


PHASES = [("arm", stage_arm), ("forearm", stage_forearm), ("hand", stage_hand), ("tendons", stage_tendons), ("skin", stage_skin), ("rig", stage_rig)]


def quick_light(sc):
    w = bpy.data.worlds.new("w")
    sc.world = w
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (.75, .78, .82, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = .55
    for loc, e in (((-.6, -1, 1.4), 28), ((1.4, -.6, .9), 14), ((.3, 1.2, 1.2), 18)):
        l = bpy.data.lights.new("q", "AREA")
        l.energy, l.size = e, .7
        o = bpy.data.objects.new("q", l)
        sc.collection.objects.link(o)
        o.location = loc
        o.rotation_euler = (Vector((.3, 0, .3)) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()


def shot(sc, spec, hide=()):
    loc, tgt, lens, path = spec.split(":")
    loc, tgt = (Vector(float(v) * MM for v in q.split(",")) for q in (loc, tgt))
    cam = bpy.data.objects.new("qc", bpy.data.cameras.new("qc"))
    sc.collection.objects.link(cam)
    cam.location = loc
    cam.rotation_euler = (tgt - loc).to_track_quat("-Z", "Y").to_euler()
    lens = float(lens)
    if lens < 0:
        cam.data.type, cam.data.ortho_scale = "ORTHO", -lens * MM
    else:
        cam.data.lens = lens
    cam.data.clip_start = .005
    sc.camera = cam
    r = sc.render
    r.engine = "BLENDER_EEVEE"
    sc.eevee.taa_render_samples = 24
    r.resolution_x, r.resolution_y, r.filepath = 1200, 900, path
    bpy.ops.render.render(write_still=True)


def section(names, normal, at):
    """Cut the named parts with a plane, for section pictures. Works on copies of the meshes."""
    big = 2000
    for n in names:
        ob = H.OBJ[n]
        bm = bmesh.new()
        bm.from_mesh(ob.data)
        inv = ob.matrix_world.inverted()
        co, no = inv @ (Vector(at) * MM), (inv.to_3x3() @ Vector(normal)).normalized()
        g = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=co, plane_no=no, clear_outer=True, dist=1e-7)
        edges = [e for e in g["geom_cut"] if isinstance(e, bmesh.types.BMEdge)]
        if edges:
            bmesh.ops.triangle_fill(bm, use_beauty=True, edges=edges)
        me = ob.data.copy()
        bm.to_mesh(me)
        bm.free()
        ob.data = me


#        seconds, theta1, theta2, z, grip, skin_mode, explode_joint
DEMO = [(0.0, 0, 0, 0, 0, 0, 0), (1.8, -25, 40, 0, 0, 0, 0), (2.8, -25, 40, -40, 0, 0, 0), (4.0, -25, 40, -40, 1, 0, 0), (5.0, -25, 40, 0, 1, 0, 0),
        (5.6, -25, 40, 0, 1, 1, 0), (6.8, -25, 40, 0, 0, 1, 0), (8.0, -25, 40, 0, 1, 1, 0), (9.2, -25, 40, 0, 0, 2, 0), (9.6, -25, 40, 0, 0, 2, 0),
        (10.9, -25, 40, 0, 0, 2, 1), (11.9, -25, 40, 0, 0, 2, 1), (13.0, -25, 40, 0, 0, 2, 0), (14.6, 0, 0, 0, 0, 2, 0), (15.0, 0, 0, 0, 0, 2, 0)]
#        seconds, camera position, target
CAMERA = [(0.0, (1150, -1450, 780), (235, 0, 290)), (1.8, (1150, -1450, 780), (235, 0, 290)), (2.7, (905, -400, 250), (415, -76, 150)), (5.0, (905, -400, 270), (415, -76, 185)),
          (5.6, (935, -275, 300), (410, -74, 200)), (9.0, (925, -275, 290), (410, -74, 195)), (9.8, (690, -230, 145), (424, -88, 97)), (13.0, (690, -230, 145), (424, -88, 97)),
          (14.4, (1150, -1450, 780), (235, 0, 290)), (15.0, (1150, -1450, 780), (235, 0, 290))]


def stage_demo(sc):
    """15 second demo. Frame 1 keeps the no-skin look the file opens with; play starts it."""
    sc.render.fps, sc.frame_start, sc.frame_end = 30, 1, 450
    c = H.OBJ["SCARA_CTRL"]
    keys = ("theta1_deg", "theta2_deg", "z_mm", "grip", "skin_mode", "explode_joint")
    for t, *vals in DEMO:
        for k, v in zip(keys, vals):
            c[k] = type(SLIDERS[k][0])(v)
            c.keyframe_insert(f'["{k}"]', frame=max(2, round(t * 30)))
    c["skin_mode"] = 2
    c.keyframe_insert('["skin_mode"]', frame=1)
    c.animation_data.action.name = "Demo"
    cam, aim = H.OBJ["Cam_Video"], bpy.data.objects.new("Cam_Video_Target", None)
    H.COLL["Studio"].objects.link(aim)
    aim.empty_display_size = .01
    k = cam.constraints.new("TRACK_TO")
    k.target, k.track_axis, k.up_axis = aim, "TRACK_NEGATIVE_Z", "UP_Y"
    cam.data.lens = 50
    cam.data.clip_start = .01
    for t, loc, tgt in CAMERA:
        for o, v in ((cam, loc), (aim, tgt)):
            o.location = Vector(v) * MM
            o.keyframe_insert("location", frame=max(1, round(t * 30)))
    for f in fcurves(c):
        if "skin_mode" in f.data_path:
            for q in f.keyframe_points:
                q.interpolation = "CONSTANT"
    for o in (cam, aim):
        for f in fcurves(o):
            for q in f.keyframe_points:
                q.handle_left_type = q.handle_right_type = "AUTO_CLAMPED"


def fcurves(o):
    a = o.animation_data.action
    return [f for l in a.layers for s in l.strips for b in s.channelbags for f in b.fcurves]


def save(sc, path):
    H.stage_studio(sc)
    H.OBJ["Backdrop"] = bpy.data.objects["Backdrop"]
    stage_demo(sc)
    sc["credit"] = "Skin adapted from Human Base Meshes, (c) Blender Foundation, CC BY 4.0"
    o = H.OBJ["Skin_Rig"]
    o.hide_viewport = False
    o.hide_set(True)
    sc.camera = H.OBJ["Cam_Iso"]
    H.OBJ["Cam_Iso"].location = Vector((1120, -1400, 820)) * MM
    H.look_at(H.OBJ["Cam_Iso"], (235, 0, 290))
    H.OBJ["Cam_Iso"].data.lens = 52
    sc.frame_set(1)
    sc.render.filepath = "//renders_real/"
    if bpy.app.background and not bpy.data.filepath:
        for other in [x for x in bpy.data.scenes if x != sc]:
            for ob in list(other.objects):
                bpy.data.objects.remove(ob)
            bpy.data.scenes.remove(other)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                sp = area.spaces[0]
                sp.shading.type, sp.clip_start = "MATERIAL", .005
                sp.overlay.show_extras = sp.overlay.show_bones = sp.overlay.show_relationship_lines = False
                sp.region_3d.view_perspective = "CAMERA"
    for q in bpy.context.selected_objects:
        q.select_set(False)
    bpy.context.view_layer.objects.active = H.OBJ["SCARA_CTRL"]
    H.OBJ["SCARA_CTRL"].select_set(True)
    print("BAD DRIVERS", refresh_drivers())
    bpy.ops.wm.save_as_mainfile(filepath=path, compress=True)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    opt = lambda k, d=None: argv[argv.index(k) + 1] if k in argv else d
    sc = setup()
    for name, fn in PHASES:
        fn()
        print("built", name, len(H.OBJ), "objects")
        if opt("--until") == name:
            break
    bpy.context.view_layer.update()
    if opt("--grip"):
        pose(float(opt("--grip")))
        if "SCARA_CTRL" not in H.OBJ:
            show_cords(float(opt("--grip")))
    if opt("--set"):
        kw = dict(q.split("=") for q in opt("--set").split(","))
        pose(float(kw.pop("grip", 0)), **{k: float(v) for k, v in kw.items()})
    if opt("--flat"):
        pose(flat=float(opt("--flat")))
    if "--broken" in argv:
        bad = []
        for n, ob in H.OBJ.items():
            if ob.type == "MESH":
                bm = bmesh.new()
                bm.from_mesh(ob.data)
                k = sum(not e.is_manifold for e in bm.edges)
                if k or bm.calc_volume() <= 0:
                    e = next((e for e in bm.edges if not e.is_manifold), None)
                    bad.append((n, k, [round(c / MM, 2) for v in e.verts for c in v.co] if e else 0))
                bm.free()
        print("BROKEN", bad)
        print("NO EFFECT", FALLBACKS)
    if "--skin" in argv:
        import real_skin as K
        K.report(sys.modules[__name__])
    if opt("--save"):
        save(sc, os.path.abspath(opt("--save")))
        return
    if opt("--check"):
        import real_checks
        real_checks.run(sys.modules[__name__], opt("--check"))
    if "--solve" in argv:
        import real_skin as K
        K.solve(sys.modules[__name__])
    if "--skin" in argv:
        if opt("--grip"):
            pose(float(opt("--grip")))
    if opt("--hide"):
        for n, o in H.OBJ.items():
            o.hide_render = o.hide_render or any(q == n for q in opt("--hide").split(","))
    if opt("--showonly"):
        for n in opt("--showonly").split(","):
            H.OBJ[n].hide_render = False
    if "--cords" in argv:
        for r in cord_report():
            print("CORD", *r)
        for n, st in CORDS.items():
            print("LEN", n, [round(length(st[k][0]), 1) for k in (0, 10, 20)])
    if opt("--only"):
        for n, o in H.OBJ.items():
            o.hide_render = not any(q in n for q in opt("--only").split(","))
    if "--shot" in argv:
        quick_light(sc)
        for i, a in enumerate(argv):
            if a == "--section":
                n, at = argv[i + 1].split(":")
                section([k for k, o in H.OBJ.items() if o.type == "MESH"], [float(v) for v in n.split(",")], [float(v) for v in at.split(",")])
        for i, a in enumerate(argv):
            if a == "--shot":
                shot(sc, argv[i + 1])


if __name__ == "__main__":
    sys.modules["build_scara_real_hand"] = sys.modules["__main__"]
    main()
