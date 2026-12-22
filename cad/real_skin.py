"""Skin for the SCARA hand, fitted from Blender's "Hand - Realistic" base mesh (CC BY 4.0, Blender Foundation).

The base mesh file is only read. Its joints were measured once (SRC below); a thin-plate
warp moves those joints, and the flesh around them, onto the hinges of the skeleton.
"""
import math
import os

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

import build_scara_hand as H
import real_hand as R
import real_parts as P

MM = 0.001
BASE_MESH = os.environ.get("HUMAN_BASE_MESHES", "")
#        joint centres in the base mesh (mm): base, middle, end, tip; flesh half depth and half width there
SRC = {"Index": ([(33.0, -.9, -108.8), (45.5, .1, -148.3), (51.3, 8.3, -171.1), (53.8, 12.7, -189.0)], (12.0, 9.9, 8.4), (10.4, 9.5, 8.7)),
       "Middle": ([(10.2, -1.6, -112.1), (14.3, -2.1, -153.7), (17.2, 8.5, -181.5), (18.5, 14.4, -203.5)], (12.6, 10.4, 8.2), (10.0, 9.7, 8.5)),
       "Ring": ([(-13.9, 2.0, -109.6), (-13.1, 1.0, -145.4), (-12.3, 13.4, -171.1), (-11.9, 20.8, -192.7)], (12.0, 10.2, 8.4), (10.4, 9.2, 8.1)),
       "Little": ([(-35.5, 8.4, -101.3), (-45.1, 12.2, -135.0), (-48.4, 17.1, -151.2), (-50.1, 20.5, -165.7)], (10.1, 7.7, 7.4), (9.4, 7.5, 7.1)),
       "Thumb": ([(33.0, 10.8, -22.4), (58.8, 16.2, -52.7), (76.2, 22.7, -83.0), (92.0, 25.0, -108.8)], (14.0, 11.2, 9.3), (10.0, 9.3, 8.0))}
TIP_TRIM = {"Index": .56, "Middle": .88, "Ring": .88, "Little": .88, "Thumb": 1.95}     # swelling added at the tips, taken off again
K = 0.95                 # flesh thickness compared with the base mesh
WRIST_SRC, WRIST_Z = -6.0, 233.0
FOREARM_R = 40.0
THICK = R.SKIN_T
FINAL_LEVELS = 2


def frame(d, n):
    d = d / np.linalg.norm(d)
    n = n - d * (n @ d)
    n = n / np.linalg.norm(n)
    return d, n, np.cross(n, d)


def thumb_pad(ax):
    """Pad direction of the base mesh thumb, read off its nail."""
    ax = Vector(ax).normalized()
    n = Vector((0, -1, 0))
    n = (n - ax * n.dot(ax)).normalized()
    return np.array(Matrix.Rotation(math.radians(296 - 180), 3, ax) @ n)


def landmarks(M):
    """Matching points on the base mesh and on the skeleton (world mm, open hand)."""
    a, b = [], []
    for n, (J, dep, wid) in SRC.items():
        J = np.array(J, float)
        L = R.digit(n)[0]
        for i in range(3):
            d = J[i + 1] - J[i] if i == 0 else (J[i + 1] - J[i]) / np.linalg.norm(J[i + 1] - J[i]) + (J[i] - J[i - 1]) / np.linalg.norm(J[i] - J[i - 1])
            pad = thumb_pad(d) if n == "Thumb" else np.array([0, 1.0, 0])
            d, nn, s = frame(d, pad)
            m = M.world(f"{n}_{i + 1}")
            q = np.array(m)
            o, X, Y, Z = q[:3, 3], q[:3, 0], q[:3, 1], q[:3, 2]
            if i:                                    # share the bend between the two bones
                p = np.array(M.world(f"{n}_{i}"))
                X, Z = X + p[:3, 0], Z + p[:3, 2]
                X, Z = X / np.linalg.norm(X), Z / np.linalg.norm(Z)
            a.append(J[i]); b.append(o)
            r1, r2 = dep[i], wid[i]
            for u, v in ((r1, 0), (-r1, 0), (0, r2), (0, -r2)):
                if n == "Thumb" and i == 0:
                    u, v = u * .6, v * .6
                a.append(J[i] + nn * u + s * v)
                b.append(o + (X * u + Y * v) * K)
        m = np.array(M.world(f"{n}_3"))
        a.append(J[3]); b.append(m[:3, 3] - m[:3, 2] * (L[2] - TIP_TRIM[n]))
        d, nn, s = frame(J[3] - J[2], thumb_pad(J[3] - J[2]) if n == "Thumb" else np.array([0, 1.0, 0]))
        c = J[3] - d * 9
        for u, v in ((6.3, 0), (-5.6, 0), (0, 7.0), (0, -7.0)):
            k = .82 if n == "Little" else 1.0
            a.append(c + (nn * u + s * v) * k)
            b.append(m[:3, 3] - m[:3, 2] * (L[2] - 9 * K) + (m[:3, 0] * u + m[:3, 1] * v) * k * K)
    # wrist ring and mid-palm edges
    px, py = R.PALM
    for x, y, u, v in ((-30, 1.5, 1.5, 28.5), (31, 1.5, 1.5, -28.5), (0, -21, -20.5, 0), (0, 24, 21.5, 0), (-20, -16, -16, 20), (20, -16, -16, -20), (-20, 19, 17, 20), (20, 19, 17, -20)):
        a.append((x, y, WRIST_SRC)); b.append((px + u, py + v, WRIST_Z))
    for x, y, z, u, v, w in ((-41, 8, -70, 5, 38.0, 184), (-37, 6, -40, 3, 33.5, 205)):
        a.append((x, y, z)); b.append((px + u, py + v, w))
    return np.array(a, float), np.array(b, float)


def warp(a, b, p):
    """Thin-plate spline (3D) taking points a to b, applied to p."""
    n = len(a)
    k = np.linalg.norm(a[:, None] - a[None], axis=2)
    q = np.hstack([np.ones((n, 1)), a])
    A = np.block([[k + np.eye(n) * 0.05, q], [q.T, np.zeros((4, 4))]])
    w = np.linalg.solve(A, np.vstack([b, np.zeros((4, 3))]))
    kp = np.linalg.norm(p[:, None] - a[None], axis=2)
    return kp @ w[:n] + np.hstack([np.ones((len(p), 1)), p]) @ w[n:]


def smooth(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def load_base():
    path = BASE_MESH
    if not os.path.exists(path):
        raise SystemExit("Set HUMAN_BASE_MESHES to the path of human_base_meshes_bundle.blend")
    with bpy.data.libraries.load(path, link=False) as (src, dst):
        dst.objects = [n for n in src.objects if n.startswith("Hand") and "Realistic" in n]
    o = dst.objects[0]
    bpy.context.scene.collection.objects.link(o)
    o.parent = None
    o.location = (0, 0, 0)
    bpy.context.view_layer.update()
    me = bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(o)
    return me


def fit(M):
    """Low-poly skin on the skeleton in the open pose, vertices in mm, world axes."""
    me = load_base()
    n = len(me.vertices)
    p = np.empty(n * 3)
    me.vertices.foreach_get("co", p)
    p = p.reshape(-1, 3) * 1000
    a, b = landmarks(M)
    q = warp(a, b, p)
    # forearm: rings above the wrist become a round sleeve around the motors
    top = p[:, 2].max()
    h = np.clip((p[:, 2] - WRIST_SRC) / (top - WRIST_SRC), 0, 1)
    up = p[:, 2] > WRIST_SRC
    c0, c1 = np.array([0.5, 1.5]), np.array([1.0, -6.0])
    rel = p[:, :2] - (c0 + (c1 - c0) * h[:, None])
    ang = np.arctan2(-rel[:, 0], rel[:, 1])                     # palm side = +X, thumb side = -Y
    z = WRIST_Z + h * (381.0 - WRIST_Z)
    t = smooth(232, 274, z)
    flat = np.stack([np.cos(ang), np.sin(ang)], 1)
    rw = (np.abs(flat[:, 0] / 21.0) ** 2.6 + np.abs(flat[:, 1] / 28.5) ** 2.6) ** (-1 / 2.6)
    cen = np.array(R.PALM) + (np.array(R.ARM_C) - np.array(R.PALM)) * t[:, None]
    sleeve = np.column_stack([cen + flat * (rw + (FOREARM_R - rw) * t)[:, None], z])
    w = smooth(WRIST_SRC - 2, WRIST_SRC + 16, p[:, 2])[:, None]
    q = np.where(up[:, None], q * (1 - w) + sleeve * w, q)
    q[p[:, 2] > top - 3.5, 2] = 381.0
    me.vertices.foreach_set("co", q.ravel())
    bm = bmesh.new()
    bm.from_mesh(me)
    cap = [f for f in bm.faces if all(v.co.z > 380.5 for v in f.verts)]
    bmesh.ops.delete(bm, geom=cap, context="FACES")            # open top, where the bracket goes in
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    me.update()
    return me


BONES = [f"{n}_{i}" for n in R.DIGITS for i in (1, 2, 3)]


def rig(M):
    """Deform bones that copy the skeleton's joints."""
    arm = bpy.data.armatures.new("Skin_Rig")
    ob = bpy.data.objects.new("Skin_Rig", arm)
    H.COLL["Rig"].objects.link(ob)
    H.OBJ["Skin_Rig"] = ob
    M.pose(0)
    M.CUR[0] = 0
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    rest = {}
    for j in ["Palm"] + BONES:
        b = arm.edit_bones.new(j)
        m = H.OBJ[j].matrix_world
        if j == "Palm":
            b.head, b.tail = (Vector((*R.PALM, z)) * MM for z in (370, 175))
        else:
            n, i = j.rsplit("_", 1)
            b.head, b.tail = m.translation, m @ Vector((0, 0, -(R.digit(n)[0][int(i) - 1] - (4 if i == "3" else 0)) * MM))
    for n in R.DIGITS:                                           # flesh over the metacarpals stays with the palm
        if n != "Thumb":
            b = arm.edit_bones.new(f"Meta_{n}")
            b.head = Vector((R.PALM[0], R.PALM[1] + R.CARPAL[n][1], 212)) * MM
            b.tail = H.OBJ[f"{n}_1"].matrix_world.translation
    bpy.ops.object.mode_set(mode="OBJECT")
    for b in arm.bones:
        rest[b.name] = b.matrix_local.copy()
    ob.select_set(False)
    return ob


def attach(M, arm):
    """Each bone rides on its joint through a helper empty placed at the bone's rest pose."""
    for b in arm.pose.bones:
        j = b.name if not b.name.startswith("Meta_") else "Palm"
        e = bpy.data.objects.new("Follow_" + b.name, None)
        e.empty_display_size = .002
        H.COLL["Rig"].objects.link(e)
        e.parent = H.OBJ[j]
        e.matrix_parent_inverse = H.OBJ[j].matrix_world.inverted()
        e.matrix_basis = arm.matrix_world @ b.bone.matrix_local
        e.hide_viewport = e.hide_render = True
        c = b.constraints.new("COPY_TRANSFORMS")
        c.target = e
        H.OBJ[e.name] = e


def weights(ob, arm):
    for o in bpy.context.selected_objects:
        o.select_set(False)
    ob.select_set(True)
    arm.select_set(True)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.parent_set(type="ARMATURE_AUTO")
    ob.modifiers.clear()
    ob.parent = None
    arm.select_set(False)
    ob.select_set(False)
    names = [g.name for g in ob.vertex_groups]
    W = np.zeros((len(ob.data.vertices), len(names)))
    for v in ob.data.vertices:
        for g in v.groups:
            W[v.index, g.group] = g.weight
    return names, W


# ------------------------------------------------------------- helpers
def coords(me):
    a = np.empty(len(me.vertices) * 3, np.float64)
    me.vertices.foreach_get("co", a)
    return a.reshape(-1, 3)


def normals(me):
    a = np.empty(len(me.vertices) * 3, np.float64)
    me.vertices.foreach_get("normal", a)
    return a.reshape(-1, 3)


def deformed(ob):
    """Skin surface in the current pose (mm), without the thickness."""
    off = [m for m in ob.modifiers if m.type != "ARMATURE" and m.show_viewport]
    for m in off:
        m.show_viewport = False
    bpy.context.view_layer.update()
    e = ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
    me = e.to_mesh()
    c = coords(me) / MM
    e.to_mesh_clear()
    for m in off:
        m.show_viewport = True
    return c


def skeleton(M):
    """Points of every solid that the skin has to cover, in the current pose (mm)."""
    out = {}
    for n, o in H.OBJ.items():
        if o.type != "MESH" or n.startswith(("Skin", "Nail")) or n in M.CORDS:
            continue
        c = {x.name for x in o.users_collection}
        if not c & {"Hand", "Forearm", "Fasteners"} or n.startswith(("Bracket", "Forearm_Bracket", "Forearm_Top")):
            continue
        if "Fasteners" in c and o.matrix_world.translation.z / MM > 372 or H.GROUP[n] in ("Base", "J1_Shoulder", "J2_Elbow"):
            continue
        m = np.array(o.matrix_world)
        p = (coords(o.data) @ m[:3, :3].T + m[:3, 3]) / MM
        out[n] = p[p[:, 2] < 372]
    return out


def owners(ob):
    """Which digit (or Palm) each skin vertex mostly follows."""
    names = [g.name for g in ob.vertex_groups]
    out = []
    for v in ob.data.vertices:
        n = names[max(v.groups, key=lambda g: g.weight).group].split("_")[0] if len(v.groups) else "Palm"
        out.append("Palm" if n == "Meta" else n)
    return np.array(out)


def digit_of(name):
    j = H.GROUP.get(name, "Palm").split("_")[0]
    return j if j in R.DIGITS else "Palm"


def closed_tris(c, polys):
    """Triangles of the skin with its open top capped."""
    t = [(q[0], q[i], q[i + 1]) for q in polys for i in range(1, len(q) - 1)]
    count = {}
    for q in polys:
        for i in range(len(q)):
            e = (q[i], q[(i + 1) % len(q)])
            count[e] = 1
    rim = [e for e in count if (e[1], e[0]) not in count]
    k = len(c)
    if rim:
        c = np.vstack([c, c[[e[0] for e in rim]].mean(0)])
        t += [(b, a, k) for a, b in rim]
    return c, np.array(t)


def winding(c, tri, pts):
    """Winding number of the closed skin around each point: about 1 inside, 0 outside, even where skin folds over itself."""
    A, B_, C = (c[tri[:, i]] for i in range(3))
    out = np.empty(len(pts))
    step = max(1, 2_000_000 // len(tri))
    for i in range(0, len(pts), step):
        p = pts[i:i + step, None]
        a, b, d = A - p, B_ - p, C - p
        la, lb, ld = (np.sqrt((v * v).sum(2)) for v in (a, b, d))
        num = (a * np.cross(b, d)).sum(2)
        den = la * lb * ld + (a * b).sum(2) * ld + (b * d).sum(2) * la + (d * a).sum(2) * lb
        out[i:i + step] = np.arctan2(num, den).sum(1) / (2 * np.pi)
    return np.abs(out)


def outside(M, c, polys, limit):
    """Skeleton points less than -limit inside the skin: (point, distance outside, part, digit)."""
    t = BVHTree.FromPolygons(c.tolist(), polys)
    cand, info = [], []
    for n, p in skeleton(M).items():
        d = digit_of(n)
        for q in p:
            v = Vector(q)
            h = t.find_nearest(v)
            if h[3] < limit or (v - h[0]).dot(h[1]) > 0:
                cand.append(q)
                info.append((h[3], n, d))
    if not cand:
        return []
    cc, tri = closed_tris(c, polys)
    w = winding(cc, tri, np.array(cand))
    return [(q, -i[0] if k > .5 else i[0], i[1], i[2]) for q, i, k in zip(cand, info, w) if (-i[0] if k > .5 else i[0]) > -limit]


def inflate(M, ob, margin=1.2, rounds=5):
    """Swell the skin a little wherever the mechanism would show, looking at several grip positions."""
    me = ob.data
    polys = [tuple(p.vertices) for p in me.polygons]
    own = owners(ob)
    total = np.zeros(len(me.vertices))
    e = np.array([x.vertices[:] for x in me.edges])
    deg = np.bincount(e.ravel(), minlength=len(total))
    for k in range(rounds):
        grow, note = np.zeros(len(total)), []
        for g in (0, .4, .75, 1.0):
            M.pose(g)
            c = deformed(ob)
            rows = outside(M, c, polys, margin if g == 0 else 0.0)
            worst = {}
            for q, s, n, d in rows:
                if s > worst.get(n, -9):
                    worst[n] = round(float(s), 1)
            note.append((g, sorted(((v, n) for n, v in worst.items() if v > 0), reverse=True)[:7]))
            for d in set(r[3] for r in rows):
                pts = np.array([r[0] for r in rows if r[3] == d]).reshape(-1, 3)
                dis = np.array([r[1] for r in rows if r[3] == d])
                ok = np.where((own == d) | (own == "Palm") | ((d == "Palm") & (own == "Thumb")))[0]
                for i in range(0, len(pts), 300):
                    q = np.linalg.norm(c[ok][:, None] - pts[None, i:i + 300], axis=2)
                    w = np.exp(-np.maximum(q - q.min(0) - .5, 0) ** 2 / (2 * 3.5 ** 2)) * (q < q.min(0) + 8)
                    grow[ok] = np.maximum(grow[ok], (w * (dis[i:i + 300] + (margin if g == 0 else (2.4 if d == "Palm" else 1.4)))).max(1))
        for _ in range(2):
            avg = np.zeros(len(grow))
            np.add.at(avg, e[:, 0], grow[e[:, 1]])
            np.add.at(avg, e[:, 1], grow[e[:, 0]])
            grow = np.maximum(grow * .85, avg / np.maximum(deg, 1))
        grow = np.minimum(grow, np.maximum(9 - total, 0))
        total += grow
        n = normals(me)
        me.vertices.foreach_set("co", (coords(me) + n * grow[:, None] * MM).ravel())
        me.update()
        print(f"INFLATE round {k + 1}: largest total {total.max():.2f} mm; outside before: {note}", flush=True)
    M.pose(0)


# ------------------------------------------------------------- surface detail
def seg_dist(p, line):
    """Distance from points p (n, k) to a polyline, and position along it 0..1."""
    best, where = np.full(len(p), 1e9), np.zeros(len(p))
    line = np.array(line, float)
    for i, (a, b) in enumerate(zip(line, line[1:])):
        d = b - a
        t = np.clip(((p - a) @ d) / (d @ d), 0, 1)
        q = np.linalg.norm(p - a - t[:, None] * d, axis=1)
        m = q < best
        best[m], where[m] = q[m], (i + t[m]) / (len(line) - 1)
    return best, where


def curve(pts, n=24):
    """Smooth curve through points (Catmull-Rom)."""
    p = np.array([pts[0]] + list(pts) + [pts[-1]], float)
    out = []
    for i in range(1, len(p) - 2):
        for t in np.linspace(0, 1, n // (len(p) - 3) + 1, endpoint=i == len(p) - 3):
            a, b, c, d = p[i - 1:i + 3]
            out.append(.5 * ((2 * b) + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3))
    return out


#        nail: half width, length, start above the fingertip
NAIL = {"Index": (5.3, 10.0), "Middle": (5.6, 10.8), "Ring": (5.2, 10.0), "Little": (4.2, 8.0), "Thumb": (7.0, 12.0)}
NAIL_TIP = 0.6
PALM_LINES = [[(-24, 160), (-10, 164.5), (8, 160), (17, 153)],                     # heart line... (y, z)
              [(-34, 172), (-18, 173), (2, 178), (24, 190)],
              [(-33, 170), (-18, 178), (-10, 195), (-9, 216)]]
VEINS = [[(-14, 228), (-20, 205), (-15, 185), (-21, 164)], [(6, 232), (2, 210), (8, 190), (1, 166)], [(8, 190), (17, 176), (20, 162)],
         [(-15, 185), (-4, 176), (0, 164)], [(18, 232), (22, 208), (17, 190)]]


def local(M, j, p):
    m = np.array(M.world(j))
    return (p - m[:3, 3]) @ m[:3, :3]


def detail(M, ob, names, W):
    """Creases, palm lines, veins and nail beds as small real relief, plus colour masks."""
    me = ob.data
    p, n = coords(me) / MM, normals(me)
    w = {b: W[:, i] for i, b in enumerate(names)}
    dz = np.zeros(len(p))
    red, crease, vein, nail = (np.zeros(len(p)) for _ in range(4))
    bell = lambda d, s: np.exp(-(d / s) ** 2)
    hand = 1 - smooth(226, 244, p[:, 2])
    for f in R.DIGITS:
        L = R.digit(f)[0]
        for i in (1, 2, 3):
            q = local(M, f"{f}_{i}", p)
            own = np.clip(w[f"{f}_{i}"] + (w[f"{f}_{i - 1}"] if i > 1 else w.get(f"Meta_{f}", 0) + w["Palm"] * (f != "Thumb")), 0, 1)
            nx = n @ np.array(M.world(f"{f}_{i}"))[:3, 0]
            near = own * (np.abs(q[:, 1]) < 14) * (np.abs(q[:, 0]) < 18)
            pal, back = smooth(.1, .6, nx) * near, smooth(.1, .6, -nx) * near
            if not (f == "Thumb" and i == 1):
                lines = {1: (-17.5,) if f != "Thumb" else (), 2: (-1.2, 1.2), 3: (0.6,)}[i]
                for z in lines:
                    b = bell(q[:, 2] - z - .03 * q[:, 1] ** 2, .75) * pal
                    dz -= .5 * b
                    crease = np.maximum(crease, b)
                for k, z in enumerate((-4.6, -2.3, 0, 2.3, 4.6)):                 # knuckle wrinkles
                    if i == 1:
                        continue
                    b = bell(q[:, 2] - z * (.8 if i == 3 else 1) - .02 * z * np.abs(q[:, 1]), .6) * back * (1 - .13 * abs(k - 2)) * (np.abs(q[:, 1]) < 7)
                    dz -= (.38 if i == 2 else .25) * b
                    crease = np.maximum(crease, .7 * b)
                red = np.maximum(red, bell(q[:, 2], 7.5) * back * (.9 if i < 3 else .6))
        q = local(M, f"{f}_3", p)
        own = w[f"{f}_3"]
        red = np.maximum(red, own * smooth(-(L[2] - 12), -(L[2] - 2), q[:, 2]) * .9)
        hw, ln = NAIL[f]
        nx = -(n @ np.array(M.world(f"{f}_3"))[:3, 0])
        z0, z1 = -(L[2] - NAIL_TIP), -(L[2] - NAIL_TIP - ln)
        u, v = np.abs(q[:, 1]) / hw, (q[:, 2] - (z0 + z1) / 2) / ((z1 - z0) / 2)
        rad = (np.abs(u) ** 3.2 + np.abs(v) ** 3.2) ** (1 / 3.2)
        up = (q[:, 0] < 0) * own
        nail = np.maximum(nail, (rad < 1.02) * up)
        fold = bell(rad - 1.17, .11) * up * (v > -.75)                                     # cuticle and side folds
        dz += .45 * fold
        red = np.maximum(red, .5 * fold)
    yz = p[:, 1:] - np.array([R.PALM[1], 0])
    front, back = smooth(.35, .75, n[:, 0]) * hand, smooth(.45, .8, -n[:, 0]) * hand
    pw = sum(w[b] for b in w if b == "Palm" or b.startswith("Meta"))
    for ln, dep in zip(PALM_LINES, (.7, .75, .85)):
        d, t = seg_dist(yz, curve(ln))
        b = bell(d, .95) * front * np.clip(pw + .6, 0, 1) * (1 - .5 * smooth(.85, 1, t))
        dz -= dep * b
        crease = np.maximum(crease, b)
    for z in (229.0, 232.5):
        b = bell(p[:, 2] - z - .004 * yz[:, 0] ** 2, .8) * smooth(.3, .7, n[:, 0])
        dz -= .5 * b
        crease = np.maximum(crease, .8 * b)
    for ln in VEINS:
        d, t = seg_dist(yz, curve(ln))
        b = bell(d, 1.7) * back * pw * smooth(0, .15, t) * (1 - smooth(.85, 1, t))
        dz += .45 * b
        vein = np.maximum(vein, b)
    for f, (o, *_rest) in R.FINGERS.items():                                              # finger-straightening tendons
        d, t = seg_dist(yz, [(R.CARPAL[f][1], 212), (o[1], o[2] + 6)])
        dz += .55 * bell(d, 2.4) * back * pw * smooth(.05, .5, t)
    dz -= .3 * nail
    red = np.clip(red + .35 * front * pw, 0, 1)
    me.vertices.foreach_set("co", ((p + n * dz[:, None]) * MM).ravel())
    me.update()
    col = me.color_attributes.new("Skin_Mask", "FLOAT_COLOR", "POINT")
    col.data.foreach_set("color", np.column_stack([red, crease, vein, np.ones(len(p))]).astype(np.float32).ravel())
    return nail


def nails(M, ob):
    """Curved nail plates laid on the skin of each fingertip."""
    me = ob.data
    t = BVHTree.FromPolygons((coords(me) / MM).tolist(), [tuple(q.vertices) for q in me.polygons])
    for f in R.DIGITS:
        m = M.world(f"{f}_3")
        L, (hw, ln) = R.digit(f)[0][2], NAIL[f]
        x = m.to_3x3() @ Vector((1, 0, 0))
        nu, nv = 14, 16
        top, idx = [], {}
        zc, hz = -(L - NAIL_TIP - ln / 2), ln / 2
        for a in range(nv + 1):
            v = -1 + 2 * a / nv
            wide = (1 - abs(v) ** 5 * (.22 if v > 0 else .16))
            for b in range(nu + 1):
                u = -1 + 2 * b / nu
                y, z = hw * wide * u, zc + hz * (v - (.16 * u * u * v if v > 0 else -.05 * u * u))
                hit = t.ray_cast(m @ Vector((-40, y, z)), x, 40)
                xx = (m.inverted() @ hit[0]).x if hit[0] else None
                top.append([xx, y, z])
        ref = [q[0] for q in top if q[0] is not None]
        raw = [q[0] for q in top]
        mid = min(ref)
        for q in top:                                       # even curve across, following the finger along
            base = q[0] if q[0] is not None else mid + 3
            q[0] = min(base, mid + 3.4)
        g = np.array(top).reshape(nv + 1, nu + 1, 3)
        for _ in range(6):
            g[1:-1, 1:-1, 0] = (g[2:, 1:-1, 0] + g[:-2, 1:-1, 0] + g[1:-1, 2:, 0] + g[1:-1, :-2, 0]) / 4
        hit = np.array([q if q is not None else 99 for q in raw]).reshape(nv + 1, nu + 1)
        inner = slice(1, -1), slice(2, -2)
        g[:, :, 0] -= .15 + max(0, (g[:, :, 0] - hit)[inner].max())             # clear the skin everywhere under the plate
        n = (nv + 1) * (nu + 1)
        low = g.copy()
        low[:, :, 0] += .8
        vs = np.vstack([g.reshape(-1, 3), low.reshape(-1, 3)]) * MM
        q = lambda a, b: a * (nu + 1) + b
        fs = [(q(a, b), q(a, b + 1), q(a + 1, b + 1), q(a + 1, b)) for a in range(nv) for b in range(nu)]
        fs += [tuple(n + i for i in reversed(c)) for c in fs]
        rim = [q(0, b) for b in range(nu + 1)] + [q(a, nu) for a in range(1, nv + 1)] + [q(nv, b) for b in range(nu - 1, -1, -1)] + [q(a, 0) for a in range(nv - 1, 0, -1)]
        fs += [(rim[i], rim[i - 1], n + rim[i - 1], n + rim[i]) for i in range(len(rim))]
        nm = bpy.data.meshes.new(f"Nail_{f}")
        nm.from_pydata(vs.tolist(), [], fs)
        bm = bmesh.new()
        bm.from_mesh(nm)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(nm)
        bm.free()
        nm.materials.append(H.MAT["Nail"])
        nm.shade_smooth()
        o = bpy.data.objects.new(f"Nail_{f}", nm)
        H.COLL["Skin"].objects.link(o)
        o.parent = H.OBJ[f"{f}_3"]
        H.OBJ[o.name] = o


# ------------------------------------------------------------- look
def materials():
    m = H.MAT["Skin"] = bpy.data.materials.new("Skin")
    m.use_nodes = True
    m.diffuse_color = (.80, .52, .40, 1)
    nt = m.node_tree
    N, L = nt.nodes, nt.links
    b = next(n for n in N if n.type == "BSDF_PRINCIPLED")

    def node(kind, **k):
        x = N.new(kind)
        for a, v in k.items():
            setattr(x, a, v)
        return x

    def mix(fac, a, c, mode="MIX"):
        x = node("ShaderNodeMix", data_type="RGBA", blend_type=mode)
        s = [i for i in x.inputs if i.type == "RGBA"]
        for sock, v in ((x.inputs[0], fac), (s[0], a), (s[1], c)):
            if hasattr(v, "is_output"):
                L.new(v, sock)
            else:
                sock.default_value = v
        return next(o for o in x.outputs if o.type == "RGBA")

    def mul(a, k):
        x = node("ShaderNodeMath", operation="MULTIPLY")
        L.new(a, x.inputs[0])
        x.inputs[1].default_value = k
        return x.outputs[0]
    at = node("ShaderNodeAttribute", attribute_name="Skin_Mask")
    sep = node("ShaderNodeSeparateColor")
    L.new(at.outputs["Color"], sep.inputs[0])
    tc = node("ShaderNodeAttribute", attribute_name="Rest")          # rest position, so the pattern moves with the skin
    blot = node("ShaderNodeTexNoise")
    blot.inputs["Scale"].default_value, blot.inputs["Detail"].default_value = 55, 4
    pores = node("ShaderNodeTexVoronoi", feature="DISTANCE_TO_EDGE")
    pores.inputs["Scale"].default_value = 1100
    fine = node("ShaderNodeTexNoise")
    fine.inputs["Scale"].default_value, fine.inputs["Detail"].default_value = 420, 5
    for x in (blot, pores, fine):
        L.new(tc.outputs["Vector"], x.inputs["Vector"])
    ramp = node("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = .3, .72
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = (.56, .30, .205, 1), (.72, .435, .315, 1)
    L.new(blot.outputs[0], ramp.inputs[0])
    c = mix(mul(sep.outputs[0], .55), ramp.outputs[0], (.62, .20, .145, 1))
    c = mix(mul(sep.outputs[1], .5), c, (.40, .145, .10, 1))
    c = mix(mul(sep.outputs[2], .3), c, (.38, .30, .30, 1))
    L.new(c, b.inputs["Base Color"])
    rr = node("ShaderNodeMapRange")
    rr.inputs[3].default_value, rr.inputs[4].default_value = .46, .66
    L.new(fine.outputs[0], rr.inputs[0])
    L.new(rr.outputs[0], b.inputs["Roughness"])
    b.inputs["Subsurface Weight"].default_value = .22
    b.inputs["Subsurface Radius"].default_value = (1.0, .35, .18)
    b.inputs["Subsurface Scale"].default_value = .0025
    b.inputs["Specular IOR Level"].default_value = .35
    b1, b2 = node("ShaderNodeBump"), node("ShaderNodeBump")
    b1.inputs["Strength"].default_value, b1.inputs["Distance"].default_value = .32, .00025
    b2.inputs["Strength"].default_value, b2.inputs["Distance"].default_value = .28, .0004
    L.new(pores.outputs[0], b1.inputs["Height"])
    L.new(fine.outputs[0], b2.inputs["Height"])
    L.new(b1.outputs[0], b2.inputs["Normal"])
    L.new(b2.outputs[0], b.inputs["Normal"])
    e = H.MAT["Skin_Inside"] = bpy.data.materials.new("Skin_Inside")
    e.use_nodes = True
    e.diffuse_color = (.5, .15, .12, 1)
    q = next(n for n in e.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    q.inputs["Base Color"].default_value, q.inputs["Roughness"].default_value = (.42, .13, .10, 1), .6
    a = H.MAT["Nail"] = bpy.data.materials.new("Nail")
    a.use_nodes = True
    a.diffuse_color = (.86, .62, .54, 1)
    q = next(n for n in a.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    q.inputs["Base Color"].default_value, q.inputs["Roughness"].default_value = (.76, .47, .385, 1), .3
    q.inputs["Subsurface Weight"].default_value, q.inputs["Subsurface Scale"].default_value = .2, .002


def dress(ob, arm):
    """Armature, then 1.8 mm of thickness growing inward."""
    m = ob.modifiers.new("Follow_Skeleton", "ARMATURE")
    m.object, m.use_deform_preserve_volume = arm, True
    s = ob.modifiers.new("Skin_Thickness", "SOLIDIFY")
    s.thickness, s.offset, s.material_offset, s.material_offset_rim = THICK * MM, -1, 1, 1


def cutaway(M, ob, names, W):
    """Copy of the skin with the palm side removed along a clean line."""
    me = ob.data.copy()
    me.name = "Skin_Cutaway"
    c = bpy.data.objects.new("Skin_Cutaway", me)
    H.COLL["Skin"].objects.link(c)
    for g in ob.vertex_groups:
        c.vertex_groups.new(name=g.name)
    p = coords(me) / MM
    f = np.zeros(len(p))
    for i, b in enumerate(names):
        if b in BONES:
            f += W[:, i] * (local(M, b, p)[:, 0] - 1.0)
        else:
            f += W[:, i] * (p[:, 0] - R.PALM[0] - 1.0 - 3.0 * smooth(235, 290, p[:, 2]))
    bm = bmesh.new()
    bm.from_mesh(me)
    lay = bm.verts.layers.float.new("cut")
    for v in bm.verts:
        v[lay] = f[v.index]
        if abs(v[lay]) < .02:
            v[lay] = .02
    new = []
    for e in list(bm.edges):
        a, b = e.verts
        if a[lay] * b[lay] < 0:
            t = a[lay] / (a[lay] - b[lay])
            _, v = bmesh.utils.edge_split(e, a, t)
            v[lay] = 0
            new.append(v)
    s = set(new)
    for fc in list(bm.faces):
        k = [v for v in fc.verts if v in s]
        if len(k) == 2:
            try:
                bmesh.utils.face_split(fc, k[0], k[1])
            except ValueError:
                pass
        elif len(k) == 4:
            bmesh.ops.connect_verts(bm, verts=k)
    bmesh.ops.delete(bm, geom=[fc for fc in bm.faces if sum(v[lay] for v in fc.verts) > 0], context="FACES")
    # drop scraps
    seen, parts = set(), []
    for fc in bm.faces:
        if fc in seen:
            continue
        st, grp = [fc], []
        seen.add(fc)
        while st:
            x = st.pop()
            grp.append(x)
            for e in x.edges:
                for y in e.link_faces:
                    if y not in seen:
                        seen.add(y)
                        st.append(y)
        parts.append(grp)
    parts.sort(key=len)
    bmesh.ops.delete(bm, geom=[x for g in parts[:-1] for x in g], context="FACES")
    bm.verts.layers.float.remove(bm.verts.layers.float["cut"])
    bm.to_mesh(me)
    bm.free()
    H.OBJ["Skin_Cutaway"] = c
    return c


def stage_skin(M):
    M.pose(0)
    me = fit(M)
    me.transform(Matrix.Scale(MM, 4))
    me.materials.clear()
    ob = bpy.data.objects.new("Skin", me)
    me.name = "Skin"
    H.COLL["Skin"].objects.link(ob)
    H.OBJ["Skin"] = ob
    arm = rig(M)
    names, W = weights(ob, arm)
    print("SKIN verts", len(W), "without weight", int((W.sum(1) < 1e-4).sum()))
    attach(M, arm)
    m = ob.modifiers.new("Follow_Skeleton", "ARMATURE")
    m.object, m.use_deform_preserve_volume = arm, True
    inflate(M, ob)
    ob.modifiers.clear()
    s = ob.modifiers.new("s", "SUBSURF")                       # finer mesh, so creases can be real relief
    s.levels = FINAL_LEVELS
    bpy.context.view_layer.update()
    fine = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()), preserve_all_data_layers=True, depsgraph=bpy.context.evaluated_depsgraph_get())
    ob.modifiers.clear()
    ob.data = fine
    bpy.data.meshes.remove(me)
    fine.name = "Skin"
    W = np.zeros((len(fine.vertices), len(names)))
    for v in fine.vertices:
        for g in v.groups:
            W[v.index, g.group] = g.weight
    W /= np.maximum(W.sum(1), 1e-9)[:, None]
    a = fine.attributes.new("Rest", "FLOAT_VECTOR", "POINT")
    a.data.foreach_set("vector", coords(fine).astype(np.float32).ravel())
    materials()
    detail(M, ob, names, W)
    for x in ("Skin", "Skin"):
        fine.materials.append(H.MAT[x])
    fine.shade_smooth()
    c = cutaway(M, ob, names, W)
    c.data.materials[1] = H.MAT["Skin_Inside"]
    nails(M, ob)
    dress(ob, arm)
    dress(c, arm)
    c.hide_render = True
    print("SKIN fine verts", len(fine.vertices), "cutaway", len(c.data.vertices))


def report(M):
    """Pinch contact, and anything that shows through the skin, over the grip."""
    ob = H.OBJ["Skin"]
    me = ob.data
    polys = [tuple(p.vertices) for p in me.polygons]
    dig = owners(ob)
    out = {}
    for g in (0, .25, .5, .75, 1.0):
        M.pose(g)
        c = deformed(ob)
        w = {}
        for _, q, a, _d in outside(M, c, polys, 0.0):
            w[a] = max(w.get(a, -9), round(float(q), 2))
        reach = np.linalg.norm(c[c[:, 2] < 235][:, :2] - np.array(R.TOOL), axis=1).max()
        allr = np.linalg.norm(c[:, :2] - np.array(R.TOOL), axis=1).max()
        print(f"SKINCHECK grip {g}: pokes {w}  hand reach {reach:.2f}, with forearm {allr:.2f}, lowest {c[:, 2].min():.2f}")
        out[g] = c
    tips = tip_sets(ob)
    best = contact(deformed_at(M, ob, 1.0), tips, polys)
    print("PINCH gap", round(best[0], 3), "at from tool axis", [round(v, 2) for v in (best[1].x - R.TOOL[0], best[1].y - R.TOOL[1], best[1].z)], "from pad centre (deg)", best[2])
    M.pose(0)
    return best


def deformed_at(M, ob, g):
    M.pose(g)
    return deformed(ob)


def tip_sets(ob):
    names = [g.name for g in ob.vertex_groups]
    k = {f: names.index(f"{f}_3") for f in R.DIGITS}
    out = {f: np.zeros(len(ob.data.vertices), bool) for f in R.DIGITS}
    for v in ob.data.vertices:
        for g in v.groups:
            for f in R.DIGITS:
                if g.group == k[f] and g.weight > .6:
                    out[f][v.index] = True
    return out


def contact(c, tips, polys, a="Index", b="Thumb"):
    """Smallest signed gap between two fingertips' skin, and the middle of it."""
    best = (99,)
    for p, q in ((a, b), (b, a)):
        t = BVHTree.FromPolygons(c.tolist(), [f for f in polys if tips[p][list(f)].all()])
        for v in c[tips[q]]:
            v = Vector(v)
            h = t.find_nearest(v, 40)
            if h[0] is None:
                continue
            s = h[3] * (1 if (v - h[0]).dot(h[1]) >= 0 else -1)
            if s < best[0]:
                best = (s, (v + h[0]) / 2)
    ang = []
    if len(best) > 1:
        for f in (a, b):
            m = H.OBJ[f"{f}_3"].matrix_world
            q = m.inverted() @ (best[1] * MM) / MM
            ang.append((round(math.degrees(math.atan2(q.y, q.x))), round(q.z, 1)))
    return (*best, ang)


def solve(M):
    """Pinch angles that leave a 0.4 mm gap between the real skins, tried over a few thumb poses."""
    ob = H.OBJ["Skin"]
    polys = [tuple(p.vertices) for p in ob.data.polygons]
    tips = tip_sets(ob)
    P0 = {k: [list(q) for q in v] if k != "Thumb_turn" else list(v) for k, v in R.POSES.items()}
    for turn, t1 in ((0, 0),):
        x0, x1 = 0.0, 4.0
        f = {}
        for x in (x0, x1, None, None, None, None):
            if x is None:
                x = min(max(x1 + (x1 - x0) * (.4 - f[x1]) / ((f[x1] - f[x0]) or 1e-3), -25), 25)
                x0, x1 = x1, x
            q = {k: v for k, v in P0.items()}
            q["Index"] = [[a, b + d] for (a, b), d in zip(P0["Index"], (x * .5, x * .5, 0))]
            q["Thumb"] = [[P0["Thumb"][0][0], P0["Thumb"][0][1] + t1], *P0["Thumb"][1:]]
            q["Thumb_turn"] = [P0["Thumb_turn"][0], P0["Thumb_turn"][1] + turn]
            R.POSES.update(q)
            b = contact(deformed_at(M, ob, 1.0), tips, polys)
            f[x] = b[0]
            if abs(b[0] - .4) < .05:
                break
        o = b[1] - Vector((*R.PALM, 0)) if len(b) > 1 else 0
        print("SOLVE turn", turn, "thumb", t1, "index +", round(x, 3), "gap", round(b[0], 3), "PINCH", [round(v, 2) for v in o], "pads", b[2])
    R.POSES.update(P0)
    M.pose(0)
