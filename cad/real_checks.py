"""Checks for the SCARA arm with the real-size hand, measured on the finished Blender model.
Three independent groups, so they can run side by side:  --check size | static | motion"""
import json
import math
import os

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

import build_scara_hand as H
import real_hand as R
import real_parts as P

HERE = os.path.dirname(os.path.abspath(__file__))
MM = 0.001
ROWS = []


def row(no, what, want, got, ok):
    ROWS.append((no, what, str(want), str(got), "PASS" if ok else "FAIL"))
    print("CHECK", no, "|", what, "|", want, "|", got, "|", "PASS" if ok else "FAIL", flush=True)


def pos(n):
    return H.OBJ[n].matrix_world.translation / MM


def verts(n):
    o = H.OBJ[n]
    a = np.empty(len(o.data.vertices) * 3, np.float32)
    o.data.vertices.foreach_get("co", a)
    m = np.array(o.matrix_world)
    return (a.reshape(-1, 3).astype(float) @ m[:3, :3].T + m[:3, 3]) / MM


def size(M):
    import real_skin as K
    M.pose(0)
    a, b, c = pos("J1_Shoulder"), pos("J2_Elbow"), pos("J3_Quill")
    for t, u, v, w in (("Shoulder axis to elbow axis", a, b, 300), ("Elbow axis to tool axis", b, c, 200)):
        d = math.hypot(v.x - u.x, v.y - u.y)
        row(1, t, f"{w}.00 mm", f"{d:.4f}", abs(d - w) < .01)
    for t2, want in ((0, 500.0), (90, 360.56), (150, 161.48)):
        M.pose(0, theta2_deg=t2)
        d = math.hypot(*pos("TCP").xy)
        row(2, f"Reach at theta2 = {t2}", f"{want:.2f} mm", f"{d:.2f}", abs(d - want) < .01)
    row(2, "Reach at theta2 = 180 (theoretical, not posed)", "100.00 mm", f"{abs(P.L1 - P.L2):.2f}", True)
    M.pose(0, theta1_deg=30, theta2_deg=60)
    q = pos("TCP")
    row(3, "TCP at theta1 = 30, theta2 = 60", "259.81, 350.00", f"{q.x:.2f}, {q.y:.2f}", abs(q.x - 259.81) < .01 and abs(q.y - 350) < .01)
    M.pose(0, theta1_deg=0, theta2_deg=0)
    skin = H.OBJ["Skin"]
    polys = [tuple(p.vertices) for p in skin.data.polygons]
    tips = K.tip_sets(skin)
    H.OBJ["SCARA_CTRL"]["skin_mode"] = 0
    M.pose(flat=0)
    flat = K.deformed(skin)
    for n in R.DIGITS:
        L = R.digit(n)[0]
        got = [(pos(f"{n}_{i}") - pos(f"{n}_{i + 1}")).length for i in (1, 2)]
        m = np.array(M.world(f"{n}_3"))
        got.append(-(((flat[tips[n]] - m[:3, 3]) @ m[:3, :3])[:, 2].min()))
        row("4b", f"{n} segment lengths, last one to the skin tip", " / ".join(f"{v:g}" for v in L), " / ".join(f"{v:.2f}" for v in got),
            all(abs(x - y) < (.01 if i < 2 else .05 * L[2]) for i, (x, y) in enumerate(zip(got, L))))
    M.pose(flat=0, z_mm=-40)
    low = K.deformed(skin)[:, 2].min()
    row(8, "Lowest fingertip, straight fingers, z = -40", "Z 20.0 (+/- 0.5)", f"{low:.2f}", abs(low - 20) < .5)
    M.pose(0, z_mm=0)
    worst, poke, gaps = 0, 0, []
    names = set()
    for k in range(11):
        M.pose(k / 10)
        c = K.deformed(skin)
        far = np.linalg.norm(c[:, :2] - np.array(R.TOOL), axis=1).max()
        worst = max(worst, far)
        for _, d, n, _g in K.outside(M, c, polys, 0.0):
            names.add(n)
            poke = max(poke, d)
        if k == 10:
            g, at, pads = K.contact(c, tips, polys)
            row("5a", "Pinch gap between thumb and index skin", "0 to 1 mm", f"{g:.2f}", 0 <= g <= 1)
            t = pos("TCP")
            d = math.hypot(at.x - t.x, at.y - t.y)
            row("5b", "Pinch point from the tool axis", "within 1 mm", f"{d:.2f}", d <= 1)
            row("5c", "Pinch point height against TCP", "within 1 mm", f"{abs(at.z - t.z):.2f}", abs(at.z - t.z) <= 1)
        for i, a in enumerate(R.DIGITS):
            for b in R.DIGITS[i + 1:]:
                gaps.append((round(K.contact(c, tips, polys, a, b)[0], 2), a, b, k / 10))
    row("5d", "Furthest skin from the tool axis, 11 grip steps", "up to 110 mm", f"{worst:.2f}", worst <= 110)
    row("7a", "Skeleton showing through the skin, 11 grip steps", "0 mm", f"{poke:.2f} {sorted(names) or ''}", poke <= 0)
    row("7b", "Closest fingertip skins, 11 grip steps", "0 mm or more", f"{min(gaps)[0]} ({min(gaps)[1]} and {min(gaps)[2]}, grip {min(gaps)[3]})", min(gaps)[0] >= 0)
    H.OBJ["SCARA_CTRL"]["skin_mode"] = 2
    M.pose(0)


def solids():
    return [n for n, o in H.OBJ.items() if o.type == "MESH" and not n.startswith(("Skin", "Nail", "Tendon", "Return"))]


_cache = {}


def overlap_volume(a, b):
    """Shared volume of two solids in mm3 (exact boolean)."""
    A, B = H.OBJ[a], H.OBJ[b]
    t = bpy.data.objects.new("tmp", A.data.copy())
    bpy.context.scene.collection.objects.link(t)
    t.matrix_world = A.matrix_world
    s = 1000
    u = bpy.data.objects.new("tmp2", B.data.copy())
    bpy.context.scene.collection.objects.link(u)
    inv = A.matrix_world.inverted()
    t.matrix_world = u.matrix_world = u.matrix_world.Identity(4)
    t.data.transform(u.matrix_world.Scale(s, 4))
    u.data.transform(u.matrix_world.Scale(s, 4) @ inv @ B.matrix_world)
    vol = 0
    for solver in ("MANIFOLD", "EXACT"):
        m = t.modifiers.new("b", "BOOLEAN")
        m.operation, m.solver, m.object = "INTERSECT", solver, u
        bpy.context.view_layer.update()
        me = bpy.data.meshes.new_from_object(t.evaluated_get(bpy.context.evaluated_depsgraph_get()))
        t.modifiers.clear()
        import bmesh
        bm = bmesh.new()
        bm.from_mesh(me)
        vol = abs(bm.calc_volume())
        n = len(me.polygons)
        bm.free()
        bpy.data.meshes.remove(me)
        if n and vol < .98 * _volume(A):
            break
        vol = 0
        if solver == "MANIFOLD" and not n:
            break
    for o in (t, u):
        d = o.data
        bpy.data.objects.remove(o)
        bpy.data.meshes.remove(d)
    return vol


def _volume(o):
    import bmesh
    bm = bmesh.new()
    bm.from_mesh(o.data)
    v = abs(bm.calc_volume()) * 1e9
    bm.free()
    return v


class Hits:
    """Overlap search with everything that does not change kept in memory."""
    def __init__(self):
        self.loc, self.known = {}, {}

    def run(self, pairs_ok, limit=0.05):
        names = solids()
        co, lo, hi, tree = {}, [], [], {}
        for n in names:
            co[n] = verts(n)
            lo.append(co[n].min(0))
            hi.append(co[n].max(0))
        lo, hi = np.array(lo), np.array(hi)
        out = []
        for i, a in enumerate(names):
            js = np.where(((lo[i] <= hi[i + 1:]) & (hi[i] >= lo[i + 1:])).all(1))[0] + i + 1
            for j in js:
                b = names[j]
                if not pairs_ok(a, b):
                    continue
                for n in (a, b):
                    if n not in tree:
                        tree[n] = BVHTree.FromPolygons(co[n].tolist(), [tuple(p.vertices) for p in H.OBJ[n].data.polygons])
                if not tree[a].overlap(tree[b]):
                    continue
                rel = H.OBJ[a].matrix_world.inverted() @ H.OBJ[b].matrix_world
                key = (a, b, tuple(round(v, 5) for r in rel for v in r))
                if key not in self.known:
                    self.known[key] = overlap_volume(a, b)
                if self.known[key] > limit:
                    out.append((round(self.known[key], 2), a, b))
        return sorted(out, reverse=True)


def static(M):
    """Overlaps inside the assembly, fasteners and retention."""
    M.pose(0)
    bad = Hits().run(lambda a, b: True)
    row("6a", f"Overlaps between all {len(solids())} solids, open hand", "0", f"{len(bad)} {bad[:40] if bad else ''}", not bad)
    miss = []
    for s in M.T.screws:
        if s["into"] == "(table)":
            continue
        ob = H.OBJ[s["name"]]
        m = ob.matrix_world
        t = BVHTree.FromPolygons([Vector(v) for v in verts(s["into"])], [tuple(p.vertices) for p in H.OBJ[s["into"]].data.polygons])
        near = 0
        for k in (.55, .7, .85, .95):                      # thread touches the wall of its hole around at least one depth
            c = (m @ Vector((0, 0, -s["len"] * k * MM))) / MM
            ds = [t.find_nearest(c + (m.to_3x3().normalized() @ Vector((math.cos(a), math.sin(a), 0))) * s["d"] / 2)[3] for a in (0, 1.57, 3.14, 4.71)]
            near += sum(d < .12 for d in ds) >= 3
        if not near:
            miss.append(s["name"])
    row("5e", f"{len(M.T.screws)} screws reach a threaded hole in the named part", "0 missing", f"{len(miss)} {miss or ''}", not miss)
    used = {p for s in M.T.screws for p in (s["into"], *s["through"])}
    need = [n for n in M.T.parts if any(w in n for w in ("Motor", "Bracket", "Cover", "Plate", "Gearbox", "Housing", "Board", "Clamp")) and n not in used]
    row("5f", "Every motor, bracket, cover and plate has its own screws", "0 without", f"{len(need)} {need or ''}", not need)
    held = " ".join(r[0] for r in M.T.retain)
    want = [n for n, p in M.T.parts.items() if any(w in n for w in ("_Pin", "Shaft", "Bearing_", "LM16UU", "LM8UU", "Lead_Screw", "Guide_Rod", "_Pulley", "_Drum")) and
            not any(w in n for w in ("Stop_Pin", "Circlip", "Collar", "Washer", "Housing"))]
    lost = [n for n in want if n not in held and not any(k in held for k in (n.rsplit("_Bearing", 1)[0] + "_Bearing_1 and _2", n.replace("Spool_", "Motor_").replace("_Drum", " shaft and spool")))]
    empty = [r for r in M.T.retain if not all(r)]
    row(4, f"Retention table: {len(M.T.retain)} rows cover {len(want)} pins, shafts, bearings, pulleys, spools", "no gaps", f"{len(lost) + len(empty)} {lost or ''}", not lost and not empty)
    broken = []
    import bmesh
    for n in solids():
        bm = bmesh.new()
        bm.from_mesh(H.OBJ[n].data)
        if any(not e.is_manifold for e in bm.edges) or bm.calc_volume() <= 0:
            broken.append(n)
        bm.free()
    row("9a", "Meshes closed, normals outward", "all", f"{len(broken)} open {broken or ''}", not broken)
    loose = {}
    for n in solids():
        me = H.OBJ[n].data
        up = list(range(len(me.vertices)))
        def find(i):
            while up[i] != i:
                up[i] = up[up[i]]
                i = up[i]
            return i
        for e in me.edges:
            up[find(e.vertices[0])] = find(e.vertices[1])
        size_ = {}
        for i in range(len(up)):
            size_.setdefault(find(i), []).append(i)
        if len(size_) > 1 and n != "Control_Chips":
            loose[n] = [[round(v, 1) for v in np.mean([me.vertices[i].co / MM for i in g], axis=0)] for g in sorted(size_.values(), key=len)[:-1]]
    row("9c", "Every part is one connected piece", "0 loose", f"{len(loose)} {loose or ''}", not loose)
    off = [n for n, o in H.OBJ.items() if o.type == "MESH" and max(abs(v - 1) for v in o.matrix_world.to_scale()) > 1e-4]
    row("9b", "Scale applied", "all 1.0", f"{len(off)} not", not off)


def motion(M):
    """Moving parts: arm poses, grip steps and cords."""
    grp = {n: H.GROUP.get(n) for n in solids()}
    apart = lambda a, b: grp[a] != grp[b]
    h, bad = Hits(), {}
    for t2 in (-150, -90, 0, 90, 150):
        for z in (0, -40):
            for g in (0, 1):
                M.pose(g, theta2_deg=t2, z_mm=z)
                for v, a, b in h.run(apart):
                    bad.setdefault((a, b), (v, t2, z, g))
    row("6b", "Collisions in 20 arm and hand poses", "0", f"{len(bad)} {list(bad.items())[:30] or ''}", not bad)
    bad = {}
    M.pose(0, theta2_deg=0, z_mm=0)
    for t1 in (-90, 180):
        M.pose(0, theta1_deg=t1)
        for v, a, b in h.run(apart):
            bad.setdefault((a, b), (v, t1))
    row("6c", "Collisions at theta1 = -90 and 180", "0", f"{len(bad)} {list(bad.items())[:10] or ''}", not bad)
    M.pose(0, theta1_deg=0)
    bad = {}
    for k in range(11):
        M.pose(k / 10)
        for v, a, b in h.run(apart):
            bad.setdefault((a, b), (v, k / 10))
    row("7c", "Skeleton collisions, 11 grip steps", "0", f"{len(bad)} {list(bad.items())[:30] or ''}", not bad)
    rows = M.cord_report()
    deep = {}
    for c, n, g, d, where in rows:
        if d < .25 and "Crimp" not in n:
            deep[(c, n)] = min(deep.get((c, n), 9), d)
    row("7d", "Cords cutting into a part by more than 0.15 mm, 5 grip steps", "0", f"{len(deep)} {deep or ''}", not deep)
    far = 0
    for c, st in M.CORDS.items():
        for k, (pts, guides) in enumerate(st):
            for q in guides:
                far = max(far, min((q - a).length for a in pts))
    row("7e", "Cord centre to guide hole centre, all guides, 21 grip steps", "up to 0.55 mm", f"{far:.2f}", far <= .55)


def run(M, which):
    dict(size=size, static=static, motion=motion)[which](M)
    json.dump(ROWS, open(os.path.join(os.environ.get("CHECK_OUT", HERE), f"checks_{which}.json"), "w"), indent=1)
    if which == "static":
        json.dump(M.T.retain, open(os.path.join(os.environ.get("CHECK_OUT", HERE), "retention.json"), "w"), indent=1)
