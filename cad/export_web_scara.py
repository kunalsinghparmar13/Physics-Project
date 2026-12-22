"""Writes the SCARA with the servo hand for the browser simulation (web/scara_hand.bin and .json).

    Blender -b --factory-startup --disable-autoexec FILE.blend --python cad/export_web_scara.py

FILE.blend is scara_servo_hand.blend. It is only read, never saved. Every finger is stored over the
file's own grip slider (0 open, 1 pinch), so the page can move each finger by itself.
"""
import itertools
import json
import os

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "web")
STEPS, FINGERS = 40, ("Thumb", "Index", "Middle", "Ring", "Little")
O, C = bpy.data.objects, bpy.data.objects["SCARA_CTRL"]
C.animation_data_clear()


def pose(t1=0., t2=0., grip=0.):
    for k, v in dict(theta1_deg=t1, theta2_deg=t2, z_mm=0., grip=grip, straight=0., explode=0.).items():
        C[k] = float(v)
    C["cover"] = 1
    C.update_tag()
    bpy.context.view_layer.update()


def world(o):
    return np.array(o.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world)


pose()
studio = set(bpy.data.collections["Studio"].objects)
meshes = [o for o in O if o.type == "MESH" and o not in studio]
nodes = []
for o in meshes:
    up, e = [], o.parent
    while e:
        up.append(e)
        e = e.parent
    nodes += [e for e in reversed(up) if e not in nodes]
assert all(n.type == "EMPTY" for n in nodes)

local = {n.name: [] for n in nodes}
for k in range(STEPS + 1):
    pose(grip=k / STEPS)
    W = {n.name: world(n) for n in nodes}
    for n in nodes:
        local[n.name].append((np.linalg.inv(W[n.parent.name]) if n.parent else np.eye(4)) @ W[n.name])
info = dict(steps=STEPS, nodes=[], draws=[], check=[])
for n in nodes:
    m = np.array(local[n.name])
    m = m if np.ptp(m, 0).max() > 1e-6 else m[:1]
    f = n.name.split("_")[0]
    assert len(m) == 1 or f in FINGERS, n.name
    info["nodes"].append(dict(name=n.name, parent=nodes.index(n.parent) if n.parent else -1, finger=FINGERS.index(f) if f in FINGERS else -1, m=np.round(m.transpose(0, 2, 1).reshape(len(m), 16), 6).tolist()))

# fingers at different grips must not run through each other
pose()
local_mesh = {}
dg = bpy.context.evaluated_depsgraph_get()
for o in meshes:
    f = next((x for x in FINGERS if o.parent.name.startswith(x + "_")), None)
    if f:
        local_mesh.setdefault(f, []).append(o)
trees = {}
for k in range(0, STEPS + 1, 5):
    pose(grip=k / STEPS)
    dg = bpy.context.evaluated_depsgraph_get()
    for f, obs in local_mesh.items():
        V, F = [], []
        for o in obs:
            e = o.evaluated_get(dg)
            me, m = e.to_mesh(), np.array(e.matrix_world)
            v = np.array([p.co for p in me.vertices]) @ m[:3, :3].T + m[:3, 3]
            F += [[i + len(V) for i in p.vertices] for p in me.polygons]
            V += v.tolist()
        trees[f, k] = BVHTree.FromPolygons(V, F)
bad = [(a, i, b, j) for a, b in itertools.combinations(FINGERS, 2) for i in range(0, STEPS + 1, 5) for j in range(0, STEPS + 1, 5) if trees[a, i].overlap(trees[b, j])]
print("MIX", len(list(itertools.combinations(FINGERS, 2))) * 81, "finger pairs, crossing:", len(bad), sorted({(a, i / STEPS, b, j / STEPS) for a, i, b, j in bad})[:60])

pose()
dg = bpy.context.evaluated_depsgraph_get()
blob, off, groups = [], 0, {}


def put(a):
    global off
    b = a.tobytes()
    blob.append(b)
    off += len(b)
    return off - len(b)


for o in meshes:
    me = o.evaluated_get(dg).to_mesh()
    me.calc_loop_triangles()
    m = np.linalg.inv(world(o.parent)) @ world(o)
    nt = len(me.loop_triangles)
    v, vi, sn, mi = np.empty(len(me.vertices) * 3, np.float32), np.empty(nt * 3, np.int32), np.empty(nt * 9, np.float32), np.empty(nt, np.int32)
    me.vertices.foreach_get("co", v)
    me.loop_triangles.foreach_get("vertices", vi)
    me.loop_triangles.foreach_get("split_normals", sn)
    me.loop_triangles.foreach_get("material_index", mi)
    P, N = v.reshape(-1, 3)[vi] @ m[:3, :3].T + m[:3, 3], sn.reshape(-1, 3) @ m[:3, :3].T
    for s in np.unique(mi):
        p = next(x for x in o.material_slots[s].material.node_tree.nodes if x.type == "BSDF_PRINCIPLED")
        key = (nodes.index(o.parent), tuple(round(x, 4) for x in p.inputs["Base Color"].default_value[:3]), round(p.inputs["Metallic"].default_value, 2), o.name.startswith("Hand_Cover"))
        pick = np.repeat(mi == s, 3)
        groups.setdefault(key, []).append((P[pick], N[pick]))
for (node, col, metal, cover), parts in groups.items():
    P, N = np.concatenate([p for p, _ in parts]), np.concatenate([n for _, n in parts])
    rec = np.zeros(len(P), dtype=[("p", "<f4", 3), ("n", "i1", 4)])
    rec["p"], rec["n"][:, :3] = np.round(P, 6), np.clip(np.round(N * 127), -127, 127)
    u, inv = np.unique(rec, return_inverse=True)
    info["draws"].append(dict(node=node, color=col, metal=metal, cover=cover, verts=put(u), index=put(inv.astype(np.uint32)), count=len(inv), n=len(u)))
for t1, t2, g in ((0, 0, 0), (30, 60, 1), (-90, 150, .5), (180, -150, .33)):
    pose(t1, t2, g)
    info["check"].append(dict(t1=t1, t2=t2, g=g, at={n: np.round(world(O[n]).T.ravel(), 6).tolist() for n in ("TCP", "Index_Tip_J", "Thumb_Tip_J", "Little_Tip_J", "Middle_Rod_J")}))
info["tcp"] = [round(float(v), 6) for v in (np.linalg.inv(world(O["J3_Quill"])) @ world(O["TCP"]))[:3, 3]]
os.makedirs(OUT, exist_ok=True)
open(os.path.join(OUT, "scara_hand.bin"), "wb").write(b"".join(blob))
json.dump(info, open(os.path.join(OUT, "scara_hand.json"), "w"), separators=(",", ":"))
print("WEB", len(meshes), "parts", len(nodes), "nodes", len(info["draws"]), "draws", sum(d["count"] for d in info["draws"]) // 3, "triangles", round(off / 1e6, 1), "MB")
