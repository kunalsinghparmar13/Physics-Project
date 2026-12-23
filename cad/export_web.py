"""Writes the robot arm for the browser simulation (web/robot_arm.bin and .json).

    Blender -b --factory-startup --python cad/export_web.py [-- --dump DIR]

Every finger gets its own bend value c: 0 straight, 0.15 the open hand, 0.6 the pinch, 1 a fist.
The thumb goes 0.15 open to 0.6 pinch, and the other way to 0: folded over the closed fingers.
--dump writes finger mixes for:  python cad/robot_arm_checks.py DIR grip
"""
import itertools
import json
import math
import os
import sys

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_robot_arm as B            # noqa: E402

M, H, R = B.M, B.H, B.R
OUT = os.path.join(os.path.dirname(HERE), "web")
os.makedirs(OUT, exist_ok=True)
STEPS, KNOTS = 40, (0, .15, .6, 1)
FIST = {"Index": (72, 80, 32), "Middle": (74, 82, 40), "Ring": (74, 82, 42), "Little": (74, 80, 42)}
# turn and three bends of the thumb: folded over a fist, and half way there (first across, then down, so it clears the fingers)
FOLD, ACROSS = (120, 0, 50, 80), (115, 0, 0, 0)
FINGERS = ("Thumb", "Index", "Middle", "Ring", "Little")
C5 = dict.fromkeys(FINGERS, .15)                         # current bend of every finger


def bend(j, c):
    """Joint angle in degrees at bend value c (same meaning as bend() in build_scara_real_hand.py)."""
    n, _, i = j.rpartition("_")
    if n == "Thumb":
        a, b = R.POSES["Thumb_turn"] if i == "Base" else R.POSES["Thumb"][int(i) - 1]
        k = 0 if i == "Base" else int(i)
        v = float(np.interp(c, (0, .075, .15, .6, 1), (FOLD[k], ACROSS[k], a, b, b)))
        return v - (R.THUMB["zero"] if i == "1" else 0)
    a, b = R.POSES[n][int(i) - 1]
    return float(np.interp(c, KNOTS, (0, a, b, FIST[n][int(i) - 1])))


def set_fingers(**k):
    C5.update(k)
    for j in M.JOINTS:
        v = math.radians(bend(j, C5[j.split("_")[0]]))
        H.OBJ[j].rotation_euler = (0, 0, v) if j == "Thumb_Base" else (0, -v, 0)
    bpy.context.view_layer.update()


def set_arm(**k):
    for q, j in B.JOINT.items():
        e = [0, 0, 0]
        e[B.A.AXIS[j]] = B.SIGN[q] * math.radians(k.get(q, 0))
        H.OBJ[j].rotation_euler = e
    bpy.context.view_layer.update()


M.STEPS, M.bend, B.rig = STEPS, bend, lambda: None
B.build()
O = bpy.data.objects
set_fingers()


def chain(o):
    while o and o.type != "EMPTY":
        o = o.parent
    return o


meshes = [o for o in H.OBJ.values() if o.type == "MESH"]
COVERS = set(B.covers())
if "--dump" in sys.argv:
    folder = sys.argv[sys.argv.index("--dump") + 1]
    os.makedirs(folder, exist_ok=True)
    obs = [o for o in meshes if o.name not in M.CORDS]
    d, out = {}, {}
    for o in obs:
        me = o.data
        if me.name + "|v" not in d:
            me.calc_loop_triangles()
            v, f = np.empty(len(me.vertices) * 3), np.empty(len(me.loop_triangles) * 3, int)
            me.vertices.foreach_get("co", v)
            me.loop_triangles.foreach_get("vertices", f)
            d[me.name + "|v"], d[me.name + "|f"] = v.reshape(-1, 3), f.reshape(-1, 3)
    # rule used by the page: the index finger curls past the pinch only while the thumb is at 0.40 or less
    mixes = [(t, i, m, m, m) for t, i, m in itertools.product((.15, .3, .4), (0, .6, .8, 1), (0, 1))]
    mixes += [(t, i, 1 - i, 1, 0) for t, i in itertools.product((.4, .45, .5, .55, .6), (0, .15, .3, .45, .6))]
    mixes += [(.4, i, m, m, m) for i, m in itertools.product((.65, .7, .9), (.3, .6))] + [(.15, 0, 1, 0, 1), (.15, 1, 0, 1, 0), (.3, .3, 1, .3, 1)]
    # the thumb folds only while all four fingers are at 0.97 or more
    mixes += [(t, *f) for t in (0, .0125, .025, .0375, .05, .0625, .075, .1, .125) for f in ((1,) * 4, (.97,) * 4, (.97, 1, .97, 1), (1, .97, 1, .97))]
    for mix in mixes:
        set_fingers(**dict(zip(FINGERS, mix)))
        out["grip " + " ".join(f"{v:g}" for v in mix)] = {o.name: [list(r) for r in o.matrix_world] for o in obs}
    np.savez(os.path.join(folder, "mesh.npz"), **d)
    T = M.T
    json.dump(dict(poses=out, sliders={}, mesh={o.name: o.data.name for o in obs}, parts={p["name"]: [p["frame"], p.get("coll", "")] for p in T.parts.values()},
                   screws=[(s["name"], s["into"], list(s["through"]), s["frame"]) for s in T.screws], retain=T.retain), open(os.path.join(folder, "poses.json"), "w"))
    print("DUMP", len(out), "mixes")
    sys.exit()
nodes = []
for o in meshes:
    e, up = chain(o), []
    while e:
        up.append(e)
        e = e.parent
    nodes += [e for e in reversed(up) if e not in nodes]
euler, finger = {n.name: [] for n in nodes}, {}
for k in range(STEPS + 1):
    set_fingers(**dict.fromkeys(FINGERS, k / STEPS))
    for n in nodes:
        euler[n.name].append(list(n.rotation_euler))
for n in nodes:
    f = n.name.replace("Spool_", "").split("_")[0]
    if f in FINGERS:
        finger[n.name] = FINGERS.index(f)
for n, row in R.ROWS.items():                            # drums wind in the cord length their finger needs
    L = np.array([M.length(s[0]) for s in M.CORDS[f"Tendon_{n}"]])
    zero = np.interp(.15 * STEPS, np.arange(STEPS + 1), L)
    euler[f"Spool_{n}"] = [[-row[3] * (zero - v) / (R.SPOOL_R + R.CORD_D / 2), 0, 0] for v in L]
set_fingers(**dict.fromkeys(FINGERS, .15))
info = {"nodes": [], "draws": [], "cords": [], "steps": STEPS, "check": []}
for n in nodes:
    e = np.array(euler[n.name])
    assert np.allclose(np.array(n.matrix_parent_inverse), np.eye(4), atol=1e-6), n.name
    info["nodes"].append(dict(name=n.name, finger=finger.get(n.name, -1), parent=nodes.index(n.parent) if n.parent else -1, loc=[round(v, 7) for v in n.location], rot=np.round(e if np.ptp(e, 0).max() > 1e-6 else e[:1], 5).tolist()))
blob, off = [], 0


def put(a):
    global off
    b = a.tobytes()
    b += b"\0" * (-len(b) % 4)
    blob.append(b)
    off += len(b)
    return off - len(b)


def look(o):
    p = next(x for x in o.data.materials[0].node_tree.nodes if x.type == "BSDF_PRINCIPLED")
    return [round(v, 4) for v in p.inputs["Base Color"].default_value[:3]], round(p.inputs["Metallic"].default_value, 2)


groups = {}
for o in meshes:
    col, metal = look(o)
    node = chain(o)
    keys = o.data.shape_keys
    if keys:                                             # tendons: one shape per grip step
        me = o.data
        me.calc_loop_triangles()
        idx = np.empty(len(me.loop_triangles) * 3, np.int32)
        me.loop_triangles.foreach_get("vertices", idx)
        sh = np.empty((STEPS + 1, len(me.vertices) * 3), np.float32)
        for i, kb in enumerate(keys.key_blocks):
            kb.data.foreach_get("co", sh[i])
        assert np.allclose(np.array(o.matrix_local), np.eye(4), atol=1e-6)
        info["cords"].append(dict(finger=FINGERS.index(o.name.split("_")[1]), node=nodes.index(node), color=col, metal=metal, verts=len(me.vertices), shapes=put(sh), index=put(idx.astype(np.uint16)), count=len(idx)))
        continue
    cover = o.name in COVERS
    groups.setdefault((nodes.index(node), tuple(col), metal, cover), []).append(o)
for (node, col, metal, cover), obs in groups.items():
    P, N = [], []
    inv = np.array(nodes[node].matrix_world.inverted())
    for o in obs:
        me, m = o.data, inv @ np.array(o.matrix_world)
        me.calc_loop_triangles()
        nt = len(me.loop_triangles)
        v = np.empty(len(me.vertices) * 3, np.float32)
        me.vertices.foreach_get("co", v)
        vi = np.empty(nt * 3, np.int32)
        me.loop_triangles.foreach_get("vertices", vi)
        sn = np.empty(nt * 9, np.float32)
        me.loop_triangles.foreach_get("split_normals", sn)
        P.append((v.reshape(-1, 3)[vi] @ m[:3, :3].T + m[:3, 3]).astype(np.float32))
        N.append(sn.reshape(-1, 3) @ m[:3, :3].T)
    P, N = np.concatenate(P), np.concatenate(N)
    N = np.clip(np.round(N * 127), -127, 127).astype(np.int8)
    rec = np.zeros(len(P), dtype=[("p", "<f4", 3), ("n", "i1", 4)])
    rec["p"], rec["n"][:, :3] = np.round(P, 6), N
    u, inverse = np.unique(rec, return_inverse=True)
    info["draws"].append(dict(node=node, color=col, metal=metal, cover=cover, verts=put(u), index=put(inverse.astype(np.uint32)), count=len(inverse), n=len(u)))
for p, f in ((dict(), (.15,) * 5), (dict(j1_deg=35, j2_deg=30, j3_deg=-3, j5_deg=45), (.6,) * 5), (dict(j1_deg=-20, j2_deg=-5, j3_deg=10, j4_deg=90, j5_deg=60), (.2, .9, .4, 1, 0))):
    set_arm(**p)
    set_fingers(**dict(zip(FINGERS, f)))
    info["check"].append(dict(set=p, fingers=f, at={n: [round(v, 6) for r in O[n].matrix_world for v in r] for n in ("J5_Wrist", "Index_3", "Middle_3", "Thumb_3", "Little_3")}))
open(os.path.join(OUT, "robot_arm.bin"), "wb").write(b"".join(blob))
json.dump(info, open(os.path.join(OUT, "robot_arm.json"), "w"), separators=(",", ":"))
print("WEB", len(nodes), "nodes", len(info["draws"]), "draws", len(info["cords"]), "cords", sum(d["count"] for d in info["draws"]) // 3, "triangles", round(off / 1e6, 1), "MB")
