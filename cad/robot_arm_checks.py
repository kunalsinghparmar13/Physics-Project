"""Checks of the five-axis arm on solids and positions dumped from the Blender rig.

    Blender -b --factory-startup --python cad/build_robot_arm.py -- --dump DIR
    python cad/robot_arm_checks.py DIR size|static|grip|near|demo1|demo2      (needs numpy, scipy, manifold3d)
"""
import json
import math
import os
import sys

import manifold3d as m3
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import robot_arm_parts as A   # noqa: E402

DIR, GROUP = sys.argv[1], sys.argv[2]
D, J = np.load(os.path.join(DIR, "mesh.npz")), json.load(open(os.path.join(DIR, "poses.json")))
SCREWS = {s[0]: [s[1], *s[2]] for s in J["screws"]}
ROWS, OPEN_MESH = [], set()
_solid = {}


def weld(v, f, t=1e-3):
    p = cKDTree(v).query_pairs(t, output_type="ndarray")
    n, lab = connected_components(coo_matrix((np.ones(len(p)), (p[:, 0], p[:, 1])), shape=(len(v),) * 2), directed=False)
    w = np.zeros((n, 3))
    w[lab] = v
    f = lab[f]
    return w, f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]


def solid(mesh):
    if mesh not in _solid:
        v, f = weld(D[mesh + "|v"] * 1000, D[mesh + "|f"])
        up = np.arange(len(v))
        for _ in range(60):                                       # connected pieces by label spreading
            a = np.minimum.reduce([up[f[:, 0]], up[f[:, 1]], up[f[:, 2]]])
            new = up.copy()
            for i in range(3):
                np.minimum.at(new, f[:, i], a)
            new = new[new]
            if (new == up).all():
                break
            up = new
        parts = []
        for c in np.unique(up[f[:, 0]]):
            ids, inv = np.unique(f[up[f[:, 0]] == c], return_inverse=True)
            try:
                parts.append(m3.Manifold(m3.Mesh(v[ids].astype(np.float32), inv.reshape(-1, 3).astype(np.uint32))))
            except Exception:
                OPEN_MESH.add(mesh)
        _solid[mesh] = m3.Manifold.batch_boolean(parts, m3.OpType.Add) if parts else m3.Manifold()
    return _solid[mesh]


def at(n, pose):
    A = np.array(J["poses"][pose][n])[:3].copy()
    A[:, 3] *= 1000
    return solid(J["mesh"][n]).transform(A)


def row(k, what, want, got, ok):
    ROWS.append(dict(check=k, what=what, expected=want, measured=got, result="PASS" if ok else "FAIL"))
    print("CHECK", k, "|", what, "|", want, "|", got, "|", "PASS" if ok else "FAIL")


def pairs(pose, A, B, same=False):
    S = {n: at(n, pose) for n in set(A) | set(B)}
    box = {n: np.array(s.bounding_box()) for n, s in S.items()}
    out = {}
    for i, a in enumerate(A):
        for b in (A[i + 1:] if same else B):
            p, q = box[a], box[b]
            if a != b and (p[:3] < q[3:]).all() and (q[:3] < p[3:]).all():
                v = (S[a] ^ S[b]).volume()
                if v > .3:
                    out[a, b] = v
    return out


def pos(n, pose):
    return np.array(J["poses"][pose][n])[:3, 3] * 1000


def designed(a, b):
    """Screw threads in the part they are screwed into, and the hand's own M3 screws in their finger holes."""
    return b in SCREWS.get(a, ()) or a in SCREWS.get(b, ())


FR = {n: J["parts"][n][0] if n in J["parts"] else next(s[3] for s in J["screws"] if s[0] == n) for n in J["mesh"]}
HAND = [n for n in FR if FR[n] not in A.FRAMES]
if GROUP == "size":
    a, b, c = (pos(n, "home") for n in ("J2_Shoulder", "J3_Elbow", "J5_Wrist"))
    row("1", "Shoulder to elbow", f"{A.UPPER:g} mm", f"{np.linalg.norm(b - a):.4f}", abs(np.linalg.norm(b - a) - A.UPPER) < .01)
    row("1", "Elbow to wrist", f"{A.FORE:g} mm", f"{np.linalg.norm(c - b):.4f}", abs(np.linalg.norm(c - b) - A.FORE) < .01)
    worst = 0
    for n, k in J["sliders"].items():                            # wrist position worked out by hand formula
        q1, q2, q3 = (math.radians(k.get(x, 0)) for x in ("j1_deg", "j2_deg", "j3_deg"))
        x = A.UPPER * math.sin(q2) + A.FORE * math.cos(q2 + q3)
        w = np.array([x * math.cos(q1), x * math.sin(q1), A.Z2 + A.UPPER * math.cos(q2) - A.FORE * math.sin(q2 + q3)])
        worst = max(worst, np.linalg.norm(pos("J5_Wrist", n) - w))
    row("2", f"Wrist position against the kinematics formula, {len(J['sliders'])} poses", "0 mm", f"{worst:.4f}", worst < .01)
    I, T = at("Index_Fingertip", "grip 1.0"), at("Thumb_Fingertip", "grip 1.0")
    g = I.min_gap(T, 20)
    row("3", "Thumb to index gap at grip 1", "0 to 1 mm", f"{g:.2f}", g <= 1 and (I ^ T).volume() < .01)
elif GROUP == "static":
    names = list(J["mesh"])
    hit = {k: v for k, v in pairs("grip 0.0", names, names, True).items() if not designed(*k)}
    row("4", f"Overlaps between all {len(names)} parts", "0", f"{len(hit)} " + str({"/".join(k): round(v, 1) for k, v in hit.items()} or ""), not hit)
    row("5", "Every part is a closed solid", "0 open", f"{len(OPEN_MESH)} {sorted(OPEN_MESH) or ''}", not OPEN_MESH)
    many = {n: len([c for c in solid(m).decompose() if c.volume() > .5]) for n, m in J["mesh"].items()}
    loose = [n for n, k in many.items() if k > 1 and n != "Control_Chips"]                 # three chips on one board
    row("5", "Parts made of separate loose pieces", "0", f"{len(loose)} {loose or ''}", not loose)
    miss = [s for s, into in SCREWS.items() if into[0] in J["mesh"] and (at(s, "grip 0.0") ^ at(into[0], "grip 0.0")).volume() < .02 and at(s, "grip 0.0").min_gap(at(into[0], "grip 0.0"), 1) > .3]
    row("6", f"Screws that reach their hole, {len(SCREWS)}", "all", f"{len(SCREWS) - len(miss)} {miss or ''}", not miss)
    deep = {s: round((at(s, "grip 0.0") ^ at(t, "grip 0.0")).volume(), 1) for s, into in SCREWS.items() for t in into if t in J["mesh"]}
    deep = {s: v for s, v in deep.items() if v > 8}
    row("6", "Screws cutting into solid material", "0", f"{len(deep)} {deep or ''}", not deep)
    row("6", "Rows in the retention table with an empty cell", "0", str(sum(1 for r in J["retain"] if not all(r))), all(all(r) for r in J["retain"]))
else:
    order = list(A.FRAMES)
    grp = lambda n: order.index(FR[n]) if FR[n] in order else len(order)
    P = [p for p in J["poses"] if p.startswith({"grip": ("grip", "straight"), "near": ("j", "corner", "home"), "demo": ("demo", "home")}[GROUP[:4]])]
    if GROUP[4:]:
        P = P[int(GROUP[4]) - 1::2]                                   # demo1, demo2: two halves side by side
    bad = {}
    for pose in P:
        if GROUP == "grip":
            res = pairs(pose, HAND, HAND, True)
        else:
            res = {}
            for i in range(len(order)):                              # near = sections joined by one or two joints
                far = i + 2 if GROUP == "near" else 99
                res.update(pairs(pose, [n for n in FR if grp(n) == i], [n for n in FR if i < grp(n) <= far]))
        for k, v in res.items():
            if not designed(*k):
                bad.setdefault("/".join(k), []).append((round(v, 1), pose))
    bad = {k: (max(v)[0], len(v), max(v)[1]) for k, v in bad.items()}
    text = {"grip": "Hand parts passing through each other, 11 grip steps and straight", "near": "Neighbouring arm sections colliding, full joint ranges", "demo": "Any collision along the demo movement"}[GROUP[:4]]
    low = min(min(at(n, p).bounding_box()[2] for n in FR if grp(n) > 1) for p in P) if GROUP != "near" else 0
    row({"grip": "7", "near": "8", "demo": "9"}[GROUP[:4]], f"{text}, {len(P)} poses", "0", f"{len(bad)} {bad or ''}", not bad)
    if GROUP[:4] == "demo":
        row("9", "Lowest point above the floor along the demo", "over 0 mm", f"{low:.1f}", low > 0)
json.dump(ROWS, open(os.path.join(DIR, f"result_{GROUP}.json"), "w"), indent=1)
