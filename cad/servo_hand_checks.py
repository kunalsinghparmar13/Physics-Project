"""Checks of the SCARA arm with the servo hand, on solids and positions dumped from the Blender rig.

    Blender -b --factory-startup --python cad/build_scara_servo_hand.py -- --dump DIR
    python cad/servo_hand_checks.py DIR size|static|grip|arm      (needs numpy, scipy, manifold3d)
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
import servo_hand as K        # noqa: E402

DIR, GROUP = sys.argv[1], sys.argv[2]
D, J = np.load(os.path.join(DIR, "mesh.npz")), json.load(open(os.path.join(DIR, "poses.json")))
SCREWS = {s[0]: [s[1], *s[2]] for s in J["screws"]}
SCREWS.update({f[0]: [f[5]] for f in J["fix"]})
for _n in K.DIGITS:                                              # the hand's own pivot screws, threaded in the outer part
    SCREWS.update({f"{_n}_Screw_{i}": [o] for i, o in ((1, _n + "_Seg2"), (2, _n + "_Seg2"), (3, _n + "_Tip"), (4, _n + "_Tip"), (5, "Hand_Base"), (6, "Hand_Base"))})
    SCREWS[_n + "_Servo_Gear"] = [_n + "_Horn", _n + "_Servo_Case"]      # horn pressed on the servo's toothed shaft

ROWS, OPEN_MESH = [], set()
HAND = [n for n in J["mesh"] if n.split("_")[0] in K.DIGITS or n.startswith(("Hand_Base", "Hand_Cover"))]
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


if GROUP == "size":
    a, b, c = (pos(n, "grip 0.0") for n in ("J1_Shoulder", "J2_Elbow", "TCP"))
    d1, d2 = np.linalg.norm((b - a)[:2]), np.linalg.norm((c - b)[:2])
    row("1", "Shoulder to elbow", "300 mm", f"{d1:.4f}", abs(d1 - 300) < .01)
    row("1", "Elbow to tool axis", "200 mm", f"{d2:.4f}", abs(d2 - 200) < .01)
    for ang, want in ((0, 500.0), (90, 360.56), (150, 161.48)):
        r = np.linalg.norm(pos("TCP", f"theta2 {ang} z 0 grip 0")[:2])
        row("2", f"Reach at elbow {ang} deg", f"{want} mm", f"{r:.2f}", abs(r - want) < .01)
    p = pos("TCP", "check3")
    row("3", "Tool position at 30, 60 deg", "259.81, 350.00", f"{p[0]:.2f}, {p[1]:.2f}", abs(p[0] - 259.81) < .01 and abs(p[1] - 350) < .01)
    err = 0
    X = K.placement()
    for pose, g, st in (("grip 0.0", 0, 0), ("grip 0.3", .3, 0), ("grip 0.7", .7, 0), ("grip 1.0", 1, 0), ("straight", 0, 1)):
        for n in K.DIGITS:
            k = K.Digit(n)
            W = k.world(k.solve(K.angle(n, g, st)))
            for q in k.bodies():
                m = f"{n}_{q}"
                T = np.array(J["poses"][pose][m])
                got = D[J["mesh"][m] + "|v"] @ T[:3, :3].T + T[:3, 3]
                want = (K.Z[m + "|v"] @ W[q][:, :3].T + W[q][:, 3]) @ X[:3, :3].T + X[:3, 3]
                err = max(err, float(np.abs(got * 1000 - want).max()))
    row("4", "Finger parts in Blender against the linkage maths, 5 poses", "0 mm", f"{err:.3f}", err < .02)
    I, T = at("Index_Tip", "grip 1.0"), at("Thumb_Tip", "grip 1.0")
    gap = I.min_gap(T, 10)
    row("5", "Thumb to index gap at grip 1", "0 to 1 mm", f"{gap:.2f}", gap <= 1 and (I ^ T).volume() < .01)
    va, vb = (lambda n: D[J["mesh"][n] + "|v"] @ np.array(J["poses"]["grip 1.0"][n])[:3, :3].T * 1000 + pos(n, "grip 1.0"))("Index_Tip"), (lambda n: D[J["mesh"][n] + "|v"] @ np.array(J["poses"]["grip 1.0"][n])[:3, :3].T * 1000 + pos(n, "grip 1.0"))("Thumb_Tip")
    d = np.linalg.norm(va[:, None] - vb[None], axis=2) if len(va) * len(vb) < 4e7 else None
    if d is not None:
        i, j = np.unravel_index(d.argmin(), d.shape)
        c = (va[i] + vb[j]) / 2
        off = math.hypot(c[0] - 500, c[1])
        row("5", "Contact point from the tool axis", "up to 1 mm", f"{off:.2f}, at Z {c[2]:.1f}", off <= 1)
    for pose, want in (("straight", 60), ("straight low", 20)):
        z = min(at(f"{n}_Tip", pose).bounding_box()[2] for n in K.DIGITS)
        row("6", f"Lowest fingertip, {pose}", f"Z {want}", f"Z {z:.2f}", abs(z - want) < .1)
elif GROUP == "static":
    names = list(J["mesh"])
    hit = {k: v for k, v in pairs("grip 0.0", names, names, True).items() if not designed(*k)}
    row("7", f"Overlaps between all {len(names)} parts, open hand", "0", f"{len(hit)} " + str({'/'.join(k): round(v, 1) for k, v in hit.items()} or ''), not hit)
    row("8", "Every part is a closed solid", "0 open", f"{len(OPEN_MESH)} {sorted(OPEN_MESH) or ''}", not OPEN_MESH)
    one = len([c for c in solid(J["mesh"]["Hand_Base"]).decompose() if c.volume() > .5])
    row("8", "Hand base still one piece after my cuts", "1", str(one), one == 1)
    miss = [s for s, into in SCREWS.items() if into[0] in J["mesh"] and (at(s, "grip 0.0") ^ at(into[0], "grip 0.0")).volume() < .02 and at(s, "grip 0.0").min_gap(at(into[0], "grip 0.0"), 1) > .3]
    row("9", f"Screws that reach their hole, {len(SCREWS)}", "all", f"{len(SCREWS) - len(miss)} {miss or ''}", not miss)
    need = ("Hand_Bracket", "Wrist_Post", "Hand_Base", "Hand_Cover")
    row("9", "Rows in the retention table with an empty cell", "0", str(sum(1 for r in J["retain"] if not all(r))), all(all(r) for r in J["retain"]))
elif GROUP == "grip":
    base = pairs("grip 0.0", HAND, HAND, True)
    bad = {}
    for pose in [p for p in J["poses"] if p.startswith(("grip", "straight"))]:
        for k, v in pairs(pose, HAND, HAND, True).items():
            if not designed(*k):
                bad["/".join(k)] = max(bad.get("/".join(k), (0, ""))[0], round(v, 1)), pose
    row("10", "Hand parts passing through each other, 11 grip steps and straight", "0", f"{len(bad)} {bad or ''}", not bad)
elif GROUP == "arm":
    fr = J["group"]
    q = [n for n in J["mesh"] if fr[n] == "J3_Quill"]
    rest = [n for n in J["mesh"] if fr[n] != "J3_Quill"]
    base = {n for n in rest if fr[n] == "Base"}
    bad, near = {}, 1e9
    P = [p for p in J["poses"] if p.startswith("theta")]
    for pose in P:
        for k, v in pairs(pose, q, rest).items():
            if not designed(*k):
                bad["/".join(k)] = max(bad.get("/".join(k), (0, ""))[0], round(v, 1)), pose
        for n in ("Hand_Base", "Hand_Cover", "Little_Seg1", "Little_Tip", "Thumb_Tip", "Thumb_Seg2"):
            near = min(near, at(n, pose).min_gap(at("Column", pose), 200) if "Column" in J["mesh"] else 1e9)
    row("11", f"Collisions of hand and shaft with the arm, {len(P)} poses", "0", f"{len(bad)} {bad or ''}", not bad)
    row("11", "Closest the hand comes to the column", "over 5 mm", f"{near:.1f} mm", near > 5)
json.dump(ROWS, open(os.path.join(DIR, f"result_{GROUP}.json"), "w"), indent=1)
