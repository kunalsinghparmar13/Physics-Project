"""Checks of the industrial-style SCARA on solids and positions dumped from the Blender rig.

    Blender -b --factory-startup --python cad/build_scara_robot.py -- --dump DIR
    python cad/scara_robot_checks.py DIR      (needs numpy, scipy, manifold3d; runs its groups side by side)
"""
import json
import math
import os
import sys
from multiprocessing import Pool

import manifold3d as m3
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
DIR = sys.argv[1]
D, J = np.load(os.path.join(DIR, "mesh.npz")), json.load(open(os.path.join(DIR, "poses.json")))
SCREWS = {s[0]: [s[1], *s[2]] for s in J["screws"]}
FR = J["frame"]
GRIP = [n for n in FR if FR[n].startswith("Grip_") or n.startswith(("Gripper", "Gear", "Link_Pin", "Link_Spacer", "Servo", "Quill"))]
_solid = {}


def solid(mesh):
    if mesh not in _solid:
        v, f = D[mesh + "|v"] * 1000, D[mesh + "|f"]
        p = cKDTree(v).query_pairs(1e-3, output_type="ndarray")
        n, lab = connected_components(coo_matrix((np.ones(len(p)), (p[:, 0], p[:, 1])), shape=(len(v),) * 2), directed=False)
        w = np.zeros((n, 3))
        w[lab] = v
        f = lab[f]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
        s = m3.Manifold(m3.Mesh(w.astype(np.float32), f.astype(np.uint32)))
        assert s.status() == m3.Error.NoError, (mesh, s.status())
        _solid[mesh] = s
    return _solid[mesh]


def at(n, pose):
    a = np.array(J["poses"][pose][n])[:3].copy()
    a[:, 3] *= 1000
    return solid(J["mesh"][n]).transform(a)


def pos(n, pose):
    return np.array(J["poses"][pose][n])[:3, 3] * 1000


def row(k, what, want, got, ok):
    return dict(check=k, what=what, expected=want, measured=str(got), result="PASS" if ok else "FAIL")


def designed(a, b):
    return b in SCREWS.get(a, ()) or a in SCREWS.get(b, ())


def hits(pose, names, other=None):
    """Overlaps over 0.3 mm3; parts that move together are only compared when other is None."""
    S = {n: at(n, pose) for n in names}
    box = {n: np.array(s.bounding_box()) for n, s in S.items()}
    out = {}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if other and FR[a] == FR[b] or designed(a, b):
                continue
            p, q = box[a], box[b]
            if (p[:3] < q[3:]).all() and (q[:3] < p[3:]).all():
                v = (S[a] ^ S[b]).volume()
                if v > .3:
                    out[f"{a}/{b}"] = round(v, 1)
    return out


def size():
    out, bad = [], []
    for n in J["mesh"]:
        try:
            solid(J["mesh"][n])
        except AssertionError as e:
            bad.append(str(e))
    out.append(row("1", f"Every part is a closed solid, {len(J['mesh'])} parts", "0 open", f"{len(bad)} {bad or ''}", not bad))
    a, b, c = (pos(n, "grip 0.0") for n in ("J1_Shoulder", "J2_Elbow", "TCP"))
    out += [row("2", "Shoulder to elbow", "300 mm", f"{math.dist(a[:2], b[:2]):.4f}", abs(math.dist(a[:2], b[:2]) - 300) < .01), row("2", "Elbow to tool axis", "200 mm", f"{math.dist(b[:2], c[:2]):.4f}", abs(math.dist(b[:2], c[:2]) - 200) < .01)]
    for t2, w in ((0, 500.0), (90, 360.56), (150, 161.48)):
        r = math.hypot(*pos("TCP", f"arm 0 {t2} z 0 grip 0")[:2])
        out.append(row("3", f"Reach at elbow {t2} degrees", f"{w} mm", f"{r:.2f}", abs(r - w) < .01))
    sys.path.insert(0, os.path.dirname(HERE))
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "kinematics"))
    import kinematics as kin                                        # the team's own formula
    worst = 0
    for n, k in J["sliders"].items():
        x, y = kin.fk(math.radians(k.get("theta1_deg", 0)), math.radians(k.get("theta2_deg", 0)))[:2]
        worst = max(worst, math.dist((x * 1000, y * 1000), pos("TCP", n)[:2]))
    out.append(row("3", f"Tool position against the team's kinematics.py, {len(J['sliders'])} poses", "0 mm", f"{worst:.4f}", worst < .01))
    g = at("Jaw_Pad_L", "grip 1.0").min_gap(at("Jaw_Pad_R", "grip 1.0"), 100)
    o = at("Jaw_Pad_L", "grip 0.0").min_gap(at("Jaw_Pad_R", "grip 0.0"), 100)
    out.append(row("4", "Gap between the pads, closed", "under 1 mm", f"{g:.2f}", 0 < g < 1))
    out.append(row("4", "Opening between the pads, open", "over 50 mm", f"{o:.1f}", o > 50))
    low = min(at(n, "low").bounding_box()[2] for n in GRIP)
    lo2 = min(at(n, "arm 0 0 z -40 grip 1").bounding_box()[2] for n in GRIP)
    out.append(row("4", "Lowest point of the gripper, shaft fully down", "over 20 mm", f"{min(low, lo2):.1f}", min(low, lo2) > 20))
    return out


def static():
    names = list(J["mesh"])
    h = hits("grip 1.0", names)
    loose = [n for n, m in J["mesh"].items() if len([c for c in solid(m).decompose() if c.volume() > .5]) > 1]
    miss = [s for s, i in SCREWS.items() if i[0] in J["mesh"] and at(s, "grip 1.0").min_gap(at(i[0], "grip 1.0"), 1) > .3]
    deep = {s: v for s, i in SCREWS.items() for t in i if t in J["mesh"] for v in [round((at(s, "grip 1.0") ^ at(t, "grip 1.0")).volume(), 1)] if v > 8}
    alone = [n for n in names if not any(n != o and at(n, "grip 1.0").min_gap(at(o, "grip 1.0"), 1) < .2 for o in names)]
    return [row("5", "Overlaps between all parts", "0", f"{len(h)} {h or ''}", not h), row("5", "Parts made of loose pieces", "0", f"{len(loose)} {loose or ''}", not loose), row("5", "Parts that touch nothing", "0", f"{len(alone)} {alone or ''}", not alone),
            row("6", f"Screws that reach their hole, {len(SCREWS)}", "all", f"{len(SCREWS) - len(miss)} {miss or ''}", not miss), row("6", "Screws cutting into solid material", "0", f"{len(deep)} {deep or ''}", not deep),
            row("6", f"Held parts with an empty cell, {len(J['retain'])}", "0", sum(not all(r) for r in J["retain"]), all(all(r) for r in J["retain"]))]


def grip():
    h = {p: x for p in J["poses"] if p.startswith("grip") for x in [hits(p, GRIP)] if x}
    return [row("7", "Gripper parts and gears crossing, 11 grip steps", "0", f"{len(h)} {h or ''}", not h)]


def arm(part):
    P = [p for p in J["poses"] if p.startswith("arm")]
    return len(P), {p: x for p in P[part::4] for x in [hits(p, list(J["mesh"]), True)] if x}


def job(k):
    return arm(k) if isinstance(k, int) else dict(size=size, static=static, grip=grip)[k]()


if __name__ == "__main__":
    with Pool(6) as pool:
        *rows, a, b, c, d = pool.map(job, ["size", "static", "grip", 0, 1, 2, 3], chunksize=1)
    rows = sum(rows, [])
    h = {**a[1], **b[1], **c[1], **d[1]}
    rows.append(row("8", f"Collisions over the full joint ranges, {a[0]} poses", "0", f"{len(h)} {dict(list(h.items())[:6]) or ''}", not h))
    for r in rows:
        print(" | ".join(r.values()))
    json.dump(rows, open(os.path.join(HERE, "scara_robot_checks.json"), "w"), indent=1)
