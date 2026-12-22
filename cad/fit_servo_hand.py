"""Small clearance cuts in the downloaded hand so it bolts to the arm and nothing overlaps.

    uv run --no-project --python 3.12 --with numpy --with scipy --with manifold3d python cad/fit_servo_hand.py

Reads servo_hand_mesh.npz and writes servo_hand_fit.npz (Hand_Base, Hand_Cover, Little_Seg1). All in mm.
"""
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

RAW = np.load(os.path.join(HERE, "servo_hand_mesh.npz"))


def groups(pairs, n):
    return connected_components(coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n)), directed=False)


def solid(name):
    v, f = RAW[name + "|v"].astype(float), RAW[name + "|f"]
    n, lab = groups(cKDTree(v).query_pairs(1e-3, output_type="ndarray"), len(v))
    w = np.zeros((n, 3))
    w[lab] = v
    f = lab[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    _, lab = groups(np.vstack([f[:, :2], f[:, 1:]]), n)
    parts = []
    for c in np.unique(lab[f[:, 0]]):
        ids, inv = np.unique(f[lab[f[:, 0]] == c], return_inverse=True)
        parts.append(m3.Manifold(m3.Mesh(w[ids].astype(np.float32), inv.reshape(-1, 3).astype(np.uint32))))
    return m3.Manifold.batch_boolean(parts, m3.OpType.Add)


def rod(d, a, b, n=64):
    a, b = np.asarray(a, float), np.asarray(b, float)
    z = b - a
    h = np.linalg.norm(z)
    z /= h
    x = np.cross(z, [.31, .52, .79])
    x /= np.linalg.norm(x)
    return m3.Manifold.cylinder(h, d / 2, d / 2, n).transform(np.c_[x, np.cross(z, x), z, a])


def main():
    P = K.placement()
    inv = np.linalg.inv(P)
    wx, wy, wz = P[:3, :3] @ K.WRIST + P[:3, 3]
    hand = lambda x, y, z: (inv @ np.array([x, y, z, 1]))[:3]
    base = solid("Hand_Base")
    for x, y in ((a, b) for a in (-4.2, 4.2) for b in (-4.2, 4.2)):                     # clearance holes for four M3 screws, wrist wall
        base -= rod(3.4, hand(wx + x, wy + y, wz - K.SEAT_UP - 1), hand(wx + x, wy + y, wz - K.END_UP + 1))
    g = K.Digit("Thumb")
    p = g.u * g.A[0] + g.v * g.A[1]
    for a, z in ((85.7, 90.15), (93.6, 98.05)):                                          # the thumb knuckle cut into the palm wall
        base -= rod(20.6, p + g.axis * a, p + g.axis * z)
    p = g.u * g.K[0] + g.v * g.K[1]
    base -= rod(11.2, p + g.axis * 97.8, p + g.axis * 102) - rod(8, p + g.axis * 97, p + g.axis * 103)      # thumb rocker, its pin stays
    g = K.Digit("Little")
    p = g.u * g.R[0] + g.v * g.R[1]
    seg = solid("Little_Seg1") - rod(6.4, p + g.axis * 190.9, p + g.axis * 191.2)        # the rod rubbed here by 0.2 mm
    cover = solid("Hand_Cover") - base
    for at, d, s in K.COVER_HOLES:
        d = np.array(d) * np.sign(s)
        seat = np.array(at) + d * abs(s)
        cover -= rod(3.4, seat - d * 6, seat + d) + rod(6.4, seat, seat + d * 4)
    out = {}
    for n, s in (("Hand_Base", base), ("Hand_Cover", cover), ("Little_Seg1", seg)):
        keep = [c for c in s.decompose() if c.volume() > 2]
        s = m3.Manifold.batch_boolean(keep, m3.OpType.Add)
        m = s.to_mesh()
        out[n + "|v"], out[n + "|f"] = np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts).astype(int)
        print(n, len(keep), "piece(s)", round(solid(n).volume()), "->", round(s.volume()), "mm3")
    np.savez_compressed(os.path.join(HERE, "servo_hand_fit.npz"), **out)


if __name__ == "__main__":
    main()
