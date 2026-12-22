"""Linkage maths of the five-servo hand. Needs only numpy; all sizes in mm, taken from the CAD holes.

Each digit has one servo. The horn S-H pulls the rod H-R, which turns bone 1 about A. The long bar B-D then
turns bone 2 about C, and the short bar G-F turns the fingertip about E. The thumb has an extra rocker.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DIGITS = ("Index", "Middle", "Ring", "Little", "Thumb")
Z = np.load(os.path.join(HERE, "servo_hand_mesh.npz"))
AX = json.loads(str(Z["axes"]))
Z = dict(Z)
if os.path.exists(os.path.join(HERE, "servo_hand_fit.npz")):       # parts with my clearance cuts, see fit_servo_hand.py
    Z.update(np.load(os.path.join(HERE, "servo_hand_fit.npz")))
UP = np.array([-0.037, 0.999, 0.021])
UP /= np.linalg.norm(UP)                                  # wrist to fingers, axis of the wrist boss
WRIST = np.array([68.43, 25.09, 125.07])


# cover screws: point on the hole axis, axis, head seat along it
COVER_HOLES = [((71.71, 37.09, 170.29), (-.108, .718, -.688), -6.75), ((62.28, 37.05, 89.24), (.029, .846, .532), -6.6), ((57.96, 102.82, 74.48), (.12, -.149, .982), -5.6), ((71.84, 79.01, 185.59), (.12, -.149, .982), 6.6)]

# bone 1 angle from the drawn pose, degrees
STRAIGHT = {"Index": -27.0, "Middle": -36.7, "Ring": -46.0, "Little": -53.3, "Thumb": -10.0}
OPEN = {"Index": -17.0, "Middle": -26.0, "Ring": -38.0, "Little": -42.0, "Thumb": -10.0}
PINCH = {"Index": 28.0, "Middle": 30.0, "Ring": 32.0, "Little": 28.0, "Thumb": 10.0}
CONTACT = np.array([-22.6, 154.8, 96.2])                  # where thumb and index tips meet, hand coordinates
TOOL = np.array([500.0, 0.0])                             # tool axis of the arm in its zero pose
TIP_Z = 60.0                                              # straight middle fingertip above the floor, arm raised
SEAT_UP, END_UP = 14.5, -5.5                              # wrist wall: inner face and outer end, along UP


def angle(n, g, straight=0.0):
    e = g * g * (3 - 2 * g)
    return (OPEN[n] + (PINCH[n] - OPEN[n]) * e) * (1 - straight) + STRAIGHT[n] * straight


def placement():
    """4x4, hand coordinates to arm coordinates: fingers down, palm away from the elbow, contact point on the tool axis."""
    k = Digit("Index").axis
    n = np.cross(UP, k)                                    # back of the hand
    n /= np.linalg.norm(n)
    R = np.array([-n, np.cross(UP, n), -UP])                 # rows: arm x, y, z
    m = Digit("Middle")
    r = m.solve(STRAIGHT["Middle"])
    tip = Z["Middle_Tip|v"].astype(float) @ m.world(r)["Tip"][:, :3].T + m.world(r)["Tip"][:, 3]
    t = np.empty(3)
    t[:2] = TOOL - (R @ CONTACT)[:2]
    t[2] = TIP_Z - (tip @ R.T)[:, 2].min()
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


class Digit:
    def __init__(self, n):
        self.n = n
        d = np.array(AX[f"{n}_Seg1"][0][4:7])
        self.axis = d / np.linalg.norm(d)
        up = UP - self.axis * (UP @ self.axis)
        self.v = up / np.linalg.norm(up)
        self.u = np.cross(self.v, self.axis)               # u, v, axis: right-handed; bending angles are about axis
        s = lambda k: self.p2(AX[f"{n}_Screw_{k}"][0])
        self.A, self.B, self.C, self.D, self.E, self.F = s(5), s(6), s(2), s(1), s(4), s(3)
        ends = [self.p2(a) for a in AX[f"{n}_Short"]]
        self.G = max(ends, key=lambda q: np.linalg.norm(q - self.F))
        self.S = self.p2(self.big(f"{n}_Horn"))
        rod = [self.p2(a) for a in AX[f"{n}_Rod"]]
        self.H = min(rod, key=lambda q: abs(np.linalg.norm(q - self.S) - 14.6))
        far = max(rod, key=lambda q: np.linalg.norm(q - self.H))
        if n == "Thumb":
            self.K = self.p2(next(a for a in AX["Hand_Base"] if a[0] == 1.5 and abs(a[4] - d[0]) < .01))
            self.J = far
            ends = [self.p2(a) for a in AX["Thumb_Link"]]
            self.R = max(ends, key=lambda q: np.linalg.norm(q - self.J))
        else:
            self.R = far

    @staticmethod
    def big(name):
        return max(AX[name], key=lambda a: (a[0] == 1.5, a[0]))

    def p2(self, a):
        p = np.array(a[1:4])
        return np.array([p @ self.u, p @ self.v])

    def p3(self, q, near):
        """3D point on the hinge through q, level with the part it carries."""
        return self.u * q[0] + self.v * q[1] + self.axis * (np.asarray(near) @ self.axis)

    def solve(self, t):
        """Turn bone 1 by t degrees from the drawn pose. Returns absolute turns of every body, or None when the bars cannot reach."""
        A, B, C, D, E, F, G, R, S, H = self.A, self.B, self.C, self.D, self.E, self.F, self.G, self.R, self.S, self.H
        mv = lambda q, o, o2, a: o2 + rot(a) @ (q - o)
        a1 = math.radians(t)
        C2, G2, R2 = (mv(q, A, A, a1) for q in (C, G, R))
        D2 = meet(B, dist(B, D), C2, dist(C, D), side(B, C, D))
        if D2 is None:
            return None
        a2, aL = turn(D - C, D2 - C2), turn(D - B, D2 - B)
        E2 = mv(E, C, C2, a2)
        F2 = meet(G2, dist(G, F), E2, dist(E, F), side(G, E, F))
        if F2 is None:
            return None
        a3, aS = turn(F - E, F2 - E2), turn(F - G, F2 - G2)
        r = {"Seg1": a1, "Seg2": a2, "Tip": a3, "Long": aL, "Short": aS}
        if self.n == "Thumb":
            K, J = self.K, self.J
            J2 = meet(K, dist(K, J), R2, dist(J, R), side(K, R, J))
            if J2 is None:
                return None
            r["Rocker"], r["Link"] = turn(J - K, J2 - K), turn(R - J, R2 - J2)
            end, end2 = J, J2
        else:
            end, end2 = R, R2
        H2 = meet(S, dist(S, H), end2, dist(H, end), side(S, end, H))
        if H2 is None:
            return None
        r["Horn"], r["Rod"] = turn(H - S, H2 - S), turn(end - H, end2 - H2)
        return {k: math.degrees(v) for k, v in r.items()}

    def world(self, r):
        """3x4 move of every body, hand coordinates, for solved angles r."""
        d, W = self.axis, {}
        X = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
        for b, (par, q) in self.bodies().items():
            a = math.radians(r[b])
            R = np.eye(3) * math.cos(a) + math.sin(a) * X + (1 - math.cos(a)) * np.outer(d, d)
            p = self.u * q[0] + self.v * q[1]
            to = p if par is None else W[par][:, :3] @ p + W[par][:, 3]
            W[b] = np.c_[R, to - R @ p]
        return W

    def bodies(self):
        """body: (parent body, hinge)"""
        b = {"Seg1": (None, self.A), "Seg2": ("Seg1", self.C), "Tip": ("Seg2", self.E), "Long": (None, self.B), "Short": ("Seg1", self.G), "Horn": (None, self.S), "Rod": ("Horn", self.H)}
        if self.n == "Thumb":
            b["Rocker"], b["Link"] = (None, self.K), ("Rocker", self.J)
        return b


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def dist(a, b):
    return float(np.linalg.norm(a - b))


def side(a, b, c):
    return 1 if (b - a)[0] * (c - a)[1] - (b - a)[1] * (c - a)[0] > 0 else -1


def turn(p, q):
    return math.atan2(p[0] * q[1] - p[1] * q[0], p @ q)


def meet(a, ra, b, rb, s):
    """Where two bars of length ra and rb meet; s picks the side."""
    d = dist(a, b)
    if d > ra + rb or d < abs(ra - rb):
        return None
    x = (d * d + ra * ra - rb * rb) / (2 * d)
    e = (b - a) / d
    return a + e * x + s * math.sqrt(max(ra * ra - x * x, 0)) * np.array([-e[1], e[0]])


if __name__ == "__main__":
    for n in DIGITS:
        g = Digit(n)
        print("==", n, {k: tuple(getattr(g, k).round(2)) for k in "ABCDEFGRSHKJ" if hasattr(g, k)})
        print("  bars: bone1 %.2f bone2 %.2f long %.2f short %.2f horn %.2f rod %.2f" % (dist(g.A, g.C), dist(g.C, g.E), dist(g.B, g.D), dist(g.G, g.F), dist(g.S, g.H), dist(g.H, g.J if n == "Thumb" else g.R)))
        ok = [(t, g.solve(t)) for t in range(-90, 100, 1)]
        ok = [(t, r) for t, r in ok if r]
        print("  reachable", ok[0][0], "to", ok[-1][0])
        for t, r in ok:
            if t % 15 == 0:
                print("   ", t, {k: round(v, 1) for k, v in r.items()})
