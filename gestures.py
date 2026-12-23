# gestures.py -- owner: Member 1 (Vision Engineer, "Eyes")
"""Two ways to control the arm with the camera, using all 21 hand points and the user's arm.

palm mode : the palm's movement right, up and forward moves the robot hand the same way, its tilt rolls the hand.
arm mode  : a 3D arm is fitted to the user's shoulder, elbow and wrist; its angles move the same robot parts.
            The SCARA follows how far the hand moves from the shoulders instead.
In both, each finger moves the matching robot finger, and movements count from a start pose learned in the first second.

vision.py keeps its simple fingertip tracker for main.py; this module is used by sim_browser.py.
The maths needs no camera and is tested in tests/test_gestures.py. Image points are mirrored, 0..1, y down.

Finger values are "bend" values c, the same as in cad/export_web.py:
    0 straight, 0.15 relaxed open, 0.6 pinch, 1 fist        (thumb: 0.15 open to 0.6 across the palm, 0 folded over a fist)
"""
import math
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

FINGERS = ("thumb", "index", "middle", "ring", "little")
CHAINS = {"index": (0, 5, 6, 7, 8), "middle": (0, 9, 10, 11, 12), "ring": (0, 13, 14, 15, 16), "little": (0, 17, 18, 19, 20)}
PALM = (0, 5, 9, 13, 17)
OPEN, PINCH, FIST = 0.15, 0.6, 1.0
THUMB_CLEAR = 0.40                      # thumb limit while the index finger curls past the pinch
# total bend of the robot finger in degrees at c = 0, 0.15, 0.6, 1 (real_hand.py POSES and the fist)
BEND = {"index": (0, 28, 102, 184), "middle": (0, 31, 144, 196), "ring": (0, 36, 160, 198), "little": (0, 39, 168, 196)}
# how much shorter a finger looks in the picture -> its total bend in degrees
SHORTER = ((0.1, 0.25, 0.45, 0.64, 0.81, 0.95, 1.0), (165, 135, 100, 88, 62, 38, 0))
REST = 22.0                             # what a straight human finger measures before calibration
FULL = 215.0                            # what a tight fist measures
FOLDED = 0.0                            # thumb value while the hand is a fist
FIST_ON, FIST_OFF = (105, 120), (85, 100)   # least bend of the index finger, and of the other three on average, degrees
THUMB_UP = 0.75                         # fist with the thumb further than this from the index tip, in palm widths: thumb stays out
PINCH_ON, PINCH_OFF = 0.38, 0.55        # thumb tip to index tip, in palm widths
START_CM, VIEW_CM = 50.0, 41.0          # usual distance of the hand, and the height a webcam sees there
START_FRAMES = 12                       # pictures used to learn the start pose


def sub(a, b):
    return tuple(p - q for p, q in zip(a, b))


def norm(a):
    return math.sqrt(sum(v * v for v in a))


def angle(a, b):
    """Angle between two vectors in degrees."""
    n = norm(a) * norm(b)
    return 0.0 if n < 1e-12 else math.degrees(math.acos(max(-1.0, min(1.0, sum(p * q for p, q in zip(a, b)) / n))))


def interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for a, b, c, d in zip(xs, xs[1:], ys, ys[1:]):
        if x <= b:
            return c + (d - c) * (x - a) / (b - a)
    return ys[-1]


class OneEuro:
    """Steady when the hand is still, quick when it moves (Casiez et al., 2012)."""

    def __init__(self, cutoff=1.2, beta=0.6, d_cutoff=1.0):
        self.cutoff, self.beta, self.d_cutoff = cutoff, beta, d_cutoff
        self.x = self.t = None
        self.dx = 0.0

    @staticmethod
    def _alpha(cut, dt):
        r = 2 * math.pi * cut * dt
        return r / (r + 1)

    def __call__(self, x, t):
        if self.x is None or t - self.t > 0.7:          # first value, or the hand was away
            self.x, self.t, self.dx = x, t, 0.0
            return x
        dt = max(t - self.t, 1e-3)
        a = self._alpha(self.d_cutoff, dt)
        self.dx = a * (x - self.x) / dt + (1 - a) * self.dx
        a = self._alpha(self.cutoff + self.beta * abs(self.dx), dt)
        self.x, self.t = a * x + (1 - a) * self.x, t
        return self.x


def total_bend(world, finger):
    """Sum of the bends at the knuckle and the two finger joints, in degrees."""
    p = [world[i] for i in CHAINS[finger]]
    v = [sub(b, a) for a, b in zip(p, p[1:])]
    return sum(angle(a, b) for a, b in zip(v, v[1:]))


def pinch_gap(world):
    return norm(sub(world[4], world[8])) / max(norm(sub(world[5], world[17])), 1e-9)


def finger_reach(img, aspect):
    """How long each finger looks in the picture, from knuckle to tip, in palm lengths."""
    p = [(x * aspect, y) for x, y in img]
    palm = max(math.dist(p[0], p[9]), 1e-9)
    return [math.dist(p[CHAINS[f][1]], p[CHAINS[f][-1]]) / palm for f in FINGERS[1:]]


def thumb_across(world):
    """Thumb tip to little-finger knuckle, in palm widths: large when the thumb is out."""
    return norm(sub(world[4], world[17])) / max(norm(sub(world[5], world[17])), 1e-9)


def finger_bends(world, pinching=False, reach=None, cal=None, fist=False):
    """21 hand points in metres -> ([thumb, index, middle, ring, little] bend values, pinching).

    Two clues are used for each finger and the larger bend wins: the joint angles, which are weak when the
    palm faces the camera, and how much shorter the finger looks than when it was straight (reach).
    A closed hand counts as a full fist, thumb folded unless it points away, even if it rests on the index finger like a pinch.
    """
    cal = cal or Calibration()
    out, deg = [], []
    for i, f in enumerate(FINGERS[1:]):
        bend = (total_bend(world, f) - cal.rest[i]) / (FULL - cal.rest[i]) * BEND[f][3]
        if reach:
            bend = max(bend, interp(reach[i] / cal.reach[i], *SHORTER))
        deg.append(bend)
        out.append(interp(bend, BEND[f], (0, OPEN, PINCH, FIST)))
    first, rest = FIST_OFF if fist else FIST_ON
    if deg[0] > first and sum(deg[1:]) / 3 > rest and min(deg[1:]) > first - 15:
        return [FOLDED if pinch_gap(world) < THUMB_UP else OPEN] + [FIST] * 4, False
    thumb = interp(thumb_across(world) / cal.thumb, (0.6, 0.95), (PINCH, OPEN))
    gap = pinch_gap(world)
    pinching = gap < (PINCH_OFF if pinching else PINCH_ON) and out[0] < 0.85   # a fist is not a pinch
    if pinching:
        thumb = out[0] = PINCH
    elif out[0] > PINCH:
        thumb = min(thumb, THUMB_CLEAR)
    return [thumb] + out, pinching


def palm_pose(img, aspect):
    """Palm centre (u, v), its size in picture heights, and its tilt in degrees (+ = fingers lean right)."""
    p = [(x * aspect, y) for x, y in img]
    c = [sum(p[i][k] for i in PALM) / len(PALM) for k in (0, 1)]
    up = sub(p[9], p[0])
    size = max(norm(up), 1.35 * norm(sub(p[5], p[17])))  # either measure shrinks when the hand turns, so take the larger
    return c[0] / aspect, c[1], size, math.degrees(math.atan2(up[0], -up[1]))


def palm_scale(world, img, aspect):
    """Picture heights per metre of palm. Unlike palm_pose's size it does not shrink when the hand turns."""
    a = [(img[i][0] * aspect, img[i][1]) for i in PALM]
    b = [world[i][:2] for i in PALM]
    ca, cb = ([sum(p[k] for p in q) / len(q) for k in (0, 1)] for q in (a, b))
    top = sum((p[k] - ca[k]) * (q[k] - cb[k]) for p, q in zip(a, b) for k in (0, 1))
    return max(top, 0.0) / max(sum((q[k] - cb[k]) ** 2 for q in b for k in (0, 1)), 1e-12)


def palm_move(u, v, near, aspect):
    """Palm position as (right, up, forward) in cm, forward being towards the camera.

    near is how much larger the palm looks than at the start. Right and up are divided by it, because a nearer
    hand also moves further across the picture. The cm are right for a start about START_CM from a usual webcam."""
    return ((u - 0.5) * aspect * VIEW_CM / near, (0.5 - v) * VIEW_CM / near, START_CM * (1 - 1 / near))


def upright(p):
    """True if the body points look like a person facing the camera: head above two level shoulders."""
    a, b = p[11], p[12]
    return p[0][1] < min(a[1], b[1]) and abs(a[1] - b[1]) < 0.6 * abs(a[0] - b[0])


def forward_guess(world, side):
    """How far the hand is in front of the shoulder in cm, from the body points. A rough guess: 7 cm off on average."""
    down = sub([a + b for a, b in zip(world[23], world[24])], [a + b for a, b in zip(world[11], world[12])])
    across = sub(world[11], world[12])
    f = (down[1] * across[2] - down[2] * across[1], down[2] * across[0] - down[0] * across[2], down[0] * across[1] - down[1] * across[0])
    n = max(norm(f), 1e-9) * (1 if f[2] < 0 else -1)        # the user faces the camera, which is at -z
    return 100 * sum(a * b for a, b in zip(sub(world[15 + side], world[11 + side]), f)) / n


def facing(world):
    """1 when the palm (or the back of the hand) looks straight at the camera, 0 when it is seen from the edge."""
    a, b = sub(world[5], world[0]), sub(world[17], world[0])
    n = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    return abs(n[2]) / max(norm(n), 1e-9)


class ArmReach:
    """Where the hand is compared with the start pose: (right, up, forward) in cm, seen from the user's shoulders.

    Right and up come from the picture. Forward comes from the size of the hand while the palm faces the camera, as in
    palm mode; otherwise from the body points, shifted to agree with the last good hand reading."""

    def __init__(self):
        self.start, self.still, self.shift, self.trust = None, [], 0.0, 0.0
        self.body = None                                    # last seen: shoulder middle, shoulder distance, forward guess

    def _at(self, wrist, d):
        f = START_CM / VIEW_CM                              # focal length of a usual webcam, in picture heights
        (u, v), (su, sv), ds = wrist, self.body[0], self.body[1]
        return (u * d - su * ds) / f, (sv * ds - v * d) / f

    def update(self, wrist, near, face, body):
        """wrist: (u, v) in picture heights from the middle. near: hand size against its start, or None. body: see __init__."""
        if body:
            self.body = body
        if not self.body:
            return None
        guess = self.body[2]
        if self.start is None:
            if not near or face < 0.55:                     # the start needs an open palm, or forward would be a guess
                return None
            now = (*wrist, near, guess)
            self.still = [p for p in self.still if math.dist(p[0:2], wrist) < 0.04] + [now]
            if len(self.still) < START_FRAMES:
                return None
            u, v, n, g = (sorted(c)[len(c) // 2] for c in zip(*self.still))
            d = min(max(self.body[1] - g, 25.0), 250.0)
            self.start = dict(near=n, guess=g, d=d, at=self._at((u, v), d))
        s = self.start
        want = min(max((face - 0.55) / 0.25, 0.0), 1.0) if near else 0.0
        self.trust += 0.25 * (want - self.trust)
        rough = guess - s["guess"] + self.shift
        ahead = rough
        if near:
            exact = s["d"] * (1 - s["near"] / near)
            self.shift += 0.1 * want * (exact - rough)
            ahead = self.trust * exact + (1 - self.trust) * rough
        x, y = self._at(wrist, s["d"] - ahead)
        return x - s["at"][0], y - s["at"][1], ahead


UPPER, FORE = 28.0, 26.0                # usual upper arm and forearm (to the wrist), cm


def fit_arm(shoulder, ds, elbow, wrist, hand, dirs, prev=None, f=START_CM / VIEW_CM, sig=(0.03, 0.02, 5.0, 0.5, 0.4)):
    """Turn a flat picture into a 3D arm: the upper arm and forearm directions (right, up, forward to the camera) that
    best explain what is seen. Points are (u, v[, weight]) in picture heights from the middle; lengths in cm.

    The bones have fixed lengths, so an arm part that looks short must point at the camera (or away from it).
    hand: (distance from the camera, weight) from the size of the palm. dirs: rough directions from the body tracker."""
    sx, sy = shoulder[0] * ds / f, -shoulder[1] * ds / f
    seen = [(elbow, UPPER, 0.0, sig[0]), (wrist, UPPER, FORE, sig[1])]

    def miss(q):                                            # q: n x 6 -> n x errors
        a = q[:, :3] / np.linalg.norm(q[:, :3], axis=1, keepdims=True)
        b = q[:, 3:] / np.linalg.norm(q[:, 3:], axis=1, keepdims=True)
        out = []
        for (u, v, w), la, lb, s in seen:
            p = la * a + lb * b
            d = np.maximum(ds - p[:, 2], 12.0)
            out += [((sx + p[:, 0]) * f / d - u) * w / s, (-(sy + p[:, 1]) * f / d - v) * w / s]
        if hand:
            out.append((ds - p[:, 2] - hand[0]) * hand[1] / sig[2])
        out += [(x[:, i] - r[i]) / sig[3] for x, r in zip((a, b), dirs) for i in range(3)]
        out += [np.minimum(x[:, 2] + lim, 0) / 0.2 for x, lim in ((a, 0.2), (b, 0.0))]      # arms work in front of the body
        if prev is not None:
            out += [(x[:, i] - r[i]) / sig[4] for x, r in zip((a, b), prev) for i in range(3)]
        out += [np.linalg.norm(q[:, :3], axis=1) - 1, np.linalg.norm(q[:, 3:], axis=1) - 1]
        return np.stack(out, 1)

    best, cost = None, 1e18
    starts = [(*dirs[0], *dirs[1]), (0.2, -0.5, 0.8, 0, 0.9, 0.4), (0.2, 0, 0.9, 0, 0.2, 0.9), (0.2, -0.9, 0.3, 0, 0.2, 0.9)]
    for q in starts + ([(*prev[0], *prev[1])] if prev is not None else []):
        q = np.array(q, float)
        r, lam = miss(q[None])[0], 0.01
        for _ in range(12):
            J = (miss(q + np.eye(6) * 1e-4) - r).T / 1e-4
            A = J.T @ J
            n = q - np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-6), J.T @ r)
            rn = miss(n[None])[0]
            if rn @ rn < r @ r:
                done = r @ r - rn @ rn < 1e-4
                q, r, lam = n, rn, lam * 0.3
                if done:
                    break
            else:
                lam *= 6
        if r @ r < cost:
            best, cost = q, r @ r
    return best[:3] / np.linalg.norm(best[:3]), best[3:] / np.linalg.norm(best[3:])


def slope(v):
    """Angle of a direction above level, in degrees."""
    return math.degrees(math.asin(min(max(v[1] / norm(v), -1), 1)))


def hand_lean(world):
    """How far the hand leans to the camera (+) or back (-), in degrees. A straight wrist leans as much as the forearm does."""
    u = sub(world[9], world[0])
    return math.degrees(math.atan2(-u[2], math.hypot(u[0], u[1])))


POOL = ThreadPoolExecutor(1)            # reads the hand while the body is being read


def swing_angle(x, z):
    """Sideways direction of the hand from the shoulder in degrees. A hand close to the shoulder counts as 25 cm in front:
    there, a few cm to the side would otherwise look like a quarter turn."""
    return math.degrees(math.atan2(x, (z + 25 + math.hypot(z - 25, 8)) / 2))


class Calibration:
    """Learns the user's open hand: from the first 15 pictures, then from any straighter finger."""

    def __init__(self):
        self.first, self.rest, self.reach, self.thumb = [], [REST] * 4, [0.95, 1.05, 0.97, 0.79], 1.6
        self.top = None

    def update(self, world, reach):
        read = [total_bend(world, f) for f in FINGERS[1:]]
        if len(self.first) < 15:
            self.first.append(read + list(reach) + [thumb_across(world)])
            if len(self.first) == 15:
                mid = [sorted(c)[7] for c in zip(*self.first)]
                for i in range(4):
                    if mid[i] < 95 and mid[4 + i] > 0.6 * self.reach[i]:       # otherwise this finger was not open
                        self.rest[i], self.reach[i] = mid[i], mid[4 + i]
                if mid[8] > 1.2:
                    self.thumb = mid[8]
        else:
            self.rest = [r + .1 * (max(v, 5.0) - r) if v < r else r for r, v in zip(self.rest, read)]
            if not self.top:                                # small far-away hands read a little long: allow only 5 % more
                self.top = [r * 1.05 for r in self.reach]
            self.reach = [r + .1 * (min(v, 1.3, m) - r) if min(v, m) > r else r for r, v, m in zip(self.reach, reach, self.top)]
        return self


# parts of the picture (x, y, size) to search for a body: the whole, then closer cuts, because small people are missed
CUTS = ((0, 0, 1), (.125, .05, .75), (.25, .05, .75), (0, .05, .75))


class GestureTracker:
    """Pictures in, arm control values out. Needs mediapipe with mp.solutions (< 0.10.22)."""

    def __init__(self):
        import mediapipe as mp
        self.hands = mp.solutions.hands.Hands(max_num_hands=2, model_complexity=1, min_detection_confidence=0.55, min_tracking_confidence=0.55)
        self.body = mp.solutions.pose.Pose(model_complexity=1, min_detection_confidence=0.55, min_tracking_confidence=0.55)
        # a second look at the area around the wrist, for a hand that is small in the picture
        self.closer = mp.solutions.hands.Hands(static_image_mode=True, max_num_hands=2, model_complexity=1, min_detection_confidence=0.5)
        self.reset()

    def reset(self):
        self.hands.reset()                                  # forget where the hand and body were
        self.body.reset()
        self.f, self.mode = {}, None
        self.fingers, self.cut, self.missed = Calibration(), 0, 0
        self.pinch, self.fist, self.side, self.spot, self.ref, self.sizes = False, False, None, None, None, []
        self.arm = ArmReach()
        self.lean0, self.lean, self.bones, self.side0, self.sides, self.held = None, 0.0, None, None, [], [0.0] * 5
        self.place, self.place0 = None, None                # where the 3D arm puts the hand, and where it started
        self.leans, self.far, self.odd, self.limb = [], None, 0, None   # far: last (hand distance, time, cut off by the edge)

    def smooth(self, name, x, t, **k):
        return self.f.setdefault(name, OneEuro(**k))(x, t)

    def _hand(self, res, near):
        """The hand closest to `near` (or the largest): (image points, world points) or None."""
        if not res.multi_hand_landmarks:
            return None
        best = None
        for a, b in zip(res.multi_hand_landmarks, res.multi_hand_world_landmarks):
            img = [(p.x, p.y) for p in a.landmark]
            d = math.dist(near, img[0]) if near else -math.dist(img[0], img[9])
            if best is None or d < best[0]:
                best = (d, img, [(p.x, p.y, p.z) for p in b.landmark])
        return best

    def _parts(self, limb, wrist, h, body, aspect, t):
        """The angles of the user's arm in degrees, or None in the first half second."""
        joint, elbow, seen, dirs = limb
        hand, face = None, 0.0
        if h:
            _, img, world = h
            face, d = facing(world), 100 * START_CM / VIEW_CM / max(palm_scale(world, img, aspect), 1e-6)
            # a hand much nearer or further than the arm just was is misread, unless it stays there
            self.odd = self.odd + 1 if self.place and abs(d - (body[1] - self.place[2])) > 25 and face > 0.45 else 0
            if 0 < self.odd < 8:
                h, face = None, 0.0
            else:
                seen, hand = (*wrist, 1.0), (d, min(max((face - 0.45) / 0.3, 0), 1))
                if face > 0.6:
                    self.far = (d, t, any(not 0.03 < c < 0.97 for q in img for c in q))
        if not h and self.far and self.far[0] > 38:         # out of sight: it is still about as far away as before
            hand = (self.far[0], 0.8 if self.far[2] else 0.8 * math.exp(-(t - self.far[1]) / 0.7))
        # when the wrist is hard to see or has just left the picture, trust the last pose more than the picture
        blind = not h and self.bones is not None and (seen[2] < 0.1 or bool(self.far and self.far[2] and t - self.far[1] < 3))
        if blind:
            seen = (*seen[:2], 0.25 * seen[2])
        a, b = self.bones = fit_arm(joint, body[1], elbow, seen, hand, dirs, self.bones, sig=(0.03, 0.02, 5.0, 1.0 if blind else 0.5, 0.12 if blind else 0.4))
        x, _, z = self.place = [UPPER * p + FORE * q for p, q in zip(a, b)]
        if self.side0 is None:                              # sideways is measured from where the hand started
            self.sides = [v for v in self.sides if abs(v[0] - x) < 5] + [(x, z)]
            if len(self.sides) < START_FRAMES:
                return None
            self.side0 = swing_angle(*(sorted(c)[len(c) // 2] for c in zip(*self.sides)))
            self.place0 = self.place
        if face > 0.6 and not self.fist:                    # from the edge, as a fist or out of sight, the wrist cannot be read
            lean = hand_lean(world) - (90 - slope(b))       # against the forearm, so raising the arm does not bend the wrist
            if len(self.leans) < START_FRAMES:
                self.leans.append(lean)
                self.lean0 = sorted(self.leans)[len(self.leans) // 2]
            self.lean = min(max(1.3 * (lean - self.lean0), -60.0), 60.0)
        else:
            self.lean *= 0.9
        out = dict(swing=swing_angle(x, z) - self.side0, lift=90 + slope(a), slope=slope(b), lean=self.lean)
        return {k: self.smooth(k, v, t, **(dict(cutoff=0.6, beta=0.01) if k == "lean" else dict(cutoff=2.0, beta=0.08))) for k, v in out.items()}

    def _look_closer(self, rgb, near, k=0.45):
        H, W = rgb.shape[:2]
        x, y = (min(max(c - k * f, 0), 1 - k) for c, f in zip(near, (0.5, 0.6)))        # fingers are usually above the wrist
        part = rgb[int(y * H):int((y + k) * H), int(x * W):int((x + k) * W)].copy()
        h = self._hand(self.closer.process(part), ((near[0] - x) / k, (near[1] - y) / k))
        if not h or h[0] * k > 0.12:
            return None
        return h[0] * k, [(x + k * u, y + k * v) for u, v in h[1]], h[2]

    def update(self, rgb, mode, t=None):
        """rgb: mirrored picture. Returns a dict for the page; "ok" is False while something is missing."""
        t = time.monotonic() if t is None else t
        if mode != self.mode:                               # the hand is now nearer or further away: learn it again
            self.reset()
            self.mode = mode
        aspect = rgb.shape[1] / rgb.shape[0]
        out = dict(mode=mode, ok=False, hand=None, arm=None, hint="")
        near, body, wrist, limb = self.spot, None, None, None
        seen_hands = POOL.submit(self.hands.process, rgb)
        if mode == "arm":
            H, W = rgb.shape[:2]
            cx, cy, k = CUTS[self.cut]
            part = rgb[int(cy * H):int(cy * H) + int(k * H), int(cx * W):int(cx * W) + int(k * W)].copy()
            r = self.body.process(part)
            if r.pose_landmarks:
                lm = r.pose_landmarks.landmark
                for p in lm:
                    p.x, p.y = cx + k * p.x, cy + k * p.y
                seen = [min(lm[11].visibility, lm[12].visibility, lm[15 + s].visibility) for s in (0, 1)]   # no elbow needed
                if not upright([(p.x * aspect, p.y) for p in lm]):          # a close-up hand can look like a body
                    seen = [0, 0]
                if self.side is None or seen[self.side] < 0.3:
                    ok = [s for s in (0, 1) if seen[s] > 0.5]
                    if ok and self.side not in ok:
                        self.side = min(ok, key=lambda s: lm[15 + s].y)      # the raised arm
                if self.side is not None and max(seen) > 0.3:
                    wd = [(p.x, p.y, p.z) for p in r.pose_world_landmarks.landmark]
                    mid = [((lm[11].x + lm[12].x) / 2 - 0.5) * aspect, (lm[11].y + lm[12].y) / 2 - 0.5]
                    wide = math.dist((lm[11].x * aspect, lm[11].y), (lm[12].x * aspect, lm[12].y))
                    far = START_CM / VIEW_CM * 100 * norm(sub(wd[11], wd[12])) / max(wide, 1e-6)
                    if self.arm.start:                      # turning narrows the shoulders; that is not a step back
                        far = self.arm.body[1]
                    mid = tuple(self.smooth("mid%d" % i, m, t, cutoff=0.5, beta=0.2) for i, m in enumerate(mid))
                    P = lambda i: ((lm[i].x - 0.5) * aspect, lm[i].y - 0.5)
                    sure = lambda i: max(0.05, lm[i].visibility ** 2 * (1 if 0 < lm[i].x < 1 and 0 < lm[i].y < 1 else 0.5))
                    I, J, K = 11 + self.side, 13 + self.side, 15 + self.side
                    way = lambda a, b: [(p - q) / max(norm(sub(wd[b], wd[a])), 1e-6) * k for p, q, k in zip(wd[b], wd[a], (1, -1, -1))]
                    joint = tuple(self.smooth("joint%d" % i, x, t, cutoff=0.8, beta=0.2) for i, x in enumerate(P(I)))
                    limb = (joint, (*P(J), sure(J)), (*P(K), 0.6 * sure(K)), (way(I, J), way(J, K)))
                    body = (mid, self.smooth("far", far, t, cutoff=0.5, beta=0.0), self.smooth("guess", forward_guess(wd, self.side), t, cutoff=0.8, beta=0.02))
                    if seen[self.side] > 0.3:
                        wrist = (lm[15 + self.side].x, lm[15 + self.side].y)
                        near = wrist
                    out["armPoints"], out["ok"] = [(lm[i + self.side].x, lm[i + self.side].y) for i in (11, 13, 15)], True
            self.missed = 0 if out["ok"] else self.missed + 1
            if self.missed >= 3:                            # look at another part of the picture
                self.cut, self.missed = (self.cut + 1) % len(CUTS), 0
            if not out["ok"]:
                out["hint"] = "Sit back until both shoulders and your hand are in the picture"
        h = self._hand(seen_hands.result(), near)
        if h and mode == "arm" and (near is None or h[0] > 0.2):
            h = None                                        # that is the other hand
        if not h and mode == "arm" and near:
            h = self._look_closer(rgb, near)
        if h:
            _, img, world = h
            self.spot = img[0]
            bends, self.pinch = finger_bends(world, self.pinch, finger_reach(img, aspect), self.fingers.update(world, finger_reach(img, aspect)), self.fist)
            self.fist = min(bends[1:]) == FIST
            bends = [self.smooth("finger%d" % i, b, t, cutoff=2.0, beta=2.0) for i, b in enumerate(bends)]
            if mode == "arm":                               # a finger cut off by the edge of the picture keeps its last value
                for i in range(5):
                    if all(0.01 < c < 0.99 for p in img[4 * i + 2:4 * i + 5] for c in p):
                        self.held[i] = bends[i]
                bends = [max(b, OPEN) if i == 0 and not self.fist else b for i, b in enumerate(self.held)]
            u, v, size, tilt = palm_pose(img, aspect)
            sizes = (size, palm_scale(world, img, aspect))
            if self.ref is None:                            # distance is measured from where the hand started
                self.sizes = [s for s in self.sizes if abs(s[0] / size - 1) < 0.12] + [sizes]
                if len(self.sizes) >= START_FRAMES:
                    self.ref = [max(sorted(c)[len(c) // 2], 1e-9) for c in zip(*self.sizes)]
            # either measure can shrink when the hand turns or closes, so take the larger
            near = max(s / r for s, r in zip(sizes, self.ref)) if self.ref else 1.0
            near = min(max(self.smooth("near", near, t, **(dict(cutoff=1.5, beta=2.0) if mode == "arm" else dict(cutoff=0.8, beta=0.8))), 0.4), 3.0)
            u, v = self.smooth("u", u, t), self.smooth("v", v, t)
            out["hand"] = dict(points=img, bends=bends, pinch=self.pinch, u=u, v=v, near=near,
                               move=palm_move(u, v, near, aspect) if self.ref else None, tilt=self.smooth("tilt", tilt, t, **(dict(cutoff=2.0, beta=0.08) if mode == "arm" else dict(cutoff=1.0, beta=0.02))))
            if mode == "palm":
                out["ok"] = True
        if mode == "arm":
            if h:
                wrist = img[0]                              # the hand tracker finds the wrist more exactly
            if wrist and (h or body):
                wrist = ((wrist[0] - 0.5) * aspect, wrist[1] - 0.5)
                m = self.arm.update(wrist, near if h and self.ref else None, facing(world) if h else 0.0, body)
                if limb:
                    self.limb = (limb, t)
                elif self.limb and self.bones and h and t - self.limb[1] < 3:       # body hidden behind the hand: go by the hand
                    (joint, elbow, _, _), body = self.limb[0], self.arm.body
                    limb = (joint, (*elbow[:2], 0.05), (*wrist, 0.05), self.bones)
                parts = self._parts(limb, wrist, h, body, aspect, t) if limb else None
                if m and parts and not h:                   # hand too close or cut off: go by the 3D arm
                    m = sub(self.place, self.place0)
                m = m and [self.smooth("move%d" % i, v, t, cutoff=1.5, beta=0.2) for i, v in enumerate(m)]
                out["arm"] = dict(move=m, parts=parts)
                out["ok"] = self.arm.body is not None
            else:
                out["ok"] = False
        if not h and mode == "palm":
            out["hint"] = "Show your open palm to the camera"
        elif not h and out["ok"]:
            out["hint"] = "Arm tracked. Turn your hand to the camera to move the fingers"
        return out
