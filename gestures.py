# gestures.py -- owner: Member 1 (Vision Engineer, "Eyes")
"""Two ways to control the arm with the camera, using all 21 hand points and the user's arm.

palm mode : the palm moves the arm, its tilt rolls the hand, each finger moves the matching robot finger.
arm mode  : the user's shoulder, elbow and hand drive the robot's shoulder, elbow and hand.

vision.py keeps its simple fingertip tracker for main.py; this module is used by sim_browser.py.
The maths needs no camera and is tested in tests/test_gestures.py. Image points are mirrored, 0..1, y down.

Finger values are "bend" values c, the same as in cad/export_web.py:
    0 straight, 0.15 relaxed open, 0.6 pinch, 1 fist        (thumb: 0.15 open to 0.6 across the palm)
"""
import math
import time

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
PINCH_ON, PINCH_OFF = 0.38, 0.55        # thumb tip to index tip, in palm widths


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


def finger_bends(world, pinching=False, reach=None, cal=None):
    """21 hand points in metres -> ([thumb, index, middle, ring, little] bend values, pinching).

    Two clues are used for each finger and the larger bend wins: the joint angles, which are weak when the
    palm faces the camera, and how much shorter the finger looks than when it was straight (reach).
    """
    cal = cal or Calibration()
    out = []
    for i, f in enumerate(FINGERS[1:]):
        bend = (total_bend(world, f) - cal.rest[i]) / (FULL - cal.rest[i]) * BEND[f][3]
        if reach:
            bend = max(bend, interp(reach[i] / cal.reach[i], *SHORTER))
        out.append(interp(bend, BEND[f], (0, OPEN, PINCH, FIST)))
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


def upright(p):
    """True if the body points look like a person facing the camera: head above two level shoulders."""
    a, b = p[11], p[12]
    return p[0][1] < min(a[1], b[1]) and abs(a[1] - b[1]) < 0.6 * abs(a[0] - b[0])


def arm_pose(world, img, side, aspect):
    """Body points -> how the user's arm is held. side 0 or 1 picks the arm."""
    s, e, w = (world[i + side] for i in (11, 13, 15))
    S, E, W = ((img[i + side][0] * aspect, img[i + side][1]) for i in (11, 13, 15))
    upper, fore = sub(e, s), sub(w, e)
    reach = max(norm(upper) + norm(fore), 1e-6)
    flat = max(norm(sub(E, S)) + norm(sub(W, E)), 1e-6)
    a1 = math.degrees(math.atan2(S[1] - E[1], E[0] - S[0]))
    a2 = math.degrees(math.atan2(E[1] - W[1], W[0] - E[0]))
    return dict(lift=angle(upper, (0, 1, 0)), elbow=180.0 - angle(upper, fore), side=max(-1.0, min(1.0, (w[0] - s[0]) / reach)),
                out=max(-1.0, min(1.0, (W[0] - S[0]) / flat)), flat1=a1, flat2=(a2 - a1 + 180) % 360 - 180)


class Calibration:
    """Learns the user's open hand: from the first 15 pictures, then from any straighter finger."""

    def __init__(self):
        self.first, self.rest, self.reach, self.thumb = [], [REST] * 4, [0.95, 1.05, 0.97, 0.79], 1.6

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
            self.reach = [r + .1 * (min(v, 1.3) - r) if v > r else r for r, v in zip(self.reach, reach)]
        return self


# parts of the picture (x, y, size) to search for a body: the whole, then closer cuts, because small people are missed
CUTS = ((0, 0, 1), (.125, .05, .75), (.25, .05, .75), (0, .05, .75))


class GestureTracker:
    """Pictures in, arm control values out. Needs mediapipe with mp.solutions (< 0.10.22)."""

    def __init__(self):
        import mediapipe as mp
        self.hands = mp.solutions.hands.Hands(max_num_hands=2, model_complexity=1, min_detection_confidence=0.55, min_tracking_confidence=0.55)
        self.body = mp.solutions.pose.Pose(model_complexity=1, min_detection_confidence=0.55, min_tracking_confidence=0.55)
        self.reset()

    def reset(self):
        self.f, self.mode = {}, None
        self.fingers, self.cut, self.missed = Calibration(), 0, 0
        self.pinch, self.side, self.spot, self.ref, self.sizes = False, None, None, None, []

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

    def update(self, rgb, mode, t=None):
        """rgb: mirrored picture. Returns a dict for the page; "ok" is False while something is missing."""
        t = time.monotonic() if t is None else t
        if mode != self.mode:                               # the hand is now nearer or further away: learn it again
            self.reset()
            self.mode = mode
        aspect = rgb.shape[1] / rgb.shape[0]
        out = dict(mode=mode, ok=False, hand=None, arm=None, hint="")
        near = self.spot
        if mode == "arm":
            H, W = rgb.shape[:2]
            cx, cy, k = CUTS[self.cut]
            part = rgb[int(cy * H):int(cy * H) + int(k * H), int(cx * W):int(cx * W) + int(k * W)].copy()
            r = self.body.process(part)
            if r.pose_landmarks:
                lm = r.pose_landmarks.landmark
                for p in lm:
                    p.x, p.y = cx + k * p.x, cy + k * p.y
                seen = [min(lm[i + s].visibility for i in (11, 13, 15)) for s in (0, 1)]
                if not upright([(p.x * aspect, p.y) for p in lm]):          # a close-up hand can look like a body
                    seen, self.side = [0, 0], None
                if self.side is None or seen[self.side] < 0.4:
                    ok = [s for s in (0, 1) if seen[s] > 0.5]
                    self.side = min(ok, key=lambda s: lm[15 + s].y) if ok else None      # the raised arm
                if self.side is not None:
                    img = [(p.x, p.y) for p in lm]
                    a = arm_pose([(p.x, p.y, p.z) for p in r.pose_world_landmarks.landmark], img, self.side, aspect)
                    for k in ("lift", "elbow", "flat1", "flat2"):
                        if k.startswith("flat") and k in self.f and self.f[k].x is not None:     # keep angles continuous
                            a[k] = self.f[k].x + (a[k] - self.f[k].x + 180) % 360 - 180
                        a[k] = self.smooth(k, a[k], t, cutoff=1.0, beta=0.02)
                    for k in ("side", "out"):
                        a[k] = self.smooth(k, a[k], t)
                    a["right"] = img[11 + self.side][0] > img[12 - self.side][0]
                    out["arm"], out["armPoints"] = a, [img[i + self.side] for i in (11, 13, 15)]
                    near, out["ok"] = img[15 + self.side], True
            self.missed = 0 if out["ok"] else self.missed + 1
            if self.missed >= 3:                            # look at another part of the picture
                self.cut, self.missed = (self.cut + 1) % len(CUTS), 0
            if not out["ok"]:
                out["hint"] = "Move back until your shoulder, elbow and hand are all in the picture"
        h = self._hand(self.hands.process(rgb), near)
        if h and mode == "arm" and (near is None or h[0] > 0.2):
            h = None                                        # that is the other hand
        if h:
            _, img, world = h
            self.spot = img[0]
            bends, self.pinch = finger_bends(world, self.pinch, finger_reach(img, aspect), self.fingers.update(world, finger_reach(img, aspect)))
            bends = [self.smooth("finger%d" % i, b, t, cutoff=2.0, beta=1.0) for i, b in enumerate(bends)]
            u, v, size, tilt = palm_pose(img, aspect)
            size = self.smooth("size", size, t, cutoff=0.8, beta=0.4)
            if self.ref is None:                            # distance is measured from where the hand started
                self.sizes.append(size)
                if len(self.sizes) >= 12:
                    self.ref = sorted(self.sizes)[len(self.sizes) // 2]
            out["hand"] = dict(points=img, bends=bends, pinch=self.pinch, u=self.smooth("u", u, t), v=self.smooth("v", v, t),
                               near=size / self.ref if self.ref else 1.0, tilt=self.smooth("tilt", tilt, t, cutoff=1.0, beta=0.02))
            if mode == "palm":
                out["ok"] = True
        elif mode == "palm":
            out["hint"] = "Show your open palm to the camera"
        elif out["ok"]:
            out["hint"] = "Arm tracked. Turn your hand to the camera to move the fingers"
        return out
