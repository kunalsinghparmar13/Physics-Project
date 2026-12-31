# gestures.py -- owner: Member 1 (Vision Engineer, "Eyes")
"""Control the arm with the palm of one hand, using all 21 hand points of the camera picture.

The palm's movement right, up and forward moves the robot hand the same way, its sideways tilt rolls the hand, and
tipping the fingers towards the camera bends the wrist. Each finger moves the matching robot finger. Movements count from a start pose learned in the first second.

vision.py keeps its simple fingertip tracker for main.py; this module is used by sim_browser.py.
The maths needs no camera and is tested in tests/test_gestures.py. Image points are mirrored, 0..1, y down.

Finger values are "bend" values c, the same as in cad/export_web.py:
    0 straight, 0.15 relaxed open, 0.6 pinch, 1 fist        (thumb: 0.15 open to 0.6 across the palm, 0 folded over a fist)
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
FOLDED = 0.0                            # thumb value while the hand is a fist
FIST_ON, FIST_OFF = (105, 120), (85, 100)   # least bend of the index finger, and of the other three on average, degrees
THUMB_UP = 0.75                         # fist with the thumb further than this from the index tip, in palm widths: thumb stays out
PINCH_ON, PINCH_OFF = 0.38, 0.55        # thumb tip to index tip, in palm widths
START_CM, VIEW_CM = 50.0, 41.0          # usual distance of the hand, and the height a webcam sees there
SIDE_CM, TOP_CM = 8.7, 10.3             # room the hand itself needs at the side and at the top of the picture
# change of the palm's measured slope -> how far the fingers are really tipped towards the camera, degrees. Below 9 it can be
# an effect of the hand's place in the picture. Tipping them away from the camera cannot be measured well enough to use.
TIP = ((9, 21, 32, 47), (0, 25, 40, 50))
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


def picture_edge(u, v, near, aspect):
    """How far the palm is from the middle towards the side (-1 left, 1 right) and the top (1) of the picture, where
    1 is as far as the whole hand still fits in."""
    side = (u - 0.5) / max(0.5 - SIDE_CM / VIEW_CM * near / aspect, 0.15)
    top = (0.5 - v) / max(0.5 - TOP_CM / VIEW_CM * near, 0.22)
    return max(-1.0, min(1.0, side)), max(-1.0, min(1.0, top))


def palm_slope(world):
    """Slope of the palm from wrist to middle knuckle in degrees, + = knuckles nearer the camera."""
    d = sub(world[9], world[0])
    return math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))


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


class GestureTracker:
    """Pictures in, arm control values out. Needs mediapipe with mp.solutions (< 0.10.22)."""

    def __init__(self):
        import mediapipe as mp
        self.hands = mp.solutions.hands.Hands(max_num_hands=2, model_complexity=1, min_detection_confidence=0.55, min_tracking_confidence=0.55)
        self.reset()

    def reset(self):
        self.hands.reset()                                  # forget where the hand was
        self.f, self.fingers = {}, Calibration()
        self.pinch, self.fist, self.spot, self.ref, self.sizes = False, False, None, None, []
        self.slopes, self.level, self.tip = [], None, 0.0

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

    def update(self, rgb, t=None):
        """rgb: mirrored picture. Returns a dict for the page; "ok" is False while no hand is seen."""
        t = time.monotonic() if t is None else t
        aspect = rgb.shape[1] / rgb.shape[0]
        h = self._hand(self.hands.process(rgb), self.spot)
        if not h:
            return dict(ok=False, hand=None, hint="Show your open palm to the camera")
        _, img, world = h
        self.spot = img[0]
        reach = finger_reach(img, aspect)
        bends, self.pinch = finger_bends(world, self.pinch, reach, self.fingers.update(world, reach), self.fist)
        self.fist = min(bends[1:]) == FIST
        bends = [self.smooth("finger%d" % i, b, t, cutoff=2.0, beta=2.0) for i, b in enumerate(bends)]
        u, v, size, tilt = palm_pose(img, aspect)
        sizes = (size, palm_scale(world, img, aspect))
        if self.ref is None:                                # distance is measured from where the hand started
            self.sizes = [s for s in self.sizes if abs(s[0] / size - 1) < 0.12] + [sizes]
            self.slopes = (self.slopes + [palm_slope(world)])[-START_FRAMES:]
            if len(self.sizes) >= START_FRAMES:
                self.level = sorted(self.slopes)[len(self.slopes) // 2]
                self.ref = [max(sorted(c)[len(c) // 2], 1e-9) for c in zip(*self.sizes)]
        # either measure can shrink when the hand turns or closes, so take the larger
        near = max(s / r for s, r in zip(sizes, self.ref)) if self.ref else 1.0
        near = min(max(self.smooth("near", near, t, cutoff=0.8, beta=0.8), 0.4), 3.0)
        u, v = self.smooth("u", u, t), self.smooth("v", v, t)
        if self.ref and not self.pinch and sum(bends[1:]) < 2.0:            # a closing hand keeps its last tip
            self.tip = interp(palm_slope(world) - self.level, *TIP)
        side, top = picture_edge(u, v, near, aspect)
        return dict(ok=True, hint="", hand=dict(points=img, bends=bends, pinch=self.pinch, u=u, v=v, near=near, side=side, top=top,
                    tip=self.smooth("tip", self.tip, t, cutoff=1.0, beta=0.02),
                    move=palm_move(u, v, near, aspect) if self.ref else None, tilt=self.smooth("tilt", tilt, t, cutoff=1.0, beta=0.02)))
