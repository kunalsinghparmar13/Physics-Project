"""Finger and palm maths on made-up points. No camera and no mediapipe needed."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import gestures as G


def hand(bend=(0, 0, 0, 0), thumb_out=True):
    """Flat hand in metres: fingers up (-y), each finger bent by `bend` degrees at all three joints towards the camera."""
    p = [None] * 21
    p[0] = (0, 0, 0)
    for k, (f, x) in enumerate((("index", -.03), ("middle", -.01), ("ring", .01), ("little", .03))):
        ids, a = G.CHAINS[f], 0.0
        p[ids[1]] = q = (x, -.085, 0)
        base = math.atan2(x, .085)
        for i, L in zip(ids[2:], (.04, .025, .02)):
            a += math.radians(bend[k])
            q = (q[0] + L * math.cos(a) * math.sin(base), q[1] - L * math.cos(a) * math.cos(base), q[2] - L * math.sin(a))
            p[i] = q
    tip = (-.09, -.06, 0) if thumb_out else (0.0, -.05, -.02)
    for i, f in zip((1, 2, 3, 4), (.25, .5, .75, 1)):
        p[i] = tuple(v * f for v in tip)
    return p


def test_straight_hand_is_open():
    b, pinch = G.finger_bends(hand())
    assert not pinch and max(b[1:]) < .05 and b[0] == G.OPEN


def test_fist_closes_every_finger_and_thumb_stays_clear():
    b, pinch = G.finger_bends(hand((80, 80, 80, 80), thumb_out=False))
    assert not pinch and min(b[1:]) == G.FIST and b[0] <= G.THUMB_CLEAR


def test_closed_hand_is_a_fist_with_the_thumb_folded_not_a_pinch():
    for pinching in (False, True):                                # the thumb rests on the index finger, as in boxing
        b, pinch = G.finger_bends(hand((65,) * 4, thumb_out=False), pinching)
        assert b == [G.FOLDED] + [G.FIST] * 4 and not pinch
    b, _ = G.finger_bends(hand((65,) * 4))                        # thumbs up
    assert b == [G.OPEN] + [G.FIST] * 4


def test_fist_does_not_flicker():
    edge = hand((42,) * 4, thumb_out=False)                     # between the two limits
    assert min(G.finger_bends(edge, fist=True)[0][1:]) == G.FIST > max(G.finger_bends(edge, fist=False)[0][1:])


def test_each_finger_is_read_on_its_own():
    for k in range(4):
        bend = [0] * 4
        bend[k] = 75
        b, _ = G.finger_bends(hand(bend))
        assert b[1 + k] > .9 and all(v < .05 for i, v in enumerate(b[1:]) if i != k)


def test_more_bend_never_opens_a_finger():
    last = [-1] * 4
    for a in range(0, 90, 5):
        b, _ = G.finger_bends(hand((a,) * 4))
        assert all(n >= o - 1e-9 for n, o in zip(b[1:], last))
        last = b[1:]


def test_calibration_learns_the_users_open_hand():
    c = G.Calibration()
    slack = hand((25, 10, 10, 10))                                # this user's open index finger measures 75 degrees
    for _ in range(15):
        c.update(slack, [.9, 1, .9, .7])
    assert max(G.finger_bends(slack, cal=c)[0][1:]) < .05 and c.reach == [.9, 1, .9, .7]
    assert min(G.finger_bends(hand((80,) * 4), cal=c)[0][1:]) == G.FIST
    c = G.Calibration()
    for _ in range(15):                                           # started with a fist: do not learn it
        c.update(hand((80,) * 4), [.2] * 4)
    assert c.rest == [G.REST] * 4 and c.reach == G.Calibration().reach


def test_a_finger_that_looks_shorter_is_bent():
    r = G.Calibration().reach
    b, _ = G.finger_bends(hand(), reach=[r[0], r[1] * .5, r[2], r[3]])
    assert b[2] > .35 and max(b[1], b[3], b[4]) < .05


def test_pinch_with_hysteresis():
    p = hand((30, 0, 0, 0))
    w = G.norm(G.sub(p[5], p[17]))
    at = lambda g: p[:4] + [(p[8][0] - g * w, *p[8][1:])] + p[5:]
    assert G.finger_bends(at(.3))[1] and not G.finger_bends(at(.45))[1]
    assert G.finger_bends(at(.45), True)[1] and not G.finger_bends(at(.6), True)[1]
    assert G.finger_bends(at(.3))[0][:2] == [G.PINCH, G.PINCH]


def test_bends_do_not_depend_on_hand_direction_or_size():
    p = hand((20, 50, 70, 10))
    a, b = math.radians(40), math.radians(-25)
    q = []
    for x, y, z in p:
        x, y = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
        y, z = y * math.cos(b) - z * math.sin(b), y * math.sin(b) + z * math.cos(b)
        q.append((1.3 * x, 1.3 * y, 1.3 * z))
    assert all(abs(m - n) < 1e-6 for m, n in zip(G.finger_bends(p)[0], G.finger_bends(q)[0]))


def test_palm_position_size_and_tilt():
    img = [(.5 + x * 2 / (4 / 3), .6 + y * 2) for x, y, _ in hand()]
    u, v, size, tilt = G.palm_pose(img, 4 / 3)
    assert abs(u - .5) < .01 and .4 < v < .6 and size > .15 and abs(tilt) < 8
    lean = [(.5 - (y - .6) * .5 / (4 / 3) + 0, y) for _, y in img]
    assert G.palm_pose(lean, 4 / 3)[3] > 15


def test_filter_steadies_noise_and_follows_movement():
    random.seed(1)
    f = G.OneEuro()
    still = [f(.5 + random.gauss(0, .004), i / 30) for i in range(120)][30:]
    assert max(still) - min(still) < .012
    f = G.OneEuro()
    out = [f(min(1, max(0, (i - 10) / 10)), i / 30) for i in range(40)]
    assert out[-1] > .97 and out[22] > .75                         # catches a fast move within about 0.1 s


def test_palm_directions_do_not_mix():
    # the same palm, 10 cm to the right, seen from 50 cm and then from 40 cm: only "forward" may change
    far = G.palm_move(.5 + 10 / G.VIEW_CM * 3 / 4, .5, 1, 4 / 3)
    close = G.palm_move(.5 + 10 / G.VIEW_CM * 3 / 4 * 1.25, .5, 1.25, 4 / 3)
    assert abs(far[0] - 10) < 1e-6 and abs(close[0] - 10) < 1e-6 and far[2] == 0 and abs(close[2] - 10) < 1e-6
    assert G.palm_move(.5, .3, 1, 4 / 3)[1] > 0 and G.palm_move(.5, .5, .8, 4 / 3)[2] < 0


def test_a_far_hand_does_not_spoil_the_calibration():
    c = G.Calibration()
    for _ in range(15):
        c.update(hand(), [.9, 1, .9, .7])
    for _ in range(200):
        c.update(hand(), [1.2, 1.3, 1.2, 1])
    assert all(abs(a / b - 1.05) < 1e-3 for a, b in zip(c.reach, [.9, 1, .9, .7]))


class FakeHands:
    """Stands in for mediapipe: returns the hand it was given."""
    seen = None

    def reset(self):
        pass

    def process(self, rgb):
        P = lambda c: type("P", (), dict(zip("xyz", c)))
        L = lambda pts: [type("L", (), {"landmark": [P(p) for p in pts]})]
        img = self.seen and [((.5 + x * 1.8 * .75), .6 + y * 1.8) for x, y, _ in self.seen]
        return type("R", (), {"multi_hand_landmarks": img and L(img), "multi_hand_world_landmarks": img and L(self.seen)})


def test_tracker_learns_the_start_and_then_follows_the_palm():
    t = G.GestureTracker.__new__(G.GestureTracker)
    t.hands, rgb = FakeHands(), type("Picture", (), {"shape": (480, 640, 3)})
    t.reset()
    assert not t.update(rgb, 0)["ok"]                             # no hand yet
    t.hands.seen = hand()
    out = [t.update(rgb, i / 30)["hand"]["move"] for i in range(1, 41)]
    assert out[0] is None and max(abs(v) for v in out[-1][2:]) < .01
    t.hands.seen = [(x + .05, y, z) for x, y, z in hand()]        # 5 cm to the right
    for i in range(41, 100):
        now = t.update(rgb, i / 30)["hand"]["move"]
    assert now[0] - out[-1][0] > 2 and abs(now[2]) < .5


def test_picture_edge_is_full_where_the_hand_still_fits():
    a = 16 / 9
    assert G.picture_edge(.5, .5, 1, a) == (0, 0)
    assert G.picture_edge(.88, .5, 1, a)[0] > .99 and G.picture_edge(.12, .5, 1, a)[0] < -.99
    assert G.picture_edge(.5, .25, 1, a)[1] > .99
    assert G.picture_edge(.7, .5, 1.4, a)[0] > G.picture_edge(.7, .5, 1, a)[0]      # a nearer hand needs more room


def test_tipping_the_palm_forward_is_measured_from_the_start():
    def tipped(deg):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        return [(x, y * c + z * s, y * s + z * c) for x, y, z in hand()]
    assert abs(G.palm_slope(tipped(30)) - 30) < .5 and abs(G.palm_slope(tipped(-20)) + 20) < .5
    assert G.interp(8, *G.TIP) == 0 and G.interp(32, *G.TIP) == 40 and G.interp(-15, *G.TIP) == 0
