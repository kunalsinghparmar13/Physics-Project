"""Finger, palm and arm maths on made-up points. No camera and no mediapipe needed."""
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


def test_only_an_upright_person_counts_as_a_body():
    p = [(0, 0)] * 33
    p[0], p[11], p[12] = (.5, .3), (.7, .5), (.3, .52)
    assert G.upright(p)
    p[11] = (.4, .9)
    assert not G.upright(p)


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


def body(sh, el, wr):
    w = [(0, 0, 0)] * 33
    w[11], w[13], w[15] = sh, el, wr
    return w


def test_arm_angles():
    hang = body((.2, -.5, 0), (.2, -.2, 0), (.2, .05, 0))
    a = G.arm_pose(hang, hang, 0, 1)
    assert a["lift"] < 1 and a["elbow"] > 179 and abs(a["flat1"] + 90) < 1 and abs(a["flat2"]) < 1
    bent = body((.2, -.5, 0), (.5, -.5, 0), (.5, -.75, 0))        # upper arm out to the side, forearm up
    a = G.arm_pose(bent, bent, 0, 1)
    assert abs(a["lift"] - 90) < 1 and abs(a["elbow"] - 90) < 1 and abs(a["flat1"]) < 1 and abs(a["flat2"] - 90) < 1 and a["side"] > .5


def test_filter_steadies_noise_and_follows_movement():
    random.seed(1)
    f = G.OneEuro()
    still = [f(.5 + random.gauss(0, .004), i / 30) for i in range(120)][30:]
    assert max(still) - min(still) < .012
    f = G.OneEuro()
    out = [f(min(1, max(0, (i - 10) / 10)), i / 30) for i in range(40)]
    assert out[-1] > .97 and out[22] > .75                         # catches a fast move within about 0.1 s
