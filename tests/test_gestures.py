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


def reach_test(moves, face=1.0):
    """Moves in cm (right, up, forward) from a start 80 cm from the camera, shoulders 110 cm away -> what ArmReach says."""
    f, a, out = G.START_CM / G.VIEW_CM, G.ArmReach(), None
    for m, n in [((0, 0, 0), 20)] + [(m, 40) for m in moves]:
        d = 80 - m[2]
        for _ in range(n):
            out = a.update((m[0] * f / d, (15 - m[1]) * f / d), 80 / d, face if any(m) else 1.0, ((0.0, 0.0), 110.0, 30.0 + (m[2] if face < .5 else 0)))
    return out


def test_whole_arm_directions_do_not_mix():
    for m in ((20, 0, 0), (0, 20, 0), (0, 0, 25), (-15, -10, -20)):
        assert max(abs(a - b) for a, b in zip(reach_test([m]), m)) < .1, m
        assert max(abs(a - b) for a, b in zip(reach_test([m], face=0.0), m)) < .1, m     # palm turned away: body points


def test_leaning_sideways_is_not_an_arm_movement():
    f, a = G.START_CM / G.VIEW_CM, G.ArmReach()
    for _ in range(20):
        a.update((0, 0), 1.0, 1.0, ((0.0, -.1), 80.0, 0.0))
    x = a.update((10 * f / a.start["d"], 0), 1.0, 1.0, ((10 * f / 80, -.1), 80.0, 0.0))
    assert max(abs(v) for v in x) < 1e-6


def test_a_far_hand_does_not_spoil_the_calibration():
    c = G.Calibration()
    for _ in range(15):
        c.update(hand(), [.9, 1, .9, .7])
    for _ in range(200):
        c.update(hand(), [1.2, 1.3, 1.2, 1])
    assert all(abs(a / b - 1.05) < 1e-3 for a, b in zip(c.reach, [.9, 1, .9, .7]))


def test_start_pose_waits_for_an_open_palm():
    a = G.ArmReach()
    for near, face in ((None, 0.0), (1.0, 0.2)):
        for _ in range(100):
            assert a.update((0, 0), near, face, ((0.0, -.1), 110.0, 30.0)) is None
    for _ in range(G.START_FRAMES):
        out = a.update((0, 0), 1.0, 0.9, ((0.0, -.1), 110.0, 30.0))
    assert out == (0, 0, 0)


def test_arm_fit_finds_the_bones():
    f, ds, sh = G.START_CM / G.VIEW_CM, 75.0, (0.15, 0.2)
    unit = lambda up, side: (math.cos(math.radians(up)) * math.sin(math.radians(side)), math.sin(math.radians(up)), math.cos(math.radians(up)) * math.cos(math.radians(side)))
    for lift, up in ((80, 85), (80, 45), (90, 10), (40, 45), (20, 0)):
        a, b = unit(lift - 90, 25), unit(up, -10)
        see = lambda p: ((sh[0] * ds / f + p[0]) * f / (ds - p[2]), -(-sh[1] * ds / f + p[1]) * f / (ds - p[2]))
        e = [G.UPPER * v for v in a]
        w = [p + G.FORE * v for p, v in zip(e, b)]
        rough = (unit(lift - 100, 10), unit(up - 15, 0))                    # the body tracker is only roughly right
        for hand in ((ds - w[2], 1.0), None):
            q, r = G.fit_arm(sh, ds, (*see(e), 1.0), (*see(w), 1.0), hand, rough)
            assert abs(90 + G.slope(q) - lift) < 6 and abs(G.slope(r) - up) < (4 if hand else 13), (lift, up, hand, 90 + G.slope(q), G.slope(r))


def test_swing_is_read_as_the_direction_from_the_shoulder():
    for deg in (-40, -15, 0, 25, 45):
        x, z = 45 * math.sin(math.radians(deg)), 45 * math.cos(math.radians(deg))
        assert abs(G.swing_angle(x, z) - deg) < 5
    assert abs(G.swing_angle(2, 0)) < 25            # hand at the shoulder: a small shake is not a big swing


class NoCamera:
    def reset(self):
        pass


def arm_tracker():
    t = G.GestureTracker.__new__(G.GestureTracker)
    t.hands = t.body = NoCamera()
    t.reset()
    return t


def seen_arm(up, fore, ds=85.0):
    """What the camera sees of an arm: shoulder, elbow and wrist in picture heights, and the hand's distance."""
    f, at = G.START_CM / G.VIEW_CM, (0.0, 8.0)
    see = lambda p: ((at[0] + p[0]) * f / (ds - p[2]), -(at[1] + p[1]) * f / (ds - p[2]))
    e = [G.UPPER * x for x in up]
    w = [a + G.FORE * x for a, x in zip(e, fore)]
    return see((0, 0, 0)), see(e), see(w), ds - w[2]


def run_arm(t, up, fore, start, n, hand=True, wrist=None):
    """Feeds n pictures; the hand is a flat palm that leans exactly as much as the forearm (a straight wrist)."""
    joint, elbow, w, d = seen_arm(up, fore)
    c, s = fore[1], fore[2]
    world = [(x, -y * c, -y * s) for x, y in [(0, 0)] + [(0, 0)] * 4 + [(-.03, .09)] * 4 + [(0, .09)] * 4 + [(.02, .085)] * 4 + [(.035, .08)] * 4]
    k = G.START_CM / G.VIEW_CM * 100 / d
    img = [((w[0] + p[0] * k) + .5, w[1] + p[1] * k + .5) for p in world]
    for i in range(n):
        out = t._parts((joint, (*elbow, .8), (*(wrist or w), .6), (up, fore)), w, (0, img, world) if hand else None, ((0, 0), 85.0, 0), 1.0, start + i / 15)
    return out


UP, LEVEL = (0.0, -.87, .5), (0.0, .34, .94)


def test_raising_the_forearm_does_not_bend_the_wrist():
    t = arm_tracker()
    a = run_arm(t, UP, (0.0, .64, .77), 0, 30)
    b = run_arm(t, UP, (0.0, .94, .34), 2, 30)
    assert b["slope"] - a["slope"] > 15 and abs(b["lean"] - a["lean"]) < 12


def test_arm_stays_up_when_the_hand_leaves_the_top_of_the_picture():
    t = arm_tracker()
    up = run_arm(t, (0.0, -.3, .95), (0.0, .94, .34), 0, 30)
    t.far = (*t.far[:2], True)                              # the fingers were cut off by the edge
    lost = run_arm(t, (0.0, -.3, .95), (0.0, .94, .34), 2, 15, hand=False)
    assert abs(lost["slope"] - up["slope"]) < 12


def test_small_sideways_move_is_a_small_turn():
    assert abs(G.swing_angle(-9, 7) - G.swing_angle(4, 13)) < 35
    assert abs(G.swing_angle(25, 45) - 29) < 3              # an outstretched arm still turns fully
