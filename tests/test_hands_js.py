"""web/hands.js must give the same values as gestures.py. Needs node; skipped without it."""
import json
import math
import os
import random
import shutil
import subprocess

import pytest

import gestures as G

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
A = 16 / 9


def hand(curl, thumb, tip, tilt, x, y, near, rng, pinch=False):
    """21 made-up points: every finger curls by curl[i] degrees per joint, then the hand is tipped, tilted and placed."""
    base = [(-.036, .085), (-.012, .09), (.012, .085), (.034, .075)]
    w = [(0, 0, 0), (-.03, .02, -.01), (-.05, .04, -.015), (-.05 + .02 * thumb, .065, -.02), (-.06 + .05 * thumb, .09 - .01 * thumb, -.025)]
    for (bx, by), c in zip(base, curl):
        p, a = [bx, by, 0.0], 0.0
        w.append(tuple(p))
        for length in (.04, .025, .02):
            a += math.radians(c)
            p = [p[0], p[1] + length * math.cos(a), p[2] - length * math.sin(a)]
            w.append(tuple(p))
    if pinch:
        w[4] = (w[8][0] + .01, w[8][1], w[8][2])
    s, c = math.sin(math.radians(tip)), math.cos(math.radians(tip))
    r, q = math.sin(math.radians(tilt)), math.cos(math.radians(tilt))
    out = []
    for X, Y, Z in w:
        Y, Z = Y * c + Z * s, Z * c - Y * s
        X, Y = X * q + Y * r, Y * q - X * r
        out.append([X + rng.gauss(0, .0004), -Y + rng.gauss(0, .0004), Z + rng.gauss(0, .0004)])
    return [[x + X * 2.4 * near / A, y + Y * 2.4 * near] for X, Y, _ in out], out


class Points:
    """Stands in for MediaPipe: gives prepared hands."""
    def process(self, hands):
        P = lambda pts: type("L", (), dict(landmark=[type("P", (), dict(x=p[0], y=p[1], z=p[-1]))() for p in pts]))()
        return type("R", (), dict(multi_hand_landmarks=[P(i) for i, _ in hands], multi_hand_world_landmarks=[P(w) for _, w in hands]))()

    def reset(self):
        pass


class Picture(list):
    shape = (900, 1600, 3)


@pytest.mark.skipif(not shutil.which("node"), reason="needs node")
def test_browser_tracker_gives_the_same_values(tmp_path):
    rng = random.Random(3)
    frames, t = [], 10.0
    for i in range(500):
        t += rng.choice((.03, .033, .05)) + (1.0 if i == 300 else 0)
        k = max(0, i - 40) / 40
        curl = [6 + (0 if i < 40 else 40 * (1 + math.sin(k * (1.3 + .2 * f)))) for f in range(4)]
        move = 0 if i < 20 else 1
        h = hand(curl, max(0, math.sin(k * 2)) * move, 45 * math.sin(k * .7) * move, 40 * math.sin(k * .9) * move,
                 .5 + .33 * math.sin(k) * move, .7 + .2 * math.sin(k * .6) * move, 1 + .4 * math.sin(k * .5) * move, rng, 350 < i < 430)
        hands = [] if 200 < i < 206 else [h]
        if 250 < i < 300:
            hands.insert(0, hand([10] * 4, 0, 0, 0, .15, .8, 1, rng))          # a second hand appears
        frames.append(dict(t=t, hands=hands))
    g = G.GestureTracker.__new__(G.GestureTracker)
    g.hands = Points()
    g.reset()
    want = [g.update(Picture(f["hands"]), f["t"]) for f in frames]
    pinches, fists = sum(bool(w["hand"] and w["hand"]["pinch"]) for w in want), sum(bool(w["hand"] and min(w["hand"]["bends"][1:]) > .95) for w in want)
    assert pinches > 5 and fists > 5                                           # the made-up movements must use every rule
    data = tmp_path / "frames.json"
    data.write_text(json.dumps(frames))
    code = tmp_path / "hands.mjs"
    code.write_text(open(os.path.join(ROOT, "web", "hands.js"), encoding="utf-8").read() + """
import {readFileSync} from 'node:fs';
const r = new HandReader();
console.log(JSON.stringify(JSON.parse(readFileSync(process.argv[2])).map(f => r.update(f.hands.map(([img, world]) => ({img, world})), 16 / 9, f.t))));
""")
    got = json.loads(subprocess.run(["node", str(code), str(data)], capture_output=True, text=True, check=True).stdout)
    for i, (a, b) in enumerate(zip(want, got)):
        assert a["ok"] == b["ok"] and a["hint"] == b["hint"]
        if a["hand"]:
            assert a["hand"].keys() == b["hand"].keys()
            for key, value in a["hand"].items():
                if key == "points":
                    value, other = [c for p in value for c in p], [c for p in b["hand"][key] for c in p]
                elif isinstance(value, (list, tuple)):
                    value, other = list(value), b["hand"][key]
                else:
                    value, other = [value], [b["hand"][key]]
                assert value == pytest.approx(other, abs=1e-9), f"{key} in picture {i}"
