"""Parts table for the industrial-style SCARA with a two-jaw gripper. Pure Python, mm.

Shoulder, elbow and vertical-axis mechanics come from real_parts.py. This file adds the thick column,
the cast links, the hood, the cable and the gripper. The shape is this project's own design; the general
look (white, thick column, big hood, long shaft) follows industrial SCARA robots.
Everything is written with the floor at z = 130 like real_parts.py, then moved down by DROP.
"""
import math

import real_parts as P

# === CONSTANTS START ===
L1, L2 = P.L1, P.L2                          # 300 and 200, same as config.py
DROP = 130.0                                 # link 1 ends up at Z 295 to 325
COL_OD, COL_ID, FLANGE = 150.0, 138.0, 186.0
R_LINK1 = (52.0, 47.0)                       # shoulder end, elbow end
R_LINK2 = (45.0, 36.0)                       # elbow end, tool end
HOOD_GAP, HOOD_WALL, HOOD_Z = 0.2, 2.8, 476.0
QUILL = (328.0, 690.0)
DUCT_ANGLE = 225.0                           # fixed cable duct, in the one gap link 1 never sweeps
ARM, OPEN_DEG = 45.0, 45.0                   # gripper: arm length, swing from closed to open
GEAR_X, GEAR_Z, TEETH, MODULE = 12.0, 295.0, 16, 1.5
SIDE = (13.0, 10.0)                          # second pivot, seen from the first
PAD_Z = (207.0, 232.0)
# === CONSTANTS END ===

X = L1 + L2
JAW_Z = GEAR_Z - ARM
CONTACT_Z = sum(PAD_Z) / 2
SLOPE = (R_LINK2[0] - R_LINK2[1]) / L2       # sine of the taper angle
OLD_FRAMES = {"Base": (0, 0, 0), "J1_Shoulder": (0, 0, 425.0), "J2_Elbow": (L1, 0, 460.0), "J3_Quill": (X, 0, 380.0)}
PARENT = {"J1_Shoulder": "Base", "J2_Elbow": "J1_Shoulder", "J3_Quill": "J2_Elbow"}
for _n, _s in (("L", -1), ("R", 1)):
    OLD_FRAMES[f"Grip_{_n}_Arm"] = (X + _s * GEAR_X, 0, GEAR_Z)
    OLD_FRAMES[f"Grip_{_n}_Link"] = (X + _s * (GEAR_X + SIDE[0]), 0, GEAR_Z + SIDE[1])
    OLD_FRAMES[f"Grip_{_n}_Jaw"] = (X + _s * GEAR_X, 0, JAW_Z)
    PARENT.update({f"Grip_{_n}_Arm": "J3_Quill", f"Grip_{_n}_Link": "J3_Quill", f"Grip_{_n}_Jaw": f"Grip_{_n}_Arm"})
FRAMES = {n: (x, y, z - DROP if n != "Base" else 0.0) for n, (x, y, z) in OLD_FRAMES.items()}


# ---------------------------------------------------------------- extra shapes
def hull(p, rp, q, rq, n=28):
    """Outline (u, v) around two circles, counter-clockwise."""
    d, a = math.dist(p, q), math.atan2(q[1] - p[1], q[0] - p[0])
    f = math.asin((rp - rq) / d)
    arc = lambda c, r, s, e: [(c[0] + r * math.cos(s + (e - s) * i / n), c[1] + r * math.sin(s + (e - s) * i / n)) for i in range(n + 1)]
    h = math.pi / 2
    return arc(q, rq, a - h + f, a + h - f) + arc(p, rp, a + h - f, a + 3 * h + f)


def casting(p, rp, q, rq, z0, z1, fil=3.0, top=None, steps=6, fil0=1.0):
    """Upright solid with rounded edges; top(x) gives a sloping roof."""
    top = top or (lambda x: z1)
    rings = [[(x, y, z0) for x, y in hull(p, rp - fil0, q, rq - fil0)], [(x, y, z0 + fil0) for x, y in hull(p, rp, q, rq)]]
    for i in range(steps + 1):
        a = math.pi / 2 * i / steps
        rings.append([(x, y, top(x) - fil + fil * math.sin(a)) for x, y in hull(p, rp - fil * (1 - math.cos(a)), q, rq - fil * (1 - math.cos(a)))])
    return ("loft", rings)


def flat_y(outline, y0, y1):
    """An (x, z) outline made thick along Y."""
    return ("loft", [[(x, y, z) for x, z in outline] for y in (y0, y1)])


def pipe(d, pts):
    return ("pipe", d, [tuple(p) for p in pts])


def bend(pts, radii, n=8):
    """Path with its corners rounded."""
    sub = lambda a, b: [i - j for i, j in zip(a, b)]
    out = [pts[0]]
    for a, b, c, r in zip(pts, pts[1:], pts[2:], radii):
        u, v = sub(a, b), sub(c, b)
        lu, lv = math.hypot(*u), math.hypot(*v)
        u, v = [i / lu for i in u], [i / lv for i in v]
        half = math.acos(sum(i * j for i, j in zip(u, v))) / 2
        t, w = r / math.tan(half), [i + j for i, j in zip(u, v)]
        lw = math.hypot(*w)
        o = [i + k / lw * r / math.sin(half) for i, k in zip(b, w)]
        s, e = [i + t * k for i, k in zip(b, u)], [i + t * k for i, k in zip(b, v)]
        for i in range(n + 1):
            m = [p + (q - p) * i / n for p, q in zip(s, e)]
            k = sub(m, o)
            lk = math.hypot(*k)
            out.append(tuple(j + r * h / lk for j, h in zip(o, k)))
    return out + [pts[-1]]


def move(s, dz):
    """The same shape, dz higher."""
    up = lambda p: (p[0], p[1], p[2] + dz)
    k = s[0]
    if k == "rod":
        return (k, s[1], up(s[2]), up(s[3]))
    if k == "rev":
        return (k, s[1], up(s[2]), s[3])
    if k == "box":
        return (*s[:5], s[5] + dz, s[6] + dz, s[7])
    if k == "bar":
        return (*s[:4], s[4] + dz, s[5] + dz)
    if k == "sector":
        return (*s[:5], s[5] + dz, s[6] + dz, *s[7:])
    if k == "loft":
        return (k, [[up(p) for p in r] for r in s[1]])
    if k == "pipe":
        return (k, s[1], [up(p) for p in s[2]])
    raise ValueError(k)


class Pick(P.Table):
    """Table that leaves out some parts of real_parts.py and swaps the shape or colour of others."""
    def __init__(self, skip, swap):
        super().__init__()
        self.skip, self.swap = tuple(skip), swap

    def part(self, name, frame, mat, add, cut=(), **k):
        if name.startswith(self.skip):
            return
        w = dict(self.swap.get(name, {}))
        k.update({q: w.pop(q) for q in list(w) if q not in ("mat", "add", "cut", "more")})
        super().part(name, frame, w.get("mat", mat), w.get("add", add), [*w.get("cut", cut), *w.get("more", ())], **k)

    def screw(self, name, *a, **k):
        if not name.startswith(self.skip):
            super().screw(name, *a, **k)


# ---------------------------------------------------------------- the arm
def hood_top(x):
    return 636 - 0.14 * (x - L1)


def table():
    P.COL_OD, P.COL_ID, P.STOP_R2 = COL_OD, COL_ID, (R_LINK2[0] + P.STOP_D / 2) / math.sin(math.radians(30) + math.asin(SLOPE))
    link1 = casting((0, 0), R_LINK1[0], (L1, 0), R_LINK1[1], 425, 455, 5)
    link2 = casting((L1, 0), R_LINK2[0], (X, 0), R_LINK2[1], 460, 485, 1.5)
    white, grey = dict(mat="Paint_White"), dict(mat="Trim_Grey")
    t = Pick(("Table_Washer", "Flange_Screw", "Cover_Screw", "J1_Stop_Screw"), {
        "Base_Plate": dict(white, add=[P.box(-100, 100, -100, 100, 130, 145, 14)], cut=[P.cyl(9, 129, 146, *p) for p in P.pm(80)]),
        "Column": dict(white, add=[P.ring(COL_OD, COL_ID, 145, 420), P.ring(FLANGE, COL_ID, 145, 155)], size="150 OD x 138 ID x 275",
                       cut=[P.sector(60, 90, 249, 305, 180, 358), P.ring(154, 148.4, 371, 372.6), P.ring(154, 148.4, 166, 167.6), P.rod(24, (-60, 0, 188), (-90, 0, 188)),
                            P.rod(20, P.polar(60, DUCT_ANGLE, 336), P.polar(85, DUCT_ANGLE, 336))]),
        "Access_Cover": dict(white, add=[P.sector(75.05, 78, 243, 311, 172, 364)], ex=(0, -110, 0), size="3 thick"),
        "J1_Stop_Block": dict(add=[P.sector(44, 54, 180 + math.degrees(math.asin(3 / 49)), 270 - math.degrees(math.asin(3 / 49)), 420, 424)], ex=(-40, -40, 0), size="4 thick"),
        "Bearing_Housing": dict(grey, size="137.8 OD x 56"), "J1_Motor_Plate": dict(size="137.8 x 8"),
        "Link_1": dict(white, add=[link1], size="300 centres, 30 thick"),
        "Link_2": dict(grey, add=[link2, P.cyl(40, 483, 489, L1)], size="200 centres, 25 thick"),
        "J1_Stop_Pin": dict(add=[P.cyl(P.STOP_D - .02, 421, 437, P.STOP_R1)], size="6 x 16"),
        "Quill_Shaft": dict(add=[P.rev([(4, QUILL[0]), (7.3, QUILL[0]), (8, QUILL[0] + .7), (8, QUILL[1] - .7), (7.3, QUILL[1]), (4, QUILL[1])], (X, 0, 0))],
                            size="16 x 362, 8 bore, hardened", why="Carries the gripper up and down, wires run inside"),
        "J1_Circlip": {}})
    P.shoulder(t)
    P.links(t)
    P.vertical(t)
    P.arm_retention(t)
    t.screws = [s for s in t.screws if not s["name"].startswith("Table_Bolt")]
    t.skip = ("(none)",)                      # from here on nothing is left out
    base(t)
    hood(t)
    cable(t)
    gripper(t)
    for p in t.parts.values():
        p["add"], p["cut"] = ([move(s, -DROP) for s in p[k]] for k in ("add", "cut"))
        assert p["frame"] in FRAMES, p
    for s in t.screws:
        s["at"] = (*s["at"][:2], s["at"][2] - DROP)
    return t


def base(t):
    for i, (x, y) in enumerate(P.pm(80)):
        t.part(f"Table_Washer_{i + 1}", "Base", "Steel", [P.ring(16, 8.4, 145, 146.6, x, y)], bom="Washer M8", size="8.4 x 16 x 1.6", ex=(0, 0, 25), loc="Base")
        t.screws.append(dict(name=f"Table_Bolt_{i + 1}", kind="button", d=8.0, len=16.6, at=(x, y, 146.6), out=P.Z, into="(table)", through=("Base_Plate",), frame="Base", ex=45.0, why="Base to table"))
    for i in range(6):
        t.screw(f"Flange_Screw_{i + 1}", "button", 5.0, 22, P.polar(84, 30 + 60 * i, 155), P.Z, "Base_Plate", ("Column",), why="Column to base")
    for i, (a, z) in enumerate(((246, 180), (308, 180), (246, 356), (308, 356))):
        t.screw(f"Cover_Screw_{i + 1}", "button", 4.0, 8, P.polar(78, a, z), P.polar(1, a, 0), "Column", ("Access_Cover",), ex=150, why="Cover to column")
    for i, a in enumerate((205, 245)):
        t.screw(f"J1_Stop_Screw_{i + 1}", "button", 3.0, 10, P.polar(49, a, 422), P.Z, "Bearing_Housing", ("J1_Stop_Block",), cb=.01, ex=20, why="Stop block to housing")
    # sockets for power and data
    t.part("Connector_Panel", "Base", "Joint_Dark", [P.sector(75.05, 78, 162, 198, 171, 205)], ex=(-60, 0, 0), size="3 thick", make="make", why="Carries the sockets", loc="Column")
    for i, a in enumerate((165, 195)):
        t.screw(f"Panel_Screw_{i + 1}", "button", 4.0, 8, P.polar(78, a, 188), P.polar(1, a, 0), "Column", ("Connector_Panel",), ex=80, why="Panel to column")
    t.parts["Connector_Panel"]["cut"].append(P.rod(16.04, (-70, 0, 188), (-90, 0, 188)))
    t.part("Power_Socket", "Base", "Motor_Black", [P.rod(16, (-68, 0, 188), (-86, 0, 188)), P.rod(21, (-78.1, 0, 188), (-81, 0, 188)), P.rod(21, (-71, 0, 188), (-74.2, 0, 188))], [P.rod(11, (-80, 0, 188), (-90, 0, 188))],
           ex=(-90, 0, 0), size="M16 panel socket and nut", why="Power and data in", loc="Column")
    for n, x, z0, s in (("Shoulder", 0, 455, 1), ("Elbow", L1, 425, -1)):         # caps over the two end screws
        h = 14 if s > 0 else 11
        a, b = sorted((z0, z0 + s * h))
        inner = sorted((z0 - s, z0 + s * (h - 3)))
        t.part(f"{n}_Cap", "J1_Shoulder", "Trim_Grey", [P.cyl(58, a, b, x)], [P.cyl(34, *inner, x)], ex=(0, 0, 70 * s), size=f"58 x {h}", make="make", why="Covers the end screw", loc=n)
        for i in range(3):
            px, py, _ = P.polar(22.5, 60 + 120 * i, 0)
            t.screw(f"{n}_Cap_Screw_{i + 1}", "button", 3.0, 16, (x + px, py, z0 + s * (h - 4)), (0, 0, s), "Link_1", (f"{n}_Cap",), "J1_Shoulder", cb=.01, ex=90, why="Cap to link 1")


def hood(t):
    f, g = "J2_Elbow", HOOD_GAP
    o = [r + g + HOOD_WALL for r in R_LINK2]
    i = [r + g for r in R_LINK2]
    outer = casting((L1, 0), o[0], (X, 0), o[1], HOOD_Z, 0, 18, hood_top, 8, .8)
    inner = casting((L1, 0), i[0], (X, 0), i[1], HOOD_Z - 2, 0, 15.5, lambda x: hood_top(x) - 3, 8, .01)
    lx, vents = 372.0, [P.box(x, x + 3.5, -60, 60, 520, 575) for x in range(282, 331, 8)]
    t.part("Hood", f, "Paint_White", [outer, P.cyl(42, 600, 614, X), P.cyl(44, 620, 648, L1), P.cyl(22, 615, 630, lx)],
           [inner, P.cyl(24, 590, 620, X), P.cyl(24.1, 625, 650, L1), P.cyl(8.1, 605, 635, lx), *vents], ex=(0, 0, 230), size="3 wall, 288 x 96 x 165", make="make", why="Covers the motors on link 2", loc="Arm")
    p = [((L1 - o[0], 0, 480.5), (-1, 0, 0)), ((X + o[1], 0, 480.5), (1, 0, 0))]
    c = math.sqrt(1 - SLOPE ** 2)
    for q in (.22, .72):
        for s in (-1, 1):
            r = o[0] + (o[1] - o[0]) * q
            p.append(((L1 + L2 * q + r * SLOPE, s * r * c, 480.5), (SLOPE, s * c, 0)))
    for k, (at, out) in enumerate(p):
        t.screw(f"Hood_Screw_{k + 1}", "button", 3.0, 8, at, out, "Link_2", ("Hood",), f, ex=60, why="Hood to link 2")
    t.part("Shaft_Seal", f, "Rubber", [P.rev([(8.15, 614), (20, 614), (20, 617), (12, 622), (8.15, 622)], (X, 0, 0))], ex=(0, 0, 260), size="40 x 16.3 x 8", make="make", why="Keeps dust out of the hood", loc="Arm")
    for k in range(3):
        px, py, _ = P.polar(16.2, 60 + 120 * k, 0)
        t.screw(f"Seal_Screw_{k + 1}", "button", 2.5, 9, (X + px, py, 616), P.Z, "Hood", ("Shaft_Seal",), f, cb=.01, ex=290, why="Seal to hood")
    t.part("Status_Lamp", f, "Lamp_Green", [P.rev([(0, 611), (3.98, 611), (3.98, 630), (9, 630), (9, 632), (6.5, 632), (6.5, 638), (4, 641), (0, 641)], (lx, 0, 0))], ex=(0, 0, 270), size="M8 panel lamp", why="Shows that the robot is on", loc="Arm")
    nut = [(7.5 * math.cos(math.pi / 3 * k), 7.5 * math.sin(math.pi / 3 * k)) for k in range(6)]
    zn = hood_top(lx) - 3 - 1.4
    t.part("Lamp_Nut", f, "Steel", [("loft", [[(lx + a, b, z) for a, b in nut] for z in (zn - 5, zn)])], [P.cyl(8, zn - 9, zn + 9, lx)], ex=(0, 0, 200), bom="Nut", size="M8", why="Holds the lamp", loc="Arm")


def swivel(t, name, x, face, part, frame):
    """Turning cable gland: a grub screw in a groove holds it, so the cable never twists."""
    t.part(name, "J1_Shoulder", "Joint_Dark", [P.rev([(7, face - 15), (12, face - 15), (12, face - 9.8), (9.6, face - 9.8), (9.6, face - 6.2), (12, face - 6.2), (12, face + .3), (17, face + .3), (17, face + 5), (14, face + 6),
           (13, face + 20), (9.1, face + 20), (9.1, face + 4), (7, face + 4)], (x, 0, 0))], ex=(0, 0, 330 if x else 240), bom="Swivel cable gland", size="24 body, 18 hose", why="Lets the cable follow the arm without twisting", loc="Cable")
    a = math.radians(DUCT_ANGLE if not x else 90)
    r = 19.0 if not x else 22.0
    d = (math.cos(a), math.sin(a), 0)
    t.screw(name + "_Grub", "grub", 3.0, r - 10.4, (x + r * d[0], r * d[1], face - 8), d, part, (), frame, ex=20, why="Tip sits in the groove and holds the gland")
    t.hold(name, f"bore in {part}", "collar on the outside face", "grub screw tip in its groove")


def cable(t):
    at = lambda r, z: P.polar(r, DUCT_ANGLE, z)
    path = bend([at(77, 336), at(98, 336), at(98, 520), at(0, 548), at(0, 568)], [16.5, 40, 16])
    t.part("Cable_Duct", "Base", "Trim_Grey", [P.sector(75.05, 80, 209, 241, 316, 356), pipe(26, path), P.cyl(38, 566, 590)],
           [pipe(20, [at(70, 336), *path]), P.cyl(20, 560, 574), P.cyl(24.1, 574, 592)], ex=(-120, -56, 0), size="26 OD tube, 190 high", make="make", why="Carries the wires over the shoulder", loc="Cable")
    for i, (a, z) in enumerate(((212, 322), (238, 322), (212, 350), (238, 350))):
        t.screw(f"Duct_Screw_{i + 1}", "button", 4.0, 10, P.polar(80, a, z), P.polar(1, a, 0), "Column", ("Cable_Duct",), ex=150, why="Duct to column")
    swivel(t, "Gland_Shoulder", 0, 590, "Cable_Duct", "Base")
    swivel(t, "Gland_Elbow", L1, 648, "Hood", "J2_Elbow")
    a, b, c, d = (0, 0, 612), (0, 0, 770), (L1, 0, 795), (L1, 0, 670)
    n = 170
    pts = [tuple((1 - s) ** 3 * a[k] + 3 * (1 - s) ** 2 * s * b[k] + 3 * (1 - s) * s * s * c[k] + s ** 3 * d[k] for k in range(3)) for s in (i / n for i in range(n + 1))]
    pts = [(0, 0, 594.5 + i * 3.5) for i in range(5)] + pts + [(L1, 0, 666.5 - i * 3.5) for i in range(5)]
    n = len(pts) - 1
    t.part("Cable_Hose", "J1_Shoulder", "Hose_Black", [pipe([17.8 if i % 4 < 2 or i < 9 or i > n - 9 else 15.8 for i in range(n + 1)], pts)], ex=(0, 0, 360), bom="Ribbed hose", size="18 OD x 480", why="Protects the wires between column and hood", loc="Cable")
    t.hold("Cable_Hose", "both glands", "shoulder in Gland_Shoulder", "shoulder in Gland_Elbow")


# ---------------------------------------------------------------- the gripper
def gear_outline(cx, cz, shift):
    """Involute gear, 20 degrees, with a little play."""
    rp = TEETH * MODULE / 2
    rb, ra, rf = rp * math.cos(math.radians(20)), rp + MODULE * .92, rp - 1.25 * MODULE
    inv = lambda r: math.tan(math.acos(min(1, rb / r))) - math.acos(min(1, rb / r))
    half = math.pi / 2 / TEETH + inv(rp) - .13 / rp
    out = []
    for k in range(TEETH):
        c = 2 * math.pi * k / TEETH + shift
        rs = [rb + (ra - rb) * i / 5 for i in range(6)]
        flank = [(rf, half + .01)] + [(r, half - inv(r)) for r in rs]
        out += [(r, c - a) for r, a in flank] + [(r, c + a) for r, a in reversed(flank)]
    return [(cx + r * math.cos(a), cz + r * math.sin(a)) for r, a in out]


def pin(t, name, frame, x, z, y0, y1, d, why, loc="Gripper", ex=30):
    """Pin along Y: head outside y0, E-clip outside y1."""
    s = 1 if y1 > y0 else -1
    r = lambda dd, a, b: P.rod(dd, (x, a, z), (x, b, z))
    e = (0, -s * ex, 0)
    t.part(name, frame, "Steel", [r(d - .04, y0, y1 + s * .15), r(d + 3, y0, y0 - s * 1.6), r(d - 1.1, y1, y1 + s * 1.1), r(d - .04, y1 + s * 1.05, y1 + s * 2)], ex=e, bom="Headed pin", size=f"{d:g} x {abs(y1 - y0) + 2:g}", make="make", why=why, loc=loc)
    clip(t, name + "_Clip", frame, x, z, y1 + s * .15, s, d, ex)


def clip(t, name, frame, x, z, y, s, d, ex=30):
    t.part(name, frame, "Joint_Dark", [P.rev([(d / 2 - .5, .05), (d / 2 + 1.6, .05), (d / 2 + 1.6, .8), (d / 2 - .5, .8)], (x, y, z), (0, s, 0))], [P.box(x - 1, x + 1, min(y, y + s), max(y, y + s), z - 9, z)],
           ex=(0, s * ex, 0), bom="E-clip DIN 6799", size=f"for {d:g} pin", why="Stops the pin sliding out", loc="Gripper")


def gripper(t):
    f, gz = "J3_Quill", GEAR_Z
    t.part("Gripper_Body", f, "Alu", [P.box(X - 37, X + 37, -10, 10, 311, 324, 2), P.cyl(36, 324, 356, X)], [P.cyl(16.06, 328, 357, X), P.cyl(8, 310, 329, X), P.box(X, X + 20, -.75, .75, 326, 357)],
           ex=(0, 0, -30), size="74 x 36 x 45", make="make", why="Clamps the gripper to the shaft", loc="Gripper", clamp=True)
    t.screw("Gripper_Clamp_Screw", "cap", 4.0, 16, (X + 12.6, 8, 344), (0, 1, 0), "Gripper_Body", ("Gripper_Body",), f, cb=.01, ex=30, why="Grips the shaft")
    ears = [(X + a, b) for a, b in ((-37, 289), (-34, 286), (34, 286), (37, 289), (37, 321), (34, 324), (-34, 324), (-37, 321))]
    t.part("Gripper_Front_Plate", f, "Joint_Dark", [flat_y(ears, -14, -10)], [P.rod(13, (X, -20, gz), (X, 0, gz))], ex=(0, -70, 0), size="74 x 38 x 4", make="make", why="Front support of all four pivots", loc="Gripper")
    t.part("Gripper_Back_Plate", f, "Joint_Dark", [flat_y(ears, 10, 14)], [P.box(X - 28.9, X - 5.6, 8, 16, 288.7, 301.3)], ex=(0, 70, 0), size="74 x 38 x 4", make="make", why="Back support, holds the servo", loc="Gripper")
    for n, s in (("Front", -1), ("Back", 1)):
        for i, x in enumerate((-26, 26)):
            t.screw(f"Gripper_{n}_Screw_{i + 1}", "button", 3.0, 11, (X + x, s * 14, 317.5), (0, s, 0), "Gripper_Body", (f"Gripper_{n}_Plate",), f, ex=100, why="Plate to body")
    # servo: its shaft drives the left gear, the left gear drives the right one
    gx = X - GEAR_X
    t.part("Gripper_Servo", f, "Motor_Black", [P.box(X - 28.6, X - 5.9, 10, 32.5, 289, 301), P.box(X - 33.4, X - 1.1, 14, 16.5, 289, 301), P.rod(11.6, (gx, 6.1, gz), (gx, 11, gz)), P.rod(4.6, (gx, 2.9, gz), (gx, 7, gz))],
           ex=(0, 120, 0), bom="Micro servo", size="23 x 12 x 27", why="Opens and closes the jaws", loc="Gripper")
    for i, x in enumerate((-31.1, -3.4)):
        t.screw(f"Servo_Screw_{i + 1}", "button", 2.0, 6, (X + x, 16.5, gz), (0, 1, 0), "Gripper_Back_Plate", ("Gripper_Servo",), f, ex=140, why="Servo to plate")
    r = lambda d, a, b: P.rod(d, (gx, a, gz), (gx, b, gz))
    t.part("Drive_Shaft", "Grip_L_Arm", "Steel", [r(5.96, -14, -3.3), r(4.9, -15.1, -13.9), r(5.96, -16, -15.05), r(8.4, -3.4, 5.9)], [r(4.62, 2.7, 7)], ex=(0, 45, 0), size="6 x 22", make="make", why="Joins the servo to the left gear", loc="Gripper")
    clip(t, "Drive_Shaft_Clip", "Grip_L_Arm", gx, gz, -14, -1, 6, 90)
    t.hold("Drive_Shaft", "front plate hole and servo spline", "E-clip outside the front plate", "step behind the gear, servo at the end")
    for n, s in (("L", -1), ("R", 1)):
        a, l, j = (f"Grip_{n}_{k}" for k in ("Arm", "Link", "Jaw"))
        ax, lx = X + s * GEAR_X, X + s * (GEAR_X + SIDE[0])
        lz, qz = gz + SIDE[1], JAW_Z + SIDE[1]
        eye = lambda x, z, d: P.rod(d, (x, -15, z), (x, 15, z))
        t.part(f"Gear_Arm_{n}", a, "Alu", [flat_y(gear_outline(ax, gz, math.pi / TEETH if s < 0 else 0), -9.5, -3.5), flat_y(hull((ax, gz), 6, (ax, JAW_Z), 5.5, 12), -9.5, -3.5)], [eye(ax, gz, 6.02 if s < 0 else 4.1), eye(ax, JAW_Z, 4.1)],
               ex=(0, -35, 0), size="16 teeth, module 1.5, 45 arm", make="make", why="Moves one jaw, geared to the other", loc="Gripper")
        t.part(f"Side_Link_{n}", l, "Alu", [flat_y(hull((lx, lz), 5, (lx, qz), 5, 12), 3.5, 9.5)], [eye(lx, lz, 4.1), eye(lx, qz, 4.1)], ex=(0, 35, 0), size="45 centres, 10 x 6", make="make", why="Keeps the jaw upright", loc="Gripper")
        b = lambda x0, x1, y, z0, z1: P.box(*sorted((X + s * x0, X + s * x1)), -y, y, z0, z1)
        t.part(f"Jaw_{n}", j, "Steel", [flat_y(hull((ax, JAW_Z), 6, (lx, qz), 6, 12), -3, 3), b(6, 14, 3, 236, 250), b(3, 10, 9, 203, 240)], [eye(ax, JAW_Z, 4.1), eye(lx, qz, 4.1)], ex=(0, 0, -15), size="18 x 63 x 28", make="make", why="Holds the object", loc="Gripper")
        t.part(f"Jaw_Pad_{n}", j, "Rubber", [b(.15, 3, 8.5, *PAD_Z)], [P.rod(1.6, (X + s * .1, -9, z), (X + s * .1, 9, z)) for z in (211, 215, 224, 228)], ex=(-s * 14, 0, -15), size="25 x 17 x 3", make="make", why="Soft, non-slip grip", loc="Gripper")
        for i, z in enumerate((213, 226)):
            t.screw(f"Pad_{n}_Screw_{i + 1}", "button", 2.5, 8.3, (X + s * 10, 0, z), (s, 0, 0), f"Jaw_Pad_{n}", (f"Jaw_{n}",), j, ex=30, why="Pad to jaw")
        if s > 0:
            pin(t, "Gear_Pin_R", f, ax, gz, -14, 14, 4, "Right gear turns on it", ex=95)
            t.part("Gear_Spacer_R", f, "Brass", [P.rev([(2.06, -3.35), (3.5, -3.35), (3.5, 9.9), (2.06, 9.9)], (ax, 0, gz), (0, 1, 0))], ex=(0, 25, 0), size="7 x 4.1 x 13", make="make", why="Keeps the gear in place", loc="Gripper")
        else:
            t.screw("Gear_Grub_Screw", "grub", 3.0, 5.8, (ax, -6.5, gz + 9), P.Z, "Gear_Arm_L", (), a, ex=25, why="Locks the gear on the drive shaft")
        pin(t, f"Link_Pin_{n}", f, lx, lz, -14, 14, 4, "Side link turns on it", ex=95)
        t.part(f"Link_Spacer_{n}", f, "Brass", [P.rev([(2.06, -9.9), (2.65, -9.9), (2.65, 3.4), (2.06, 3.4)], (lx, 0, lz), (0, 1, 0))], ex=(0, -25, 0), size="5.3 x 4.1 x 13", make="make", why="Keeps the side link in place", loc="Gripper")
        pin(t, f"Jaw_Pin_{n}", j, ax, JAW_Z, -9.6, 3.1, 4, "Joins gear arm and jaw", ex=60)
        pin(t, f"Jaw_Link_Pin_{n}", j, lx, qz, 9.6, -3.1, 4, "Joins side link and jaw", ex=60)
        for q in (f"Jaw_Pin_{n}", f"Jaw_Link_Pin_{n}", f"Link_Pin_{n}") + (("Gear_Pin_R",) if s > 0 else ()):
            t.hold(q, "holes in the two plates" if "Jaw" not in q else "holes in the arm and the jaw", "pin head", "E-clip in a groove")
    for q in ("Gripper_Front_Plate", "Gripper_Back_Plate"):
        t.parts[q]["cut"] += [P.rod(4.1, (x, -20, z), (x, 20, z)) for x, z in ((X + GEAR_X, gz), (X + GEAR_X + SIDE[0], gz + SIDE[1]), (X - GEAR_X - SIDE[0], gz + SIDE[1]))]
    t.parts["Gripper_Front_Plate"]["cut"].append(r(6.1, -20, 0))
    t.retain = [(i, s, a, b.replace("Forearm_Bracket", "Gripper_Body")) for i, s, a, b in t.retain]


HOOD_OFF = ("Hood", "Shaft_Seal", "Seal_Screw", "Status_Lamp", "Lamp_Nut", "Gland_Elbow", "Cable_Hose", "Access_Cover", "Cover_Screw")

if __name__ == "__main__":
    t = table()
    print(len(t.parts), "parts,", len(t.screws), "screws,", len(t.retain), "held parts")
