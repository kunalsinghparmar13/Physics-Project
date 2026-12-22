"""Parts table for the upright five-axis arm. Pure Python, mm.

Zero pose: upper arm straight up (+Z), forearm level (+X), hand hanging down (-Z). Every joint module is
written about its own axis (local z) and then moved into place, so all joints share the same details.
"""
import math

import real_parts as P
from real_parts import bearing, box, circlip_ext, cyl, polar, rev, ring, rod

# === CONSTANTS START ===
Z2, UPPER, FORE = 290.0, 300.0, 360.0         # shoulder height, shoulder to elbow, elbow to wrist
HAND_DROP = 46.0                              # wrist axis to the top plate of the hand unit
Z3 = Z2 + UPPER
BIG = dict(brg=(32.0, 15.0, 9.0), size="6002 (15 x 32 x 9)", hw=16.0, body=18.0, groove=14.3, end=10.0, cap=42.0, inner=35.0, ms=8.0, mot=66.0, mlen=32.0, sc=4.0, r_cap=35.0, r_cup=29.0,
           wall=3.0, r_lid=38.2, r_mot=30.0, key=5.0, floor=5.5, coup=24.0, grub=5.0)
SMALL = dict(brg=(26.0, 10.0, 8.0), size="6000 (10 x 26 x 8)", hw=12.0, body=13.0, groove=9.6, end=8.0, cap=26.0, inner=21.0, ms=6.0, mot=40.0, mlen=26.0, sc=3.0, r_cap=20.5, r_cup=17.0,
             wall=2.0, r_lid=23.6, r_mot=14.5, key=3.0, floor=4.0, coup=18.0, grub=4.0)
LIMITS = {"j1_deg": (-170.0, 170.0), "j2_deg": (-45.0, 80.0), "j3_deg": (-60.0, 45.0), "j4_deg": (-180.0, 180.0), "j5_deg": (0.0, 110.0)}
# === CONSTANTS END ===
FRAMES = {"Base": (0, 0, 0), "J1_Turn": (0, 0, 155.0), "J2_Shoulder": (0, 0, Z2), "J3_Elbow": (0, 0, Z3), "J4_Roll": (68.0, 0, Z3), "J5_Wrist": (FORE, 0, Z3)}
AXIS = {"J1_Turn": 2, "J2_Shoulder": 1, "J3_Elbow": 1, "J4_Roll": 0, "J5_Wrist": 1}
SILVER, DARK, ALU, STEEL = "Shell_Silver", "Cover_DarkGrey", "Alu", "Steel"


class Module:
    """A small table in joint axes that is moved into the main table."""

    def __init__(self, t, rows, o, stubs):
        self.t, self.m, self.l = t, tuple((*r, c) for r, c in zip(rows, o)), P.Table()
        for n in stubs:
            self.l.parts[n] = dict(name=n, add=[], cut=[])

    def vec(self, v, w=1):
        return tuple(sum(r[i] * v[i] for i in range(3)) + r[3] * w for r in self.m)

    def close(self):
        mv = lambda q: [("mx", self.m, s) for s in q]
        for n, p in self.l.parts.items():
            if n in self.t.parts:
                self.t.parts[n]["add"] += mv(p["add"])
                self.t.parts[n]["cut"] += mv(p["cut"])
            else:
                self.t.parts[n] = dict(p, add=mv(p["add"]), cut=mv(p["cut"]), ex=self.vec(p["ex"], 0))
        for s in self.l.screws:
            self.t.screws.append(dict(s, at=self.vec(s["at"]), out=self.vec(s["out"], 0)))
        self.t.retain += self.l.retain


SIDE = ((0, 1, 0), (0, 0, 1), (1, 0, 0))      # local z -> world Y, local x -> world Z, local y -> world X
DOWN = ((1, 0, 0), (0, -1, 0), (0, 0, -1))    # local z -> world -Z
ALONG = ((0, 0, 1), (0, 1, 0), (-1, 0, 0))    # local z -> world X, local x -> world -Z


def circle(r, n, a0, z):
    return [polar(r, a0 + 360 * i / n, z) for i in range(n)]


def hinge(t, n, o, frame, child, yoke, arm, coll, d, R, up):
    """Pitch joint: two bearings in the yoke, shaft keyed to the arm, geared motor on +Y, cap on -Y. up = side of the key."""
    m = Module(t, SIDE, o, (yoke, arm))
    l, (od, bore, w) = m.l, d["brg"]
    k, kc = dict(coll=coll, loc=n), dict(coll=coll, loc=n)
    a = d["hw"] + 1                                               # inside of the cheek
    b0 = a + 1.5
    b1 = b0 + w                                                   # outside of the cheek = outside of the bearing
    y, h = l.parts[yoke], l.parts[arm]
    for s in (-1, 1):
        z = lambda p, q: (min(s * p, s * q), max(s * p, s * q))
        y["add"].append(cyl(2 * R, *z(a, b1)))
        y["cut"] += [cyl(od - 4, *z(a - .5, b1 + 1)), cyl(od + .02, *z(b0, b1 + 1))]
        bearing(l, f"{n}_Bearing_{'Motor' if s > 0 else 'Cap'}", frame, d["brg"], z(b0, b1), ex=(0, 0, s * 55), size=d["size"], why="Carries the joint shaft")
        l.parts[f"{n}_Bearing_{'Motor' if s > 0 else 'Cap'}"].update(k)
        c, cut = circlip_ext(d["groove"], b1 if s > 0 else -b1 - 1.0)
        l.part(f"{n}_Circlip_{'Motor' if s > 0 else 'Cap'}", child, "Red", c, cut, ex=(0, 0, s * 75), bom=f"Circlip DIN 471-{bore:g}", size=f"{bore:g} x 1", why="Stops the shaft sliding out", **kc)
    r, e = d["key"], b1 + 2.2
    sh = [cyl(d["body"], -b0, b0), cyl(bore, -e, e), cyl(d["end"], e - .1, b1 + d["floor"] + 9.5)]
    grooves = [rev([(d["groove"] / 2, z), (bore, z), (bore, z + 1.1), (d["groove"] / 2, z + 1.1)]) for z in (b1 - .05, -b1 - 1.05)]
    kr = d["body"] / 2
    kx = sorted((up * (kr - .6 * r), up * (kr + .4 * r)))
    slot = box(kx[0], kx[1], -r / 2, r / 2, -d["hw"] + 4, d["hw"] - 4)
    l.part(f"{n}_Shaft", child, STEEL, sh, grooves + [slot], ex=(0, 0, 0), size=f"{d['body']:g} dia, {bore:g} at the bearings", make="make", why="Joint axle", **kc)
    l.part(f"{n}_Key", child, "Brass", [box(kx[0] + .02, kx[1] - .02, -r / 2 + .02, r / 2 - .02, -d["hw"] + 4.02, d["hw"] - 4.02)], ex=(up * 30, 0, 0), bom="Key DIN 6885", size=f"{r:g} x {r:g} x {2 * d['hw'] - 8:g}", why="Shaft turns the arm", **kc)
    h["cut"] += [cyl(d["body"] + .1, -d["hw"] - 1, d["hw"] + 1), slot]
    g = 9.0
    l.screw(f"{n}_Shaft_Grub", "grub", d["grub"], g, (-up * (kr + g + .08), 0, 0), (-up, 0, 0), arm, (), child, ex=60, why="Locks the arm on the shaft")
    h["cut"].append(rod(d["grub"] + .4, (-up * (kr + g), 0, 0), (-up * 60, 0, 0)))
    # cap side
    C, f = d["cap"], od / 2 - 2.8
    l.part(f"{n}_End_Cap", frame, DARK, [rev([(f, -b1), (C, -b1), (C, -b1 - 8.5), (C - 2.5, -b1 - 11), (C * .7, -b1 - 11), (C * .7, -b1 - 9), (C * .58, -b1 - 9), (C * .58, -b1 - 12.5), (0, -b1 - 12.5), (0, -b1 - 3.5), (f, -b1 - 3.5)])],
           ex=(0, 0, -110), size=f"{2 * C:g} x 12.5", make="make", why="Covers the joint, holds the bearing ring", **k)
    for i, p in enumerate(circle(d["r_cap"], 6, 0, -b1 - 11)):
        l.screw(f"{n}_Cap_Screw_{i + 1}", "button", d["sc"], 17, p, (0, 0, -1), yoke, (f"{n}_End_Cap",), frame, ex=145, why="Cap to yoke")
    # motor side
    fl, top = b1 + d["floor"], b1 + d["floor"] + 19 + d["mlen"]
    mz = top - d["mlen"]
    I = d["inner"]
    l.part(f"{n}_Motor_Cup", frame, DARK, [rev([(f, b1), (C, b1), (C, top), (I, top), (I, fl), (f, fl)])], [rod(6, (-up * (I - 3), 0, z), (-up * (C + 3), 0, z)) for z in (fl + 5.5, fl + 13.5)],
           ex=(0, 0, 95), size=f"{2 * C:g} x {top - b1:g}", make="make", why="Houses the joint motor, holds the bearing ring", **k)
    for i, p in enumerate(circle(d["r_cup"], 6, 30, fl)):
        l.screw(f"{n}_Cup_Screw_{i + 1}", "button", d["sc"], d["floor"] + 6.5, p, (0, 0, 1), yoke, (f"{n}_Motor_Cup",), frame, ex=125, why="Motor cup to yoke")
    l.part(f"{n}_Coupling", child, ALU, [cyl(d["coup"], fl + 1.5, fl + 17.5)], [cyl(d["end"] + .04, fl, fl + 9.6), cyl(d["ms"] + .04, fl + 9.5, fl + 19)], ex=(0, 0, 165), size=f"{d['coup']:g} x 16, bores {d['end']:g} and {d['ms']:g}", why="Joins motor and joint shaft", **kc)
    for i, (z, rr) in enumerate(((fl + 5.5, d["end"] / 2), (fl + 13.5, d["ms"] / 2))):
        q = d["coup"] / 2 - .1
        l.screw(f"{n}_Coupling_Grub_{i + 1}", "grub", 3.0, q - rr - .05, (-up * q, 0, z), (-up, 0, 0), f"{n}_Coupling", (), child, ex=25, why="Clamps the coupling")
    l.part(f"{n}_Motor", frame, "Motor_Black", [cyl(d["mot"], mz, top)], [cyl(d["ms"] + 2, mz - 1, mz + 3)], ex=(0, 0, 215), bom="Flat gear motor", size=f"{d['mot']:g} dia x {d['mlen']:g}, with gearbox", why="Turns the joint", **k)
    l.part(f"{n}_Motor_Shaft", child, STEEL, [cyl(d["ms"], fl + 10.2, mz + 2.9)], ex=(0, 0, 200), bom="Motor output shaft (part of motor)", size=f"{d['ms']:g} dia", why="Part of the motor", **kc)
    l.part(f"{n}_Motor_Lid", frame, DARK, [rev([(0, top), (C, top), (C, top + 5.4), (C - .6, top + 6), (C * .6, top + 6), (C * .6, top + 4), (C * .5, top + 4), (C * .5, top + 7.5), (0, top + 7.5)])] if d is BIG else
           [rev([(0, top), (C, top), (C, top + 5.4), (C - .6, top + 6), (0, top + 6)])], ex=(0, 0, 265), size=f"{2 * C:g} x 7", make="make", why="Carries the motor", **k)
    for i, p in enumerate(circle(d["r_lid"], 6, 0, top + 6)):
        l.screw(f"{n}_Lid_Screw_{i + 1}", "button", d["wall"], 15, p, (0, 0, 1), f"{n}_Motor_Cup", (f"{n}_Motor_Lid",), frame, ex=300, why="Lid to motor cup")
    for i, p in enumerate(circle(d["r_mot"], 4, 45, top + 6)):
        l.screw(f"{n}_Motor_Screw_{i + 1}", "button", 3.0, 12, p, (0, 0, 1), f"{n}_Motor", (f"{n}_Motor_Lid",), frame, ex=300, why="Motor to lid")
    l.hold(f"{n}_Shaft", f"2x bearing {d['size']}", "circlip and shaft step, cap side", "circlip and shaft step, motor side")
    l.hold(f"{n}_Bearing_Cap", "inner ring on shaft, outer ring in yoke", "lip in the yoke and shaft step", "end cap and circlip")
    l.hold(f"{n}_Bearing_Motor", "inner ring on shaft, outer ring in yoke", "lip in the yoke and shaft step", "motor cup and circlip")
    l.hold(f"{n}_Motor", "4x M3 to the motor lid", "motor lid, 6 screws", "motor cup")
    m.close()


def swivel(t, n, rows, o, frame, turn, housing, spindle_to, coll, d):
    """Turning joint: spindle flange at s <= 0, housing from s = 6 on, motor behind. The spindle belongs to frame turn."""
    m = Module(t, rows, o, (housing,))
    l, (od, bore, w), k = m.l, d["brg"], dict(coll=coll, loc=n)
    a1, b0 = 6 + w, 6 + w + d["sp"]
    e = b0 + w
    H = l.parts[housing]
    H["cut"] += [cyl(od + .02, 5, e), cyl(od - 4, e - 1, e + 4)]
    end = e + 18
    l.part(f"{n}_Spindle", spindle_to, d["mat"], [cyl(d["flange"], -8, 0), cyl(d["step"], -.1, 6), cyl(bore, 5.9, e + 3.5), cyl(d["end"], e + 3.4, end)],
           [rev([(d["groove"] / 2, e - .05), (bore, e - .05), (bore, e + d["clip"] + .1), (d["groove"] / 2, e + d["clip"] + .1)])], ex=(0, 0, -30), size=f"{bore:g} dia, flange {d['flange']:g}", make="make", why="Joint axle", **k)
    l.part(f"{n}_Ring", frame, DARK, [ring(d["ring"], od - 4, 3, 6)], ex=(0, 0, -12), size=f"{d['ring']:g} x 3", make="make", why="Holds the outer bearing ring", **k)
    for i, p in enumerate(circle(d["r_ring"], 6, 15, 3)):
        l.screw(f"{n}_Ring_Screw_{i + 1}", "button", 3.0, 12, p, (0, 0, -1), housing, (f"{n}_Ring",), frame, ex=16, why="Ring to housing")
    for i, z in enumerate(((6, a1), (b0, e))):
        bearing(l, f"{n}_Bearing_{i + 1}", frame, d["brg"], z, ex=(0, 0, 0), size=d["size"], why="Carries the spindle")
        l.parts[f"{n}_Bearing_{i + 1}"].update(k)
    l.part(f"{n}_Spacer_Inner", spindle_to, "Brass", [ring(bore + 5, bore + .06, a1, b0)], size=f"{bore + 5:g} x {bore:g} x {d['sp']:g}", make="make", why="Between inner rings", **k)
    l.part(f"{n}_Spacer_Outer", frame, "Brass", [ring(od - .06, od - 5, a1, b0)], size=f"{od:g} x {od - 5:g} x {d['sp']:g}", make="make", why="Between outer rings", **k)
    c, cut = circlip_ext(d["groove"], e, thick=d["clip"])
    l.part(f"{n}_Circlip", spindle_to, "Red", c, cut, bom=f"Circlip DIN 471-{bore:g}", size=f"{bore:g} x {d['clip']:g}", why="Stops the spindle sliding out", **k)
    p0, p1 = d["plate"]
    c0 = e + 5
    l.part(f"{n}_Coupling", spindle_to, ALU, [cyl(d["coup"], c0, c0 + 22)], [cyl(d["end"] + .04, c0 - 1, end + .3), cyl(d["ms"] + .04, end + .2, c0 + 23)], ex=(0, 0, 0), size=f"{d['coup']:g} x 22, bores {d['end']:g} and {d['ms']:g}", why="Joins motor and spindle", **k)
    for i, (z, rr) in enumerate(((c0 + 6, d["end"] / 2), (c0 + 17.5, d["ms"] / 2))):
        q = d["coup"] / 2 - .1
        l.screw(f"{n}_Coupling_Grub_{i + 1}", "grub", 4.0, q - rr - .05, (q, 0, z), (1, 0, 0), f"{n}_Coupling", (), spindle_to, ex=20, why="Clamps the coupling")
        H["cut"].append(rod(6, (q, 0, z), (d["out"], 0, z)))                    # tool hole for the grub screw
    l.part(f"{n}_Motor_Plate", frame, ALU, [cyl(d["pd"], p0, p1)], [cyl(d["ms"] + 4, p0 - 1, p1 + 1)], ex=(0, 0, 40), size=f"{d['pd']:g} x {p1 - p0:g}", make="make", why="Carries the motor", **k)
    l.part(f"{n}_Motor", frame, "Motor_Black", [cyl(d["mot"], p1, p1 + d["mlen"])], [cyl(d["ms"] + 2, p1 - 1, p1 + 4)], ex=(0, 0, 70), bom="Gear motor", size=f"{d['mot']:g} dia x {d['mlen']:g}, with gearbox", why="Turns the joint", **k)
    l.part(f"{n}_Motor_Shaft", spindle_to, STEEL, [cyl(d["ms"], end + .8, p1 + 3.9)], ex=(0, 0, 55), bom="Motor output shaft (part of motor)", size=f"{d['ms']:g} dia", why="Part of the motor", **k)
    for i, p in enumerate(circle(d["r_mot"], 4, 45, p0)):
        l.screw(f"{n}_Motor_Screw_{i + 1}", "button", d["msc"], p1 - p0 + 7, p, (0, 0, -1), f"{n}_Motor", (f"{n}_Motor_Plate",), frame, ex=15, why="Motor to plate")
    for i, p in enumerate(circle(d["r_plate"], 6, 0, p1)):
        l.screw(f"{n}_Plate_Screw_{i + 1}", "button", d["psc"], p1 - p0 + 8, p, (0, 0, 1), housing, (f"{n}_Motor_Plate",), frame, ex=85, why="Motor plate to housing")
    l.hold(f"{n}_Spindle", f"2x bearing {d['size']}", "step against bearing 1", "circlip behind bearing 2")
    l.hold(f"{n}_Bearing_1", "inner ring on spindle, outer ring in housing", "bolted ring and spindle step", "spacers")
    l.hold(f"{n}_Bearing_2", "inner ring on spindle, outer ring in housing", "spacers", "lip in the housing and circlip")
    l.hold(f"{n}_Motor", "4 screws to the motor plate", "motor plate, 6 screws", "gearbox bearings inside the motor")
    m.close()


TURN = dict(brg=(68.0, 40.0, 15.0), size="6008 (40 x 68 x 15)", sp=10.0, flange=84.0, step=47.0, groove=37.5, clip=1.75, end=12.0, ms=10.0, ring=90.0, r_ring=39.5, plate=(78.0, 84.0), pd=140.0, mot=80.0, mlen=46.0,
            coup=28.0, r_mot=30.0, msc=5.0, r_plate=62.0, psc=5.0, out=100.0, mat=STEEL)
ROLL = dict(brg=(42.0, 20.0, 12.0), size="6004 (20 x 42 x 12)", sp=14.0, flange=64.0, step=25.0, groove=19.0, clip=1.2, end=10.0, ms=8.0, ring=62.0, r_ring=26.0, plate=(72.0, 77.0), pd=58.0, mot=42.0, mlen=42.0,
            coup=24.0, r_mot=15.8, msc=3.0, r_plate=25.2, psc=3.0, out=45.0, mat="Joint_Dark")


def arm(t):
    # base: black foot, silver drum
    b = dict(coll="Base", loc="Base")
    lugs = circle(116, 6, 30, 0)
    t.part("Foot", "Base", DARK, [cyl(222, 0, 14)] + [cyl(36, 0, 14, x, y) for x, y, _ in lugs], ex=(0, 0, 0), size="268 x 14", make="make", why="Stands on the table", **b)
    for i, (x, y, _) in enumerate(lugs):
        t.parts["Foot"]["cut"].append(cyl(9, -1, 15, x, y))
        t.screws.append(dict(name=f"Table_Bolt_{i + 1}", kind="button", d=8.0, len=14.0, at=(x, y, 14.0), out=P.Z, into="(table)", through=("Foot",), frame="Base", ex=45.0, why="Foot to table"))
    t.part("Base_Drum", "Base", SILVER, [rev([(0, 14), (95, 14), (95, 40), (93.5, 41.5), (93.5, 44.5), (95, 46), (95, 112), (93.5, 113.5), (93.5, 116.5), (95, 118), (95, 141), (87, 149), (0, 149)])],
           [cyl(110, 76.9, 106.1), cyl(166, 13, 77)], size="190 x 135", make="make", why="Main housing, holds the turning joint", **b)
    for i, (x, y, _) in enumerate(circle(89, 6, 0, 0)):
        t.screw(f"Foot_Screw_{i + 1}", "cap", 5.0, 22, (x, y, 5.2), (0, 0, -1), "Base_Drum", ("Foot",), cb=.01, ex=50, why="Drum to foot")
    # turret
    s = dict(coll="Base", loc="Turret")
    web = [box(-44, 44, *sorted((q * 17, q * 27.5)), 170, Z2, 0) for q in (-1, 1)]
    t.part("Turret", "J1_Turn", SILVER, [rev([(0, 163), (63, 163), (65, 165), (65, 173), (63, 175), (0, 175)])] + web, ex=(0, 0, 35), size="130 x 180", make="make", why="Turning yoke for the shoulder", **s)
    swivel(t, "Turn", DOWN, (0, 0, 155), "Base", "J1_Turn", "Base_Drum", "J1_Turn", "Base", TURN)
    for i, (x, y) in enumerate((a, c) for a in (-32, 32) for c in (-9, 9)):
        t.screw(f"Turret_Screw_{i + 1}", "button", 5.0, 19, (x, y, 175), P.Z, "Turn_Spindle", ("Turret",), "J1_Turn", ex=40, why="Turret to spindle")
    # upper arm
    u = dict(coll="Upper_Arm", loc="Upper arm")
    ya = [box(-32, 10, *sorted((q * 17, q * 27.5)), 455, Z3) for q in (-1, 1)]
    t.part("Upper_Arm", "J2_Shoulder", SILVER, [rev([(0, 346), (38, 346), (41, 350), (41, 366), (39.6, 367.4), (39.6, 370), (40.6, 371.4), (34, 452), (32.6, 453.4), (32.6, 456), (33.6, 457.4), (32, 474), (28, 480), (0, 480)]),
           ("mx", ((0, 1, 0, 0), (0, 0, 1, 0), (1, 0, 0, Z2)), cyl(88, -16, 16)), box(-28, 28, -16, 16, Z2, 350)] + ya, ex=(0, 0, 60), size="300 between axes", make="make", why="Shoulder to elbow", **u)
    hinge(t, "Shoulder", (0, 0, Z2), "J1_Turn", "J2_Shoulder", "Turret", "Upper_Arm", "Base", BIG, 52, 1)
    # elbow block and forearm
    e = dict(coll="Lower_Arm", loc="Elbow")
    t.part("Elbow_Block", "J3_Elbow", DARK, [("mx", ((0, 1, 0, 0), (0, 0, 1, 0), (1, 0, 0, Z3)), cyl(80, -16, 16)), box(0, 56, -16, 16, Z3 - 17, Z3 + 17), rod(64, (52, 0, Z3), (60, 0, Z3))], ex=(0, 0, 60), size="80 x 32 x 100", make="make", why="Joins elbow and forearm", **e)
    hinge(t, "Elbow", (0, 0, Z3), "J2_Shoulder", "J3_Elbow", "Upper_Arm", "Elbow_Block", "Upper_Arm", BIG, 46, 1)
    X, E = (1, 0, 0), FORE - 300.0
    tube = rev([(0, 6), (36, 6), (38, 8), (38, 30), (36.8, 31.2), (36.8, 33.8), (38, 35), (38, E + 128), (36.8, E + 129.2), (36.8, E + 131.8), (38, E + 133), (38, E + 160), (0, E + 160)], (68, 0, Z3), X)
    t.part("Forearm_Tube", "J4_Roll", SILVER, [tube], [rod(40, (68 + 46.9, 0, Z3), (68 + 72.1, 0, Z3)), rod(58.04, (68 + 72, 0, Z3), (68 + 161 + E, 0, Z3))], ex=(60, 0, 60), size="76 x 214", make="make", why="Forearm, holds the roll joint", coll="Lower_Arm", loc="Forearm")
    swivel(t, "Roll", ALONG, (68, 0, Z3), "J4_Roll", "J4_Roll", "Forearm_Tube", "J3_Elbow", "Lower_Arm", ROLL)
    for i, (y, z) in enumerate(((25.5, 0), (-25.5, 0), (0, 25.5), (0, -25.5))):
        t.screw(f"Elbow_Flange_Screw_{i + 1}", "button", 4.0, 15, (52, y, Z3 + z), (-1, 0, 0), "Roll_Spindle", ("Elbow_Block",), "J3_Elbow", ex=30, why="Forearm spindle to elbow")
    w = dict(coll="Wrist", loc="Wrist")
    t.part("Wrist_Yoke", "J4_Roll", SILVER, [rod(57.96, (E + 208, 0, Z3), (E + 228.5, 0, Z3)), rod(76, (E + 228, 0, Z3), (E + 235, 0, Z3))] + [box(E + 230, FORE, *sorted((q * 13, q * 22.5)), Z3 - 27, Z3 + 27) for q in (-1, 1)], [rod(44, (E + 207, 0, Z3), (E + 229, 0, Z3))],
           ex=(125, 0, 60), size="76 x 119", make="make", why="Yoke for the wrist joint", **w)
    for i in range(4):
        a = math.radians(45 + 90 * i)
        d = (0, math.cos(a), math.sin(a))
        t.screw(f"Yoke_Screw_{i + 1}", "button", 4.0, 14.5, (E + 218, 38 * d[1], Z3 + 38 * d[2]), d, "Wrist_Yoke", ("Forearm_Tube",), "J4_Roll", ex=45, why="Wrist yoke to forearm tube")
    top = Z3 - HAND_DROP
    t.part("Wrist_Block", "J5_Wrist", DARK, [("mx", ((0, 1, 0, FORE), (0, 0, 1, 0), (1, 0, 0, Z3)), cyl(44, -12, 12)), box(FORE - 16, FORE + 16, -12, 12, top + 4, Z3), cyl(60, top, top + 8, FORE, 0)], ex=(125, 0, 25), size="60 x 24 x 68", make="make", why="Joins wrist and hand", **w)
    hinge(t, "Wrist", (FORE, 0, Z3), "J4_Roll", "J5_Wrist", "Wrist_Yoke", "Wrist_Block", "Wrist", SMALL, 27, 1)


def hand_changes(t, R):
    """The motor hand from real_hand.py on this arm: no shaft bracket, new covers, darker look."""
    del t.parts["Forearm_Bracket"]
    t.screws = [s for s in t.screws if not s["name"].startswith("Bracket_")]
    plate = t.parts["Forearm_Top_Plate"]
    cx, cy = R.ARM_C
    plate["cut"] = [c for c in plate["cut"] if not (c[0] == "rod" and abs(abs(c[2][0] - cx) - 11) < .01 and abs(abs(c[2][1] - cy) - 11) < .01)]
    t.retain = [r for r in t.retain if "Bracket" not in " ".join(map(str, r)) or "Board" in r[0]]
    top = Z3 - HAND_DROP
    for i, (x, y) in enumerate(((22, 0), (-22, 0), (0, 22), (0, -22))):
        plate["cut"].append(cyl(4.02, 371, 381, cx + x, cy + y))
        t.parts["Wrist_Block"]["cut"].append(cyl(4.4, top - 1, top + 9, FORE - x, -y))
        t.screws.append(dict(name=f"Hand_Screw_{i + 1}", kind="button", d=4.0, len=14.0, at=(FORE - x, -y, top + 8), out=P.Z, into="Forearm_Top_Plate", through=("Wrist_Block",), frame="J5_Wrist", ex=35, why="Hand unit to wrist"))
    t.hold("Hand unit", "Forearm_Top_Plate, flat against Wrist_Block", "4x M4 x 14", "Wrist_Block")
    f = "J3_Quill"
    k = dict(coll="Covers", loc="Hand")
    t.part("Motor_Shell", f, DARK, [rev([(43.4, 276), (46, 276), (46, 377), (43, 380), (38.05, 380), (38.05, 373), (43.4, 373)], (cx, cy, 0))], [box(cx + 20, cx + 60, cy - 17, cy + 17, 288, 340)], ex=(-120, 0, 0), size="92 x 104", make="make", why="Covers the finger motors, window shows the spools", **k)
    for i, a in enumerate((15, 110, 250, 345)):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        t.screw(f"Shell_Screw_{i + 1}", "button", 3.0, 13, (cx + 46 * c, cy + 46 * s, 375.2), (c, s, 0), "Forearm_Top_Plate", ("Motor_Shell",), f, ex=60, why="Shell to top plate")
    out = ((-24, 228), (24, 228), (36, 206), (40, 166), (34, 158), (-32, 152), (-36, 160), (-30, 206))
    t.part("Back_Plate", "Palm", SILVER, [("poly", out, -18, -14.5)] + [rod(8, (-15, y, 218), (-11.02, y, 218)) for y in (-13, 9)], ex=(-45, 0, 0), size="76 x 76 x 3.5", make="make", why="Back of the hand", **k)
    for i, y in enumerate((-13, 9)):
        t.screw(f"Back_Screw_{i + 1}", "button", 3.0, 14, (-18, y, 218), (-1, 0, 0), "Palm_Frame", ("Back_Plate",), "Palm", ex=75, why="Back plate to palm")
    t.part("Back_Panel", "Palm", DARK, [("poly", ((-20, 206), (22, 206), (28, 174), (-24, 170)), -20.5, -18)], ex=(-65, 0, 0), size="52 x 36 x 2.5", make="make", why="Dark panel", **k)
    for i, (y, z) in enumerate(((-16, 201.5), (18, 201.5), (22.5, 178), (-19, 174.5))):
        t.screw(f"Panel_Screw_{i + 1}", "button", 2.0, 5.5, (-20.5, y, z), (-1, 0, 0), "Back_Plate", ("Back_Panel",), "Palm", ex=75, why="Panel to back plate")
    for n in R.DIGITS:                                    # plates on the back of the finger bones, one piece with the bone; the return cord runs under them
        L, _ = R.digit(n)
        for i in (0, 1):
            a, b, w = -6.5, -(L[i] - 5.5), 7.6 - i * .8
            m = (a + b) / 2
            t.parts[f"{n}_{i + 1}_Bone"]["add"] += [("poly", ((-w + 2, a), (w - 2, a), (w, a - 2), (w, b + 2), (w - 2, b), (2 - w, b), (-w, b + 2), (-w, a - 2)), -9.6, -7.2)] + \
                [box(-7.4, 0, *sorted((q * 1.3, q * 3.4)), m - 2.5, m + 2.5) for q in (-1, 1)]
        L, ro, ri = L[2], 6.1, 3.13                       # rubber fingertip like a thimble, slot for the cord ends, screwed to the last bone
        c, z0 = -(L - R.SKIN_T) + 3, -(R.HINGE[R.digit(n)[1][2]]["eye"] + 4.9)
        slot = -(.6 * L + 1.95)
        arc = lambda q, a: (q * math.cos(math.radians(a)), c - q * math.sin(math.radians(a)))
        t.part(f"{n}_Fingertip", f"{n}_3", "Motor_Black", [rev([(ri, z0), (ri, c)] + [arc(ri, a) for a in range(10, 90, 10)] + [(0, c - ri), (0, c - ro)] + [arc(ro, a) for a in range(80, 0, -10)] + [(ro, c), (ro - .5, z0 - 0), (ri, z0)][:-1])], [box(-8, 8, -2.3, 2.3, slot, 0)],
               ex=(0, 0, -14), bom="Rubber fingertip", size="12.2 dia", make="make", why="Soft grip", coll="Hand", loc="Fingertips")
        t.screw(f"{n}_Fingertip_Screw", "button", 2.0, 4.6, (0, 0, c - ro), (0, 0, -1), f"{n}_3_Bone", (f"{n}_Fingertip",), f"{n}_3", cb=1.6, ex=24, why="Fingertip to bone")
        sc = t.screws[-1]
        sc["at"] = (0, 0, c - ro + 1.6)


def table():
    import real_hand as R
    P.FRAMES.update({k: v for k, v in FRAMES.items()})
    t = P.Table()
    arm(t)
    R.add_to(t)
    hand_changes(t, R)
    return t
