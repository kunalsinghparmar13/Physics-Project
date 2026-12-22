"""Parts table for the SCARA arm with a real-size human hand. Pure Python, mm.

Blender, CadQuery, the checks and the bill of materials all read this one table.
Every coordinate is a WORLD position in the zero pose (both links along +X, z raised).
Screws carry the names of the part they clamp and the part they thread into, and the
holes in both parts are generated from the screw, so a screw always has its hole.
"""
import math

# === CONSTANTS START ===
L1, L2 = 300.0, 200.0                       # critical link lengths
BASE, BASE_T, BASE_R, BOLT_IN = 200.0, 15.0, 12.0, 20.0
COL_OD, COL_ID, COL_TOP = 90.0, 82.0, 420.0
LINK1_Z, LINK1_W = (425.0, 455.0), 70.0
LINK2_Z, LINK2_W = (460.0, 485.0), 56.0
SHAFT_D, SEAT_D = 16.0, 15.0                # arm shafts: body, bearing and link seats
B6002 = (32.0, 15.0, 9.0)                   # OD, bore, width
J1_BRG = ((371.0, 380.0), (411.0, 420.0))
J2_BRG = ((462.0, 471.0), (475.0, 484.0))
GROOVE_D, GROOVE_W = 14.3, 1.1              # DIN 471 circlip for a 15 shaft
KEY = (5.0, 5.0, 24.0)
QUILL_Z, TRAVEL = (380.0, 590.0), (-40.0, 0.0)
LM16 = (28.0, 16.0, 37.0)
LM8 = (15.0, 8.0, 24.0)
Z_SCREW_X, GUIDE_X = 60.0, 30.0             # from the tool axis toward the elbow
BRIDGE_Z = (575.0, 587.0)
STOP_R1, STOP_R2, STOP_D = 49.0, 62.0, 6.0  # end-stop pins
T1_RANGE, T2_RANGE = (-90.0, 180.0), (-150.0, 150.0)
NEMA17, NEMA23 = 42.3, 56.4
FIT = 0.1                                   # diametral clearance drawn between mating parts
# === CONSTANTS END ===

FRAMES = {"Base": (0, 0, 0), "J1_Shoulder": (0, 0, LINK1_Z[0]), "J2_Elbow": (L1, 0, LINK2_Z[0]), "J3_Quill": (L1 + L2, 0, QUILL_Z[0])}
Z = (0, 0, 1)
#            head diameter, height
HEAD = {"cap": lambda d: (1.55 * d + 0.8, d), "button": lambda d: (1.75 * d + 0.25, 0.55 * d), "grub": lambda d: (0, 0)}


# ---- shapes: tuples both CAD programs understand ----
def rod(d, p, q):
    return ("rod", d, tuple(p), tuple(q))


def cyl(d, z0, z1, x=0.0, y=0.0):
    return rod(d, (x, y, z0), (x, y, z1))


def rev(prof, o=(0, 0, 0), axis=Z):
    """Closed (radius, height) outline turned about the line through o along axis."""
    return ("rev", tuple(prof), tuple(o), tuple(axis))


def ring(od, bore, z0, z1, x=0.0, y=0.0):
    return rev([(bore / 2, z0), (od / 2, z0), (od / 2, z1), (bore / 2, z1)], (x, y, 0))


def box(x0, x1, y0, y1, z0, z1, r=0.0):
    return ("box", x0, x1, y0, y1, z0, z1, r)


def bar(p, q, w, z0, z1):
    return ("bar", tuple(p), tuple(q), w, z0, z1)


def sector(r0, r1, a0, a1, z0, z1, x=0.0, y=0.0):
    return ("sector", r0, r1, a0, a1, z0, z1, x, y)


class Table:
    def __init__(self):
        self.parts, self.screws, self.retain, self.notes = {}, [], [], []

    def part(self, name, frame, mat, add, cut=(), ex=(0, 0, 0), bom=None, size="", make="buy", why="", loc="", **k):
        assert name not in self.parts, name
        self.parts[name] = dict(name=name, frame=frame, mat=mat, add=list(add), cut=list(cut), ex=ex, bom=bom or name.replace("_", " "),
                                size=size, make=make, why=why, loc=loc, **k)

    def screw(self, name, kind, d, length, at, out, into, through=(), frame="Base", cb=0.0, ex=45.0, why="", washer=False):
        """at = seat under the head; out = direction the head points; cb = counterbore depth."""
        n = math.sqrt(sum(c * c for c in out))
        out = tuple(c / n for c in out)
        s = dict(name=name, kind=kind, d=d, len=length, at=tuple(at), out=out, into=into, through=tuple(through), frame=frame, ex=ex, why=why)
        self.screws.append(s)
        go = lambda t: tuple(a + o * t for a, o in zip(at, out))
        for p in through:
            deep = length * 0.5 if p == into else length + 0.3          # clamp screws thread into the far half of the same part
            self.parts[p]["cut"].append(rod(d + 0.4, go(0.02 + cb), go(-deep)))
            if cb:
                self.parts[p]["cut"].append(rod(HEAD[kind](d)[0] + 0.7, go(0), go(cb + 12)))
        self.parts[into]["cut"].append(rod(d + 0.02, go(0.5 if not through else 0), go(-length - 0.6)))

    def hold(self, item, support, a, b):
        self.retain.append((item, support, a, b))


def bearing(t, name, frame, spec, z, x=0.0, y=0.0, ex=(0, 0, 0), size="", why="", axis=Z, grooves=()):
    od, bore, w = spec
    a, b, k, s = bore / 2 + FIT / 4, od / 2, (od - bore) / 2 * 0.24, 0.35
    z0, z1 = z
    out = [(b, z0)]
    for g0, g1, gd in grooves:
        out += [(b, g0), (gd / 2, g0), (gd / 2, g1), (b, g1)]
    out += [(b, z1)]
    prof = [(a, z0), (a + k, z0), (a + k, z0 + s), (b - k, z0 + s), (b - k, z0)] + out + \
           [(b - k, z1), (b - k, z1 - s), (a + k, z1 - s), (a + k, z1), (a, z1)]
    t.part(name, frame, "Bearing_Steel", [rev(prof, (x, y, 0), axis)], ex=ex, size=size, why=why, bom="Bearing " + size)


def circlip_ext(d, z, x=0.0, y=0.0, side=1, thick=1.0):
    """DIN 471 ring: sits in a shaft groove, ears at the gap."""
    ri = d / 2 + 0.03
    r = ri + 2.3
    ears = [cyl(3.4, z, z + thick, x + side * (r + 0.0), y + s * 2.9) for s in (-1, 1)]
    return [ring(2 * r, 2 * ri, z, z + thick, x, y)] + ears, \
           [box(min(x, x + side * 20), max(x, x + side * 20), y - 1.3, y + 1.3, z - 1, z + 2)] + \
           [cyl(1.5, z - 1, z + 2, x + side * r, y + s * 2.9) for s in (-1, 1)] + [cyl(2 * ri, z - 1, z + 2, x, y)]


def circlip_int(d, z, x=0.0, y=0.0, side=1, thick=1.2):
    """DIN 472 ring: springs outward into a bore groove."""
    ro = d / 2 - 0.05
    r = ro - 2.6
    ears = [cyl(3.4, z, z + thick, x + side * (r - 0.4), y + s * 3.2) for s in (-1, 1)]
    return [ring(2 * ro, 2 * r, z, z + thick, x, y)] + ears, \
           [box(min(x, x + side * 20), max(x, x + side * 20), y - 1.4, y + 1.4, z - 1, z + 2)] + \
           [cyl(1.5, z - 1, z + 2, x + side * (r - 0.4), y + s * 3.2) for s in (-1, 1)]


def polar(r, deg, z):
    return (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)), z)


def pm(v, cx=0.0, cy=0.0):
    return [(cx + a, cy + b) for a in (-v, v) for b in (-v, v)]


# ======================================================================= phase 1
def shoulder(t):
    h, b = BASE / 2, BASE / 2 - BOLT_IN
    t.part("Base_Plate", "Base", "Base_DarkGrey", [box(-h, h, -h, h, 0, BASE_T, BASE_R)], [cyl(9, -1, 16, *p) for p in pm(b)],
           size="200 x 200 x 15", make="make", why="Carries the robot, bolts to the table", loc="Base")
    for i, (x, y) in enumerate(pm(b)):
        t.part(f"Table_Washer_{i + 1}", "Base", "Steel", [ring(16, 8.4, BASE_T, BASE_T + 1.6, x, y)], bom="Washer M8", size="8.4 x 16 x 1.6", ex=(0, 0, 25), loc="Base")
        t.screws.append(dict(name=f"Table_Bolt_{i + 1}", kind="button", d=8.0, len=16.6, at=(x, y, BASE_T + 1.6), out=Z, into="(table)", through=("Base_Plate",), frame="Base", ex=45.0, why="Base to table"))
    t.part("Column", "Base", "Cover_DarkGrey", [ring(COL_OD, COL_ID, BASE_T, COL_TOP), ring(122, COL_ID, BASE_T, 23)],
           [box(-24, 24, -50, -34, 97, 193)], size="90 OD x 82 ID x 405", make="make", why="Holds the shoulder at height, houses the motor", loc="Base")
    for i in range(6):
        t.screw(f"Flange_Screw_{i + 1}", "button", 5.0, 18, polar(54, 30 + 60 * i, 23), Z, "Base_Plate", ("Column",), why="Column to base")
    t.part("Access_Cover", "Base", "Base_DarkGrey", [sector(45.05, 47, 270 - 42, 270 + 42, 84, 206)], ex=(0, -60, 0), size="2 thick", make="make", why="Reach the motor and wires", loc="Column")
    for i, z in enumerate((90, 200)):
        t.screw(f"Cover_Screw_{i + 1}", "button", 4.0, 6, (0, -47, z), (0, -1, 0), "Column", ("Access_Cover",), ex=95, why="Cover to column")
    # drive
    m = NEMA23 / 2
    t.part("J1_Motor_Plate", "Base", "Alu", [cyl(COL_ID - 0.2, 300, 308)], [cyl(30, 299, 309)], size="81.8 x 8", make="make", why="Mounts the shoulder gearbox", loc="Column")
    for i in range(4):
        d = polar(1, 45 + 90 * i, 0)
        t.screw(f"J1_Plate_Screw_{i + 1}", "button", 5.0, 14, polar(COL_OD / 2, 45 + 90 * i, 304), d, "J1_Motor_Plate", ("Column",), why="Motor plate to column")
    t.part("J1_Gearbox", "Base", "Steel", [cyl(56, 256, 300), box(-m, m, -m, m, 250, 256, 5), cyl(14, 299, 330)], ex=(0, 0, -20), size="NEMA 23 planetary", why="Slows the motor, adds torque", loc="Column")
    t.part("J1_Motor", "Base", "Motor_Black", [box(-m, m, -m, m, 194, 250, 5)], [box(*sorted((sx * 17.5, sx * 40)), *sorted((sy * 17.5, sy * 40)), 193, 244) for sx in (-1, 1) for sy in (-1, 1)],
           ex=(0, 0, -60), bom="Stepper motor", size="NEMA 23 x 56", why="Turns the shoulder", loc="Column")
    for i in range(4):
        t.screw(f"J1_Gearbox_Screw_{i + 1}", "button", 5.0, 18, polar(23.5, 45 + 90 * i, 308), Z, "J1_Gearbox", ("J1_Motor_Plate",), ex=20, why="Gearbox to plate")
    for i, (x, y) in enumerate(pm(23.57)):
        t.screw(f"J1_Motor_Screw_{i + 1}", "cap", 5.0, 12, (x, y, 244), (0, 0, -1), "J1_Gearbox", ("J1_Motor",), ex=80, why="Motor to gearbox")
    # shaft group (turns with link 1)
    f, s, g = "J1_Shoulder", SEAT_D / 2, GROOVE_D / 2
    key = box(-KEY[0] / 2, KEY[0] / 2, s - 3, s + 2, 428, 452)
    t.part("Shoulder_Shaft", f, "Steel", [rev([(0, 336), (s - .5, 336), (s, 336.5), (s, 371 - GROOVE_W), (g, 371 - GROOVE_W), (g, 371), (s, 371), (s, 380), (SHAFT_D / 2, 380),
           (SHAFT_D / 2, 411), (s, 411), (s, 454.5), (0, 454.5)])], [key], size="16 stepped to 15 x 118.5", make="make", why="Carries link 1", loc="Shoulder")
    t.part("J1_Coupling", f, "Alu", [rev([(7.02, 313), (16, 313), (16, 357), (s + .02, 357), (s + .02, 333), (7.02, 333)])], [box(0, 17, -.75, .75, 312, 358)],
           ex=(0, 0, -10), size="14 to 15, 32 OD x 44", why="Joins gearbox to shaft", loc="Column", clamp=True)
    for i, z in enumerate((321, 349)):
        t.screw(f"J1_Clamp_Screw_{i + 1}", "cap", 4.0, 14, (11.6, 7, z), (0, 1, 0), "J1_Coupling", ("J1_Coupling",), f, cb=0.01, ex=25, why="Grips the shaft")
    t.part("Bearing_Housing", "Base", "Alu", [rev([(16.03, 364), (COL_ID / 2 - .1, 364), (COL_ID / 2 - .1, 420), (16.03, 420), (16.03, 411), (14, 411), (14, 380), (16.03, 380)])],
           size="81.8 OD x 56", make="make", why="Holds both shoulder bearings in line", loc="Shoulder")
    for i in range(4):
        t.screw(f"Housing_Screw_{i + 1}", "button", 4.0, 14, polar(COL_OD / 2, 90 * i, 392), polar(1, 90 * i, 0), "Bearing_Housing", ("Column",), why="Housing to column")
    bearing(t, "J1_Bearing_Lower", "Base", B6002, J1_BRG[0], ex=(0, 0, -45), size="6002 (15 x 32 x 9)", why="Shoulder support")
    bearing(t, "J1_Bearing_Upper", "Base", B6002, J1_BRG[1], ex=(0, 0, 30), size="6002 (15 x 32 x 9)", why="Shoulder support")
    a, c = circlip_ext(GROOVE_D, 371 - GROOVE_W + .05)
    t.part("J1_Circlip", f, "Steel", a, c, ex=(0, 0, -25), bom="Circlip DIN 471", size="15 x 1", why="Stops the shaft lifting out", loc="Shoulder")
    t.part("J1_Retaining_Ring", "Base", "Alu", [ring(56, 27, 420, 423.5)], ex=(0, 0, 45), size="56 x 27 x 3.5", make="make", why="Holds the upper bearing outer ring", loc="Shoulder")
    for i in range(4):
        t.screw(f"Retaining_Screw_{i + 1}", "button", 3.0, 10, polar(22, 45 + 90 * i, 421.7), Z, "Bearing_Housing", ("J1_Retaining_Ring",), cb=0.01, ex=70, why="Ring to housing")
    t.part("J1_Spacer", f, "Brass", [ring(20, 15 + FIT, 420, 425)], ex=(0, 0, 10), size="20 x 15 x 5", make="make", why="Lifts link 1, touches the inner ring only", loc="Shoulder")
    # end stop: a pin under link 1 meets a block on the column at -90 and 180
    w = math.degrees(math.asin(STOP_D / 2 / STOP_R1))
    t.part("J1_Stop_Block", "Base", "Red", [sector(45.05, 53, 180 + w, 270 - w, 408, 419)], ex=(-30, -30, 0), size="8 thick", make="make", why="Mechanical limit, theta1", loc="Shoulder")
    for i, an in enumerate((205, 245)):
        t.screw(f"J1_Stop_Screw_{i + 1}", "button", 4.0, 18, polar(53, an, 413.5), polar(1, an, 0), "Bearing_Housing", ("J1_Stop_Block", "Column"), ex=70, why="Stop block to column")


# ======================================================================= phase 2
def links(t):
    f, s = "J1_Shoulder", SEAT_D / 2
    t.part("Link_1", f, "Link1_Blue", [bar((0, 0), (L1, 0), LINK1_W, *LINK1_Z)],
           [cyl(SEAT_D + FIT, 420, 460), cyl(SEAT_D + FIT, 420, 460, L1)] + [box(x - 2.5, x + 2.5, 0, s + 2.05, 424, 456) for x in (0, L1)] +
           [cyl(STOP_D, 420, 437, STOP_R1), cyl(STOP_D, 440, 460, L1 - STOP_R2)], size="300 centres, 70 x 30", make="make", why="Upper arm", loc="Arm")
    for n, x, w in (("Shoulder", 0, "link 1 to the shoulder shaft"), ("Elbow", L1, "the elbow shaft to link 1")):
        t.part(f"{n}_Key", f, "Brass", [box(x - 2.48, x + 2.48, s - 2.98, s + 2, 428, 452)], ex=(0, 30, 0), bom="Parallel key", size="5 x 5 x 24", why="Locks " + w, loc=n)
    t.part("Shoulder_Washer", f, "Steel", [cyl(28, 455, 458)], ex=(0, 0, 35), bom="End washer", size="28 x 6.4 x 3", make="make", why="Clamps link 1 down", loc="Shoulder")
    t.screw("Shoulder_End_Screw", "button", 6.0, 18, (0, 0, 458), Z, "Shoulder_Shaft", ("Shoulder_Washer",), f, ex=55, why="Link 1 to shoulder shaft")
    t.part("J1_Stop_Pin", f, "Red", [cyl(STOP_D - .02, 411, 437, STOP_R1)], ex=(0, 0, -30), bom="Dowel pin", size="6 x 26", why="Mechanical limit, theta1", loc="Shoulder")
    t.part("J2_Stop_Pin", f, "Red", [cyl(STOP_D - .02, 440, 474, L1 - STOP_R2)], ex=(0, 0, 40), bom="Dowel pin", size="6 x 34", why="Mechanical limit, theta2", loc="Elbow")
    # elbow shaft is fixed to link 1
    x, g = L1, GROOVE_D / 2
    t.part("Elbow_Shaft", f, "Steel", [rev([(0, 425.5), (s, 425.5), (s, 484), (g, 484), (g, 484 + GROOVE_W), (s, 484 + GROOVE_W), (s, 504.5), (s - .5, 505), (0, 505)], (x, 0, 0))],
           [box(x - 2.5, x + 2.5, s - 3, s + 3, 428, 452)], size="15 x 79.5", make="make", why="Link 2 turns on it", loc="Elbow")
    t.part("Elbow_Washer", f, "Steel", [cyl(28, 422, 425, x)], ex=(0, 0, -30), bom="End washer", size="28 x 6.4 x 3", make="make", why="Clamps the shaft to link 1", loc="Elbow")
    t.screw("Elbow_End_Screw", "button", 6.0, 16, (x, 0, 422), (0, 0, -1), "Elbow_Shaft", ("Elbow_Washer",), f, ex=50, why="Elbow shaft to link 1")
    t.part("J2_Spacer_Lower", f, "Brass", [ring(20, 15 + FIT, 455, 462, x)], ex=(0, 0, 8), size="20 x 15 x 7", make="make", why="Lifts link 2, touches the inner ring only", loc="Elbow")
    t.part("J2_Spacer_Middle", f, "Brass", [ring(20, 15 + FIT, 471, 475, x)], ex=(0, 0, 60), size="20 x 15 x 4", make="make", why="Keeps the two bearings apart", loc="Elbow")
    f2, tx = "J2_Elbow", L1 + L2
    a, c = circlip_ext(GROOVE_D, 484.05, x)
    t.part("J2_Circlip_Shaft", f, "Steel", a, c, ex=(0, 0, 100), bom="Circlip DIN 471", size="15 x 1", why="Holds the inner rings on the shaft", loc="Elbow")
    t.part("Link_2", f2, "Link2_Orange", [bar((x, 0), (tx, 0), LINK2_W, *LINK2_Z), cyl(40, 483, 489, x)],
           [cyl(27, 459, 463, x), cyl(32.06, 462, 490, x), cyl(33.7, 484, 485.3, x), cyl(38 + FIT, 458, 487, tx), cyl(8.04, 468, 487, tx - GUIDE_X)],
           size="200 centres, 56 x 25", make="make", why="Forearm link", loc="Arm")
    for i, z in enumerate(J2_BRG):
        bearing(t, f"J2_Bearing_{'Lower' if i == 0 else 'Upper'}", f2, B6002, z, x, ex=(0, 0, 45 + 30 * i), size="6002 (15 x 32 x 9)", why="Elbow support")
    a, c = circlip_int(33.7, 484.05, x, side=-1)
    t.part("J2_Circlip_Bore", f2, "Steel", a, c, ex=(0, 0, 90), bom="Circlip DIN 472", size="32 x 1.2", why="Holds the outer rings in link 2", loc="Elbow")
    # elbow drive: body turns with link 2, output is clamped to the fixed elbow shaft
    q, m = 24 / math.sqrt(2), NEMA17 / 2
    t.part("J2_Motor_Plate", f2, "Alu", [box(x - 22, x + 22, -22, 22, 525, 530, 4)], [cyl(12, 524, 531, x)], ex=(0, 0, 130), size="44 x 44 x 5", make="make", why="Mounts the elbow gearbox", loc="Elbow")
    t.part("J2_Gearbox", f2, "Steel", [cyl(36, 530, 555, x), box(x - m, x + m, -m, m, 555, 560, 4), cyl(8, 508, 531, x)], ex=(0, 0, 160), size="NEMA 17 planetary", why="Slows the motor, adds torque", loc="Elbow")
    t.part("J2_Motor", f2, "Motor_Black", [box(x - m, x + m, -m, m, 560, 600, 4)], ex=(0, 0, 190), bom="Stepper motor", size="NEMA 17 x 40", why="Turns the elbow", loc="Elbow")
    for i, (px, py) in enumerate(pm(q, x)):
        t.part(f"J2_Standoff_{i + 1}", f2, "Steel", [cyl(7, 485, 525, px, py)], ex=(0, 0, 115), bom="Standoff M3", size="7 x 40", why="Spaces the elbow motor", loc="Elbow")
        t.screw(f"J2_Standoff_Screw_{i + 1}", "button", 3.0, 32, (px, py, 460), (0, 0, -1), f"J2_Standoff_{i + 1}", ("Link_2",), f2, ex=35, why="Standoff to link 2")
        t.screw(f"J2_Plate_Screw_{i + 1}", "button", 3.0, 12, (px, py, 530), Z, f"J2_Standoff_{i + 1}", ("J2_Motor_Plate",), f2, ex=145, why="Plate to standoff")
    for i in range(4):
        dx, dy, _ = polar(14, 90 * i, 0)
        t.screw(f"J2_Gearbox_Screw_{i + 1}", "button", 3.0, 10, (x + dx, dy, 525), (0, 0, -1), "J2_Gearbox", ("J2_Motor_Plate",), f2, ex=-120, why="Gearbox to plate")
    for i, (px, py) in enumerate(pm(15.5, x)):
        t.screw(f"J2_Motor_Screw_{i + 1}", "button", 3.0, 10, (px, py, 555), (0, 0, -1), "J2_Motor", ("J2_Gearbox",), f2, ex=-150, why="Motor to gearbox")
    t.part("J2_Coupling", f, "Alu", [rev([(4.02, 490.5), (13, 490.5), (13, 521), (4.02, 521)], (x, 0, 0))], [cyl(15.04, 489, 506.5, x), box(x, x + 14, -.75, .75, 489, 522)],
           ex=(0, 0, 118), size="8 to 15, 26 OD x 30.5", why="Joins gearbox to elbow shaft", loc="Elbow", clamp=True)
    for i, z in enumerate((497, 515)):
        t.screw(f"J2_Clamp_Screw_{i + 1}", "cap", 3.0, 9, (x + 10.2, 4.5, z), (0, 1, 0), "J2_Coupling", ("J2_Coupling",), f, cb=0.01, ex=0, why="Grips the shaft")


# ======================================================================= phase 3
def vertical(t):
    f, f3, x = "J2_Elbow", "J3_Quill", L1 + L2
    xm, xg = x - Z_SCREW_X, x - GUIDE_X
    t.part("Z_Collar", f, "Alu", [rev([(10, 452), (19, 452), (19, 485), (25, 485), (25, 491), (14.03, 491), (14.03, 454), (10, 454)], (x, 0, 0))], ex=(0, 0, 60), size="38 OD, 50 flange", make="make", why="Holds the linear bearing", loc="Vertical axis")
    bearing(t, "LM16UU", f, LM16, (454, 491), x, ex=(0, 0, 90), size="LM16UU (16 x 28 x 37)", why="Guides the vertical shaft")
    t.part("Z_Cap_Plate", f, "Alu", [ring(50, 18, 491, 494, x)], ex=(0, 0, 115), size="50 x 18 x 3", make="make", why="Keeps the linear bearing in", loc="Vertical axis")
    for i in range(4):
        dx, dy, _ = polar(21.6, 45 + 90 * i, 0)
        t.screw(f"Z_Cap_Screw_{i + 1}", "button", 3.0, 22, (x + dx, dy, 494), Z, "Link_2", ("Z_Cap_Plate", "Z_Collar"), f, ex=130, why="Cap and collar to link 2")
    t.part("Quill_Shaft", f3, "Steel", [rev([(0, 380), (7.3, 380), (8, 380.7), (8, 589.3), (7.3, 590), (0, 590)], (x, 0, 0))], size="16 x 210, hardened", make="make", why="Carries the forearm up and down", loc="Vertical axis")
    m = NEMA17 / 2
    t.part("Z_Motor", f, "Motor_Black", [box(xm - m, xm + m, -m, m, 485, 519, 4), cyl(22, 518, 521, xm)], ex=(0, 0, 25), bom="Stepper motor with T8 screw shaft", size="NEMA 17 x 34", why="Moves the arm up and down", loc="Vertical axis")
    teeth = [(0, 521)]
    z = 521.0
    while z < 605.9:
        teeth += [(3.1, z), (3.98, z + .5), (3.98, z + 1.1), (3.1, z + 1.6)]
        z += 2.0
    t.part("Lead_Screw", f, "Steel", [rev(teeth + [(3.1, 606), (0, 606)], (xm, 0, 0))], ex=(0, 0, 25), size="T8 x 85", why="Turns motor rotation into lift", loc="Vertical axis")
    t.part("Z_Face_Plate", f, "Alu", [box(xm - 22, xm + 22, -28, 28, 519, 523, 3)], [cyl(22.2, 518, 524, xm)], ex=(0, 0, 60), size="44 x 56 x 4", make="make", why="Bolts the motor to link 2", loc="Vertical axis")
    for i, (dx, dy) in enumerate(((-15, -24.9), (-15, 24.9), (15, -24.9), (15, 24.9))):
        t.part(f"Z_Standoff_{i + 1}", f, "Steel", [cyl(5.6, 485, 519, xm + dx, dy)], ex=(0, 0, 40), bom="Standoff M3", size="5.6 x 34", why="Carries the face plate", loc="Vertical axis")
        t.screw(f"Z_Standoff_Screw_{i + 1}", "button", 3.0, 32, (xm + dx, dy, 460), (0, 0, -1), f"Z_Standoff_{i + 1}", ("Link_2",), f, ex=35, why="Standoff to link 2")
        t.screw(f"Z_Plate_Screw_{i + 1}", "button", 3.0, 12, (xm + dx, dy, 523), Z, f"Z_Standoff_{i + 1}", ("Z_Face_Plate",), f, ex=80, why="Face plate to standoff")
    for i, (px, py) in enumerate(pm(15.5, xm)):
        t.screw(f"Z_Motor_Screw_{i + 1}", "button", 3.0, 8, (px, py, 523), Z, "Z_Motor", ("Z_Face_Plate",), f, ex=80, why="Motor to face plate")
    t.part("Z_Guide_Rod", f, "Steel", [cyl(8, 468, 600, xg)], ex=(0, 0, 60), size="8 x 132, hardened", make="make", why="Stops the shaft turning", loc="Vertical axis")
    t.screw("Guide_Rod_Screw", "button", 4.0, 18, (xg, 0, 460), (0, 0, -1), "Z_Guide_Rod", ("Link_2",), f, ex=35, why="Rod to link 2")
    t.part("Guide_Rod_Washer", f, "Steel", [cyl(14, 600, 602, xg)], ex=(0, 0, 90), bom="End washer", size="14 x 4.4 x 2", why="Bridge cannot leave the rod", loc="Vertical axis")
    t.screw("Guide_Rod_Top_Screw", "button", 4.0, 12, (xg, 0, 602), Z, "Z_Guide_Rod", ("Guide_Rod_Washer",), f, ex=110, why="Rod end stop")
    a, b = BRIDGE_Z
    t.part("Bridge_Plate", f3, "Alu", [bar((xm, 0), (x, 0), 40, a, b), cyl(24, 572.25, 589.75, xg)],
           [cyl(16.04, a - 5, b + 5, x), cyl(15.04, 570, 592, xg), cyl(10.4, a - 5, b + 5, xm), box(x, x + 25, -.75, .75, a - 1, b + 1)], ex=(0, 0, 60), size="60 centres, 40 x 12", make="make", why="Links the nut to the shaft", loc="Vertical axis")
    t.screw("Bridge_Clamp_Screw", "cap", 4.0, 18, (x + 12.8, 9, 581), (0, 1, 0), "Bridge_Plate", ("Bridge_Plate",), f3, cb=0.01, ex=30, why="Grips the shaft top")
    bearing(t, "LM8UU", f3, LM8, (569, 593), xg, ex=(0, 0, 90), size="LM8UU (8 x 15 x 24)", why="Slides on the guide rod", grooves=((571.15, 572.25, 14.3), (589.75, 590.85, 14.3)))
    for n, z, e in (("Lower", 571.2, 40), ("Upper", 589.8, 110)):
        c, d = circlip_ext(GROOVE_D, z, xg, side=1 if n == "Lower" else -1)
        c = [ring(18.9, 14.36, z, z + 1, xg)]
        t.part(f"LM8UU_Circlip_{n}", f3, "Steel", c, d[:1], ex=(0, 0, e), bom="Circlip DIN 471", size="15 x 1", why="Locks LM8UU in the bridge", loc="Vertical axis")
    t.part("T8_Nut", f3, "Brass", [rev([(4.05, 573), (5.1, 573), (5.1, 587), (11, 587), (11, 590.5), (4.05, 590.5)], (xm, 0, 0))], ex=(0, 0, 100), size="T8, 22 flange", why="Rides on the lead screw", loc="Vertical axis")
    for i in range(4):
        dx, dy, _ = polar(8, 45 + 90 * i, 0)
        t.screw(f"Nut_Screw_{i + 1}", "button", 3.0, 12, (xm + dx, dy, 590.5), Z, "Bridge_Plate", ("T8_Nut",), f3, ex=120, why="Nut to bridge")
    t.part("Lead_Screw_Collar", f, "Alu", [ring(14, 8.02, 598, 604, xm)], ex=(0, 0, 150), bom="Shaft collar", size="8 x 14 x 6", why="Nut cannot run off the top", loc="Vertical axis")
    t.screw("Collar_Grub_Screw", "grub", 3.0, 2.95, (xm, 7, 601), (0, 1, 0), "Lead_Screw_Collar", (), f, ex=20, why="Locks the collar")


def arm_retention(t):
    h = t.hold
    h("Shoulder_Shaft", "2x 6002 in Bearing_Housing", "top: step at Z 411 under the upper inner ring, link 1 clamped by washer + M6", "bottom: step at Z 380 and DIN 471 circlip on the lower inner ring")
    h("J1_Bearing_Lower", "bore of Bearing_Housing", "inner: shaft step; outer: housing shoulder at Z 380", "inner: DIN 471 circlip; outer: floats with the inner ring")
    h("J1_Bearing_Upper", "bore of Bearing_Housing", "inner: J1_Spacer; outer: bolted J1_Retaining_Ring", "inner: shaft step; outer: housing shoulder at Z 411")
    h("Elbow_Shaft", "keyed and bolted in Link_1, turns link 2 on 2x 6002", "top: DIN 471 circlip above the bearing", "bottom: washer + M6 under link 1")
    h("J2_Bearing_Lower", "bore of Link_2", "inner: J2_Spacer_Middle; outer: held through the upper bearing by the circlip", "inner: J2_Spacer_Lower; outer: lip in link 2")
    h("J2_Bearing_Upper", "bore of Link_2", "inner: DIN 471 circlip; outer: DIN 472 circlip", "inner: J2_Spacer_Middle; outer: held through the lower bearing by the lip")
    h("J1_Gearbox output", "gearbox bearings (inside bought part)", "clamp coupling to Shoulder_Shaft", "inside gearbox, bolted to J1_Motor_Plate")
    h("J2_Gearbox output", "gearbox bearings (inside bought part)", "inside gearbox, bolted to J2_Motor_Plate", "clamp coupling to Elbow_Shaft")
    h("Quill_Shaft", "LM16UU, and LM8UU on the guide rod stops it turning", "top: clamped in Bridge_Plate", "bottom: clamped in Forearm_Bracket")
    h("LM16UU", "bore of Z_Collar", "bolted Z_Cap_Plate", "lip in Z_Collar")
    h("LM8UU", "bore of Bridge_Plate", "upper circlip", "lower circlip")
    h("Lead_Screw", "2 motor bearings (inside Z_Motor)", "end collar with grub screw", "is the motor's own shaft")
    h("Z_Guide_Rod", "blind hole in Link_2", "washer + M4 on top", "M4 screw from below link 2")


def table():
    t = Table()
    shoulder(t)
    links(t)
    vertical(t)
    arm_retention(t)
    return t


if __name__ == "__main__":
    t = table()
    print(len(t.parts), "parts,", len(t.screws), "screws")
