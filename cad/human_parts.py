"""Parts table for the full SCARA arm with a human-like hand. Pure Python, mm.

Blender (build_scara_human.py), CadQuery (build_step_human.py) and the parts list all
read this one table. Arm and hand sizes come from the constants block of
build_scara_hand.py. Motors, bearings and screws use common catalogue sizes.

Coordinates: x, y from the axis of the parent frame, z = height above the floor with
the arm raised. Frames: Base (shoulder axis), Link_1 (shoulder axis, along the link),
Link_2 (elbow axis, along the link), Wrist (tool axis).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "build_scara_hand.py")) as _f:
    exec(_f.read().split("# === CONSTANTS START ===")[1].split("# === CONSTANTS END ===")[0])

FRAME_Z = {"Base": 0.0, "Link_1": LINK1_Z[0], "Link_2": LINK2_Z[0], "J3_Quill": LINK2_Z[0]}
FIT = 0.1                                     # running clearance shown in bearings (diameter)

# ---- bought-in parts ----
BRG = (35.0, 16.0, 11.0)                      # arm joint bearing: OD, bore, width (6202-16)
BUSH = (28.0, 16.0, 37.0)                     # linear bearing LM16UU
NEMA17, NEMA17_LEN = 42.3, 48.0
GEARBOX_D, GEARBOX_LEN = 36.0, 26.0           # planetary gearbox
NEMA11, NEMA11_LEN = 28.2, 32.0
LEAD_SCREW_D = 8.0
SERVO = (23.0, 12.2, 22.5)                    # 9 g micro servo body: long, wide, tall
FINGER_BRG = (8.0, 5.0, 2.5)                  # MR85 finger joint bearing
TENDON_D = 0.8
# ---- arm pins are longer than in the first version so that the motors can drive them ----
SHOULDER_PIN_LONG = (246.0, 327.0)
ELBOW_PIN_LONG = (295.0, 368.0)
COLUMN_BORE = 78.0
Z_MOTOR_X = 150.0                             # lead screw position along link 2
# ---- actuator pack above the wrist: six servos, one tendon pair each ----
SERVO_PITCH = 13.0
SERVO_FOR = ["Thumb_turn", "Thumb", "Index", "Middle", "Ring", "Little"]
PACK_Z = (250.0, 290.0)
SERVO_Y = {n: (i - 2.5) * SERVO_PITCH for i, n in enumerate(SERVO_FOR)}   # from palm centre
SPOOL_R = 5.0
PIN_HEAD_D, PIN_HEAD_T, CLIP_T, PIN_RECESS = 7.6, 0.9, 0.7, 1.4


def cyl(d, z0, z1, x=0.0, y=0.0):
    return ("cyl", d, z0, z1, x, y)


def rev(profile, x=0.0, y=0.0):
    """Closed (radius, z) outline turned about a vertical axis."""
    return ("rev", tuple(profile), x, y)


def ring(od, bore, z0, z1, x=0.0, y=0.0):
    return rev([(bore / 2, z0), (od / 2, z0), (od / 2, z1), (bore / 2, z1)], x, y)


def bearing(od, bore, z0, z1, x=0.0, y=0.0):
    """Ball bearing with recessed shields."""
    a, b, t = bore / 2 + FIT / 2, od / 2, (od - bore) / 2 * 0.24
    s = (z1 - z0) * 0.08
    return rev([(a, z0), (a + t, z0), (a + t, z0 + s), (b - t, z0 + s), (b - t, z0), (b, z0),
                (b, z1), (b - t, z1), (b - t, z1 - s), (a + t, z1 - s), (a + t, z1), (a, z1)], x, y)


def box(x0, x1, y0, y1, z0, z1, r=0.0):
    return ("box", x0, x1, y0, y1, z0, z1, r)


def bar(p, q, w, z0, z1, ch=0.0):
    return ("bar", p, q, w, z0, z1, ch)


def bolt(d, length, at, face="+Z", head="cap"):
    """Hex-socket screw. at = point under the head, face = where the head points."""
    return ("bolt", d, length, at, face, head)


def table():
    P = []

    def part(name, parent, mat, add, cut=(), group=None, bom=None, qty=1, make="buy"):
        P.append(dict(name=name, parent=parent, mat=mat, add=list(add), cut=list(cut),
                      group=group or {"Base": "base", "Link_1": "link1", "Link_2": "link2", "J3_Quill": "quill"}[parent],
                      bom=bom or name.replace("_", " "), qty=qty, make=make))

    pm = lambda v: [(x, y) for x in (-v, v) for y in (-v, v)]
    # ------------------------------------------------------------ base and shoulder
    h, b = BASE_SIZE / 2, BASE_SIZE / 2 - BOLT_INSET
    fl = [(48.7 * math.cos(math.radians(30 + 60 * i)), 48.7 * math.sin(math.radians(30 + 60 * i))) for i in range(6)]
    part("Base", "Base", "Base_DarkGrey", [box(-h, h, -h, h, 0, BASE_T, BASE_CORNER_R)],
         [cyl(BOLT_D, -1, BASE_T + 1, x, y) for x, y in pm(b)] + [cyl(3, 5, 16, x, y) for x, y in fl], bom="Base plate 200 x 200 x 15", make="make")
    r = COLUMN_D / 2
    part("Column", "Base", "Cover_DarkGrey",
         [rev([(COLUMN_BORE / 2, BASE_T), (FLANGE_D / 2, BASE_T), (FLANGE_D / 2, BASE_T + FLANGE_T), (r, BASE_T + FLANGE_T),
               (r, COLUMN_TOP - 1.5), (r - 1.5, COLUMN_TOP), (BRG[0] / 2, COLUMN_TOP), (BRG[0] / 2, 266), (13, 266), (13, 255), (COLUMN_BORE / 2, 255)])],
         [cyl(3.2, BASE_T - 1, BASE_T + 10, x, y) for x, y in fl] + [box(-50, -30, -7, 7, 24, 36)], bom="Column, hollow, 90 dia", make="make")
    part("Base_Bolts", "Base", "Steel", [bolt(8, 14, (x, y, BASE_T), head="button") for x, y in pm(b)], bom="Screw M8 button head (to table)", qty=4)
    part("Column_Screws", "Base", "Steel", [bolt(3, 14, (x, y, BASE_T + FLANGE_T), head="button") for x, y in fl], bom="Screw M3 x 14 button head", qty=6)
    part("J1_Bearings", "Base", "Bearing_Steel", [bearing(BRG[0], BRG[1], 266, 277), bearing(BRG[0], BRG[1], 279, 290)], bom="Ball bearing 16 x 35 x 11 (6202-16)", qty=2)
    z = SHOULDER_SPACER_Z
    part("Shoulder_Spacer", "Base", "Brass", [ring(SHOULDER_SPACER_D, ARM_HOLE_D + 8, *z)], bom="Thrust washer 60 dia x 5, bronze")
    n = NEMA17 / 2
    part("J1_Motor_Plate", "Base", "Alu", [cyl(COLUMN_BORE - 0.4, 222, 228)], [cyl(24, 221, 229)], bom="Motor plate, shoulder", make="make")
    part("J1_Plate_Screws", "Base", "Steel", [bolt(4, 12, (r, 0, 225), "+X", "button"), bolt(4, 12, (-r, 0, 225), "-X", "button"),
                                               bolt(4, 12, (0, r, 225), "+Y", "button"), bolt(4, 12, (0, -r, 225), "-Y", "button")], bom="Screw M4 x 12 button head", qty=4)
    part("J1_Gearbox", "Base", "Steel", [cyl(GEARBOX_D, 222 - GEARBOX_LEN, 222)], [cyl(9, 200, 223)], bom="Planetary gearbox 36 dia")
    part("J1_Motor", "Base", "Motor_Black", [box(-n, n, -n, n, 196 - NEMA17_LEN, 196, 4)], bom="Stepper motor NEMA 17 x 48 (shoulder)")
    # -------------------------------------------------------------- link 1 and pins
    part("Link_1", "Link_1", "Link1_Blue", [bar((0, 0), (L1, 0), LINK1_W, *LINK1_Z, 1.5)],
         [cyl(ARM_HOLE_D, 290, 330), cyl(ARM_HOLE_D, 290, 330, L1)] +
         [("rod", 5.0, (x, y0, 310), "Y", 28) for x in (0, L1) for y0 in (-36,)], bom="Link 1, 300 centres", make="make")
    part("Shoulder_Pin", "Link_1", "Steel", [cyl(ARM_PIN_D, *SHOULDER_PIN_LONG)], [cyl(6, 312, 328)], bom="Shoulder pin 16 dia x 81", make="make")
    part("Shoulder_Cap", "Link_1", "Alu", [rev([(3.3, 327), (8.4, 327), (8.4, 325), (14, 325), (14, 329), (3.3, 329)])], bom="Pin cap washer 28 dia", make="make")
    part("Shoulder_Cap_Screw", "Link_1", "Steel", [bolt(6, 14, (0, 0, 329), head="button")], bom="Screw M6 x 14 button head")
    part("J1_Coupling", "Link_1", "Alu", [rev([(8, 246), (8, 262), (12, 262), (12, 230), (3.7, 230), (3.7, 246)]), cyl(8, 204, 245)], bom="Shaft coupling 8 to 16")
    part("Elbow_Spacer", "Link_1", "Brass", [ring(ELBOW_SPACER_D, ARM_HOLE_D, *ELBOW_SPACER_Z)], bom="Thrust washer 50 dia x 5, bronze")
    part("Elbow_Pin", "Link_1", "Steel", [cyl(ARM_PIN_D, *ELBOW_PIN_LONG, L1)], [cyl(6, 294, 310, L1)], bom="Elbow pin 16 dia x 73", make="make")
    part("Elbow_Cap", "Link_1", "Alu", [ring(28, 6.6, 293, 295, L1)], bom="Pin washer 28 dia", make="make")
    part("Elbow_Cap_Screw", "Link_1", "Steel", [bolt(6, 14, (L1, 0, 293), "-Z", "button")], bom="Screw M6 x 14 button head")
    part("Link1_Grub_Screws", "Link_1", "Steel", [("rod", 4.9, (x, -34.5, 310), "Y", 26.4) for x in (0, L1)], bom="Grub screw M5 x 25 (locks pin to link 1)", qty=2)
    part("J2_Coupling", "Link_1", "Alu", [rev([(8, 368), (8, 356), (12, 356), (12, 382), (3.7, 382), (3.7, 368)], L1), cyl(8, 369, 408, L1)], bom="Shaft coupling 8 to 16")
    # ---------------------------------------------------- link 2, elbow drive, Z drive
    zx = Z_MOTOR_X
    m11 = [(zx + x, y) for x, y in pm(11.5)]
    part("Link_2", "Link_2", "Link2_Orange", [bar((0, 0), (L2, 0), LINK2_W, *LINK2_Z, 1.5)],
         [cyl(BRG[0], 329, 356), cyl(17.5, 329, 337, L2), cyl(BUSH[0], 336, 356, L2), cyl(10, 329, 356, zx)] +
         [cyl(2.6, 329, 357, x, y) for x, y in m11], bom="Link 2, 200 centres", make="make")
    part("J2_Bearings", "Link_2", "Bearing_Steel", [bearing(BRG[0], BRG[1], 330.6, 341.6), bearing(BRG[0], BRG[1], 343.6, 354.6)], bom="Ball bearing 16 x 35 x 11 (6202-16)", qty=2)
    st = 16.8
    part("J2_Standoffs", "Link_2", "Alu", [cyl(7, 355, 386, x, y) for x, y in pm(st)], bom="Standoff 7 dia x 31, M3", qty=4)
    part("J2_Motor_Plate", "Link_2", "Alu", [box(-22, 22, -22, 22, 386, 390, 4)], [cyl(12, 385, 391)], bom="Motor plate, elbow", make="make")
    part("J2_Plate_Screws", "Link_2", "Steel", [bolt(3, 10, (x * 1.13, y * 1.13, 390), head="button") for x, y in pm(st)], bom="Screw M3 x 10 button head", qty=4)
    part("J2_Gearbox", "Link_2", "Steel", [cyl(GEARBOX_D, 390, 390 + GEARBOX_LEN)], [cyl(9, 389, 411)], bom="Planetary gearbox 36 dia")
    part("J2_Motor", "Link_2", "Motor_Black", [box(-n, n, -n, n, 416, 416 + NEMA17_LEN, 4)], bom="Stepper motor NEMA 17 x 48 (elbow)")
    m = NEMA11 / 2
    part("Z_Motor", "Link_2", "Motor_Black", [box(zx - m, zx + m, -m, m, 330 - NEMA11_LEN, 330, 3)], bom="Stepper motor NEMA 11 x 32 (vertical)")
    part("Z_Motor_Screws", "Link_2", "Steel", [bolt(2.5, 30, (x, y, 355), head="button") for x, y in m11], bom="Screw M2.5 x 30 button head", qty=4)
    part("Lead_Screw", "Link_2", "Steel", [("thread", LEAD_SCREW_D, 330, 440, zx, 0)], bom="Lead screw T8 x 110")
    part("Linear_Bearing", "Link_2", "Bearing_Steel", [rev([(8 + FIT / 2, 336), (14, 336), (14, 341), (13.4, 341), (13.4, 342.5), (14, 342.5), (14, 366.5), (13.4, 366.5),
                                                             (13.4, 368), (14, 368), (14, 373), (8 + FIT / 2, 373)], L2)], bom="Linear bearing LM16UU")
    part("Guide_Collar", "Link_2", "Alu", [rev([(14, 355), (17, 355), (17, 374), (16, 375), (9.5, 375), (9.5, 373), (14, 373)], L2)], bom="Bearing collar 34 dia", make="make")
    # ---------------------------------------------------------- quill and actuator pack
    px, py = PALM_OFFSET
    part("Quill_Shaft", "J3_Quill", "Steel", [cyl(SHAFT_D, *SHAFT_Z)], [cyl(6, 402, 421), cyl(6, 249, 266)], bom="Hardened shaft 16 dia x 170", make="make")
    cx = Z_MOTOR_X - L2
    nut = [(cx + x, y) for x, y in ((8, 0), (-8, 0), (0, 8), (0, -8))]
    part("Z_Carriage", "J3_Quill", "Alu", [bar((0, 0), (cx, 0), 28, 416, 428, 1)],
         [cyl(16.1, 415, 420), cyl(6.5, 415, 429), cyl(10.6, 415, 429, cx)], bom="Z carriage", make="make")
    part("Z_Nut", "J3_Quill", "Brass", [rev([(4.4, 417), (5.1, 417), (5.1, 428), (11, 428), (11, 431.5), (4.4, 431.5)], cx)], bom="Lead screw nut T8, flanged")
    part("Z_Nut_Screws", "J3_Quill", "Steel", [bolt(3, 10, (x, y, 431.5), head="button") for x, y in nut], bom="Screw M3 x 10 button head", qty=4)
    part("Shaft_Top_Screw", "J3_Quill", "Steel", [bolt(6, 22, (0, 0, 428), head="cap")], bom="Screw M6 x 22 cap head")
    sy = {k: py + v for k, v in SERVO_Y.items()}
    x0, x1, y0, y1 = px - 14, px + 24, py - 41, py + 41
    corners = [(x0 + 4, y0 + 4), (x0 + 4, y1 - 4), (x1 - 4, y0 + 4), (x1 - 4, y1 - 4)]
    channel = [cyl(2.4, 229, 251, px + s * SPOOL_R, y) for y in sy.values() for s in (-1, 1)]
    neck = [(px, py - 26), (px, py + 26)]
    part("Wrist", "J3_Quill", "Joint_Dark", [bar((0, 0), (px, py), 32, 239, 250, 1.2), box(x0, x1, y0, y1, 244, 250, 6), box(px - 15.5, px + 15.5, py - 37, py + 37, 230, 245, 13)],
         channel + [cyl(6.5, 238, 251)] + [cyl(4.4, 229, 251, x, y) for x, y in neck] + [cyl(7.4, 246, 251, x, y) for x, y in neck] +
         [cyl(2.5, 243, 251, x, y) for x, y in corners], bom="Wrist plate", make="make")
    part("Shaft_Bottom_Screw", "J3_Quill", "Steel", [bolt(6, 24, (0, 0, 239), "-Z", "button")], bom="Screw M6 x 24 button head")
    part("Palm_Screws", "J3_Quill", "Steel", [bolt(4, 28, (x, y, 246), head="button") for x, y in neck], bom="Screw M4 x 28 button head", qty=2)
    lx, wy, tz = SERVO
    sx = px + 5.5
    for k, y in sy.items():
        part(f"Servo_{k}", "J3_Quill", "Servo_Blue",
             [box(sx - lx / 2, sx + lx / 2, y - wy / 2, y + wy / 2, 260.5, 260.5 + tz, 0.8), box(sx - 16.2, sx + 16.2, y - wy / 2, y + wy / 2, 264, 266.5),
              cyl(11.4, 257.5, 262, px, y), cyl(4.8, 254, 258, px, y)], bom="Micro servo 9 g, metal gear")
        part(f"Spool_{k}", "J3_Quill", "Brass", [rev([(2.45, 251), (6, 251), (6, 251.8), (SPOOL_R - 0.6, 252.4), (SPOOL_R - 0.6, 254.8), (6, 255.4), (6, 256.2), (2.45, 256.2)], px, y)],
             bom="Tendon spool", make="make")
    rail = [box(sx + s * 14.35 - 2.9, sx + s * 14.35 + 2.9, y0 + 2, y1 - 2, 266.5, 270) for s in (-1, 1)]
    part("Servo_Rails", "J3_Quill", "Alu", rail, bom="Servo rail", qty=2, make="make")
    part("Servo_Screws", "J3_Quill", "Steel", [bolt(2, 8, (sx + s * 14.2, y, 264), "-Z", "button") for y in sy.values() for s in (-1, 1)], bom="Screw M2 x 8", qty=12)
    part("Pack_Housing", "J3_Quill", "Cover_Clear", [box(x0, x1, y0, y1, 250, PACK_Z[1], 6)],
         [box(x0 + 2, x1 - 2, y0 + 2, y1 - 2, 249, PACK_Z[1] - 2, 4)], bom="Actuator housing", make="make")
    part("Housing_Screws", "J3_Quill", "Steel", [bolt(2.5, 12, (x, y, 244), "-Z", "button") for x, y in corners], bom="Screw M2.5 x 12 button head", qty=4)
    return P


def bill_of_materials():
    """[(description, quantity, buy/make)], hand parts included."""
    rows = {}

    def add(k, q, m):
        rows[(k, m)] = rows.get((k, m), 0) + q
    for p in table():
        add(p["bom"], p["qty"], p["make"])
    add("Palm", 1, "make")
    add("Finger and thumb segments", 15, "make")
    add("Thumb turn bracket and pulley", 1, "make")
    add("Hinge pin 5 dia with head", 15, "make")
    add("E-clip for 5 mm pin", 15, "buy")
    add("Ball bearing 5 x 8 x 2.5 (MR85)", 30, "buy")
    add("Rubber fingertip pad", 5, "make")
    add("Tendon cord 0.8 dia, braided (12 runs)", 12, "buy")
    add("Silicone skin with nails", 1, "make")
    return [(k, q, m) for (k, m), q in rows.items()]


if __name__ == "__main__":
    import csv
    with open(os.path.join(HERE, "scara_human_parts_list.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["No.", "Part", "Quantity", "Make or buy"])
        for i, (k, q, m) in enumerate(sorted(bill_of_materials(), key=lambda r: (r[2], r[0])), 1):
            w.writerow([i, k, q, m])
    print(len(bill_of_materials()), "lines")
