"""SCARA arm with the five-servo hand from GrabCAD, joined by a bolted adapter.

  Blender -b --factory-startup --python cad/build_scara_servo_hand.py -- [options]
      --save file.blend                             finished file with studio and demo
      --dump folder                                 meshes and poses for servo_hand_checks.py
      --stl folder                                  printable adapter parts, mm
      --set grip=1,cover=0                          slider values for --shot
      --shot cam_x,y,z:target_x,y,z:lens:file  quick picture

The arm comes from real_parts.py, the hand from servo_hand_mesh.npz and servo_hand_fit.npz (see README_servo_hand.md), and
the linkage from servo_hand.py. A new scene is made; nothing in the file is deleted.
"""
import json
import math
import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_scara_real_hand as M     # noqa: E402
import real_parts as P                # noqa: E402
import servo_hand as K                # noqa: E402

H, MM = M.H, M.MM
PLACE = K.placement()
WX, WY, WZ = PLACE[:3, :3] @ K.WRIST + PLACE[:3, 3]
POST_Z0, SEAT_Z = WZ - K.END_UP + .01, WZ - K.SEAT_UP          # outer end and inner face of the hand's wrist wall
SLIDERS = {"theta1_deg": (0.0, -90.0, 180.0, "Shoulder"), "theta2_deg": (0.0, -150.0, 150.0, "Elbow"), "z_mm": (0.0, -40.0, 0.0, "Lowers the hand"),
           "grip": (0.0, 0.0, 1.0, "0 = open hand, 1 = thumb and index pinch"), "straight": (0.0, 0.0, 1.0, "Holds all fingers straight"),
           "cover": (1, 0, 1, "1 = back cover on, 0 = off, shows the servos"), "explode": (0.0, 0.0, 1.0, "Takes everything apart")}
STEPS = 40
BODY = {}


def adapter(t):
    f, tx = "J3_Quill", P.L1 + P.L2
    k = dict(coll="Adapter", loc="Adapter")
    t.part("Hand_Bracket", f, "Alu", [P.bar((tx, 0), (WX, WY), 44, 380, 392), P.cyl(44, 391, 404, tx, 0)],
           [P.cyl(16.04, 379, 406, tx, 0), P.box(tx, tx + 25, -.75, .75, 379, 406)], ex=(0, 0, 40), size=f"44 wide, {math.hypot(tx - WX, WY):.1f} centres, 12 thick", make="make", why="Clamps the hand to the 16 mm shaft", **k)
    for i, z in enumerate((386, 398)):
        t.screw(f"Bracket_Clamp_Screw_{i + 1}", "cap", 4.0, 18, (tx + 12.8, 9, z), (0, 1, 0), "Hand_Bracket", ("Hand_Bracket",), f, cb=.01, ex=30, why="Grips the shaft")
    t.part("Wrist_Post", f, "Alu", [P.cyl(44, POST_Z0, 380, WX, WY)], [P.cyl(24, POST_Z0 + 12, 381, WX, WY)], ex=(0, 0, 20), size=f"44 OD, 24 bore, {380 - POST_Z0:.1f} long", make="make", why="Joins the bracket to the hand's wrist", **k)
    for i, (x, y) in enumerate(P.pm(11.7, WX, WY)):
        t.screw(f"Bracket_Screw_{i + 1}", "button", 4.0, 25, (x, y, 392), P.Z, "Wrist_Post", ("Hand_Bracket",), f, ex=70, why="Bracket to post")
    for i, (x, y) in enumerate(P.pm(4.2, WX, WY)):
        t.screw(f"Wrist_Screw_{i + 1}", "button", 3.0, 30, (x, y, SEAT_Z), (0, 0, -1), "Wrist_Post", (), f, ex=60, why="Hand to post, from inside the wrist")
    t.hold("Hand", "20 mm wrist wall, flat against Wrist_Post", "4x M3 x 30 from inside the wrist", "Wrist_Post, bolted to Hand_Bracket")


def arm():
    M.T = P.table()
    adapter(M.T)
    M.T.retain = [tuple(str(c).replace("Forearm_Bracket", "Hand_Bracket") for c in r) for r in M.T.retain]
    M.build(lambda c: True)


MATS = {"Hand_White": ((.72, .72, .74), 0, .45), "Hand_Cover": ((.40, .41, .43), 0, .5), "Finger_Grey": ((.42, .43, .44), 0, .45), "Finger_Dark": ((.06, .062, .066), 0, .5), "Link_Blue": ((.01, .16, .34), 0, .4), "Servo_Blue": ((.03, .05, .42), .05, .35)}


def mat_of(n):
    if n == "Hand_Cover":
        return n
    for k, m in (("Hand_Base", "Hand_White"), ("Case", "Servo_Blue"), ("Horn", "Hand_White"), ("Gear", "Hand_White"), ("Seg1", "Finger_Grey"), ("Tip", "Finger_Grey"), ("Seg2", "Finger_Dark"), ("Screw", "Screw_Black"), ("Pin", "Steel")):
        if k in n:
            return m
    return "Link_Blue"


def put(name, v, f, parent, basis, origin, coll="Hand"):
    """Mesh from hand coordinates into the frame of its hinge; shape unchanged."""
    v = (np.asarray(v, float) - origin) @ basis
    me = bpy.data.meshes.new(name)
    me.from_pydata((v * MM).tolist(), [], f.tolist())
    bm = bmesh.new()
    bm.from_mesh(me)
    if bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    for q in bm.faces:
        q.smooth = True
    bm.to_mesh(me)
    bm.free()
    me.materials.append(H.MAT[mat_of(name)])
    me.set_sharp_from_angle(angle=math.radians(32))
    ob = bpy.data.objects.new(name, me)
    ob.modifiers.new("Clean_Shading", "WEIGHTED_NORMAL").keep_sharp = True
    H.place(ob, coll, parent, (0, 0, 0))
    H.OBJ[name], H.GROUP[name] = ob, "J3_Quill"
    return ob


def hinge_screw(name, kind, d, length, at, out, ex, why, into):
    M.add_screw(dict(name=name, kind=kind, d=d, len=length, frame="J3_Quill", out=(0, 0, 1), ex=0), H.OBJ["Servo_Hand"], Matrix.Translation(Vector(at)) @ M.align(tuple(out)))
    M.EXPLODE[name] = Vector(out) * ex
    FIX.append((name, kind, d, length, why, into))


FIX = []


def pin(c, B, r, z0, z1, n=48):
    """Plain round pin along the hinge axis, hand coordinates."""
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    p = np.array([[r * np.cos(t), r * np.sin(t), z] for z in (z0, z1) for t in a] + [[0, 0, z0], [0, 0, z1]])
    f = [q for i in range(n) for j in [(i + 1) % n] for q in ((i, j, n + j), (i, n + j, n + i), (2 * n, j, i), (2 * n + 1, n + i, n + j))]
    return c + p @ B.T, np.array(f)


def hand():
    for n, (rgb, me, ro) in MATS.items():
        m = H.MAT[n] = bpy.data.materials.new(n)
        m.use_nodes = True
        m.diffuse_color = (*rgb, 1)
        b = next(q for q in m.node_tree.nodes if q.type == "BSDF_PRINCIPLED")
        b.inputs["Base Color"].default_value, b.inputs["Metallic"].default_value, b.inputs["Roughness"].default_value = (*rgb, 1), me, ro
    root = H.empty("Servo_Hand", H.OBJ["J3_Quill"], (0, 0, 0), 20)
    X = PLACE.copy()
    X[:3, 3] = (X[:3, 3] - np.array(P.FRAMES["J3_Quill"])) * MM
    q = Matrix(X.tolist())
    root.location, root.rotation_euler = q.to_translation(), q.to_euler()
    I, O = np.eye(3), np.zeros(3)
    done = set()
    for n in K.DIGITS:
        g = K.Digit(n)
        B = np.c_[g.u, g.v, g.axis]
        near = K.Z[n + "_Seg1|v"].mean(0)
        r = H.empty(n + "_Frame", root, (0, 0, 0), 6)
        r.rotation_euler = Matrix(B.tolist()).to_euler()
        at = lambda c: g.p3(c, near)
        for b, (par, c) in g.bodies().items():
            o = H.empty(f"{n}_{b}_J", H.OBJ[f"{n}_{par}_J"] if par else r, tuple((at(c) - (at(g.bodies()[par][1]) if par else O)) @ B), 5)
            put(f"{n}_{b}", K.Z[f"{n}_{b}|v"], K.Z[f"{n}_{b}|f"], o, B, at(c))
            BODY[f"{n}_{b}_J"] = (n, b, par)
            done.add(f"{n}_{b}")
        owner = {1: "Seg2", 2: "Seg1", 3: "Tip", 4: "Seg2", 5: None, 6: None}
        for i, b in owner.items():
            v, f = K.Z[f"{n}_Screw_{i}|v"], K.Z[f"{n}_Screw_{i}|f"]
            if b:
                put(f"{n}_Screw_{i}", v, f, H.OBJ[f"{n}_{b}_J"], B, at(g.bodies()[b][1]))
            else:
                put(f"{n}_Screw_{i}", v, f, root, I, O)
            done.add(f"{n}_Screw_{i}")
        put(f"{n}_Added_Pin", *pin(at(g.G), B, 1.5, -5.6, 5.9), H.OBJ[f"{n}_Seg1_J"], B, at(g.A))      # the file has a hole but no pin here; bone 2 covers both ends
        o = H.OBJ[f"{n}_Horn_J"]                                                          # output gear turns with the horn
        put(f"{n}_Servo_Gear", K.Z[f"{n}_Servo_Gear|v"], K.Z[f"{n}_Servo_Gear|f"], o, B, at(g.S))
        done.add(f"{n}_Servo_Gear")
    for n in K.Z["names"]:
        if n not in done:
            put(str(n), K.Z[n + "|v"], K.Z[n + "|f"], root, I, O)
    for n in K.DIGITS:                                                                      # servo, horn and cover screws: holes are in the file, screws are not
        a = np.array(K.Digit(n).axis)
        c = K.Z[n + "_Servo_Case|v"].mean(0)
        holes = sorted((h for h in SERVO_HOLES if np.cross(h[1], a) @ np.cross(h[1], a) < 1e-3), key=lambda h: np.linalg.norm(h[0] - c))[:2]
        s = -1 if n == "Index" else 1
        for i, (p, d) in enumerate(holes):
            hinge_screw(f"{n}_Servo_Screw_{i + 1}", "button", 2.0, 7, p + a * s * 5.05, a * s, 40 if s > 0 else 55, "Servo to hand", "Hand_Base")
        p = np.array(max(K.AX[n + "_Horn"], key=lambda q: q[0])[1:4])
        hinge_screw(f"{n}_Horn_Screw", "cap", 1.5, 6, p + a * (-.3 if s < 0 else .45), a * s, 65, "Horn to servo", n + "_Servo_Gear")
    for i, (p, d, s) in enumerate(K.COVER_HOLES):
        hinge_screw(f"Hand_Cover_Screw_{i + 1}", "button", 3.0, 10, np.array(p) + np.array(d) * s, np.array(d) * np.sign(s), 60, "Cover to hand", "Hand_Base")
    M.EXPLODE.update({"Hand_Cover": Vector((110, 0, 0))})
    for n in K.DIGITS:
        M.EXPLODE[f"{n}_Servo_Case"] = Vector((45, 0, 0))


SERVO_HOLES = [(np.array(a), np.array(d)) for a, d in (
    ((65.0, 153.73, 141.38), (.116, -.017, .993)), ((60.71, 147.89, 102.58), (.116, -.017, .993)), ((69.13, 127.2, 167.92), (.116, -.017, .993)), ((66.03, 125.76, 140.79), (.116, -.017, .993)),
    ((61.74, 119.92, 101.98), (.116, -.017, .993)), ((62.84, 113.8, 109.3), (.116, -.017, .993)), ((70.17, 99.22, 167.32), (.116, -.017, .993)), ((63.88, 85.82, 108.71), (.116, -.017, .993)),
    ((65.08, 60.21, 68.67), (.674, .738, .029)), ((68.44, 56.05, 96.15), (.674, .738, .029)))]


def curve_drive(ob, path, index, xs, ys, prop="grip"):
    """Slider to angle through a lookup curve, so the linkage is exact and needs no scripts."""
    f = ob.driver_add(path, index)
    f.driver.type = "SUM"
    v = f.driver.variables.new()
    v.targets[0].id, v.targets[0].data_path = H.OBJ["SCARA_CTRL"], f'["{prop}"]'
    for m in list(f.modifiers):
        f.modifiers.remove(m)
    f.keyframe_points.clear()                                   # new drivers come with two points of their own
    f.keyframe_points.add(len(xs))
    for k, x, y in zip(f.keyframe_points, xs, ys):
        k.co, k.interpolation = (x, y), "LINEAR"
    f.update()
    CURVES.append(f)


CURVES = []


def refresh():
    """Make Blender evaluate every slider link, also the ones that have not moved yet."""
    for f in CURVES:
        f.driver.type = "SUM"
        f.id_data.update_tag()
    bad = M.refresh_drivers()
    bpy.context.view_layer.update()
    return bad + [f.data_path for f in CURVES if not f.driver.is_valid]


def rel(n, b, par, g, straight=0.0):
    r = K.Digit(n).solve(K.angle(n, g, straight))
    d = r[b] - (r[par] if par else 0)
    return math.radians((d + 180) % 360 - 180)


def rig():
    c = H.empty("SCARA_CTRL", None, (-150, -150, 0), 60, "CIRCLE")
    for k, (v, lo, hi, text) in SLIDERS.items():
        c[k] = v
        c.id_properties_ui(k).update(min=lo, max=hi, soft_min=lo, soft_max=hi, description=text, default=v)
    c.update_tag()
    bpy.context.view_layer.update()
    tcp = PLACE[:3, :3] @ K.CONTACT + PLACE[:3, 3] - np.array(P.FRAMES["J3_Quill"])
    H.empty("TCP", H.OBJ["J3_Quill"], tuple(tcp), 15, "PLAIN_AXES")
    M.drive(H.OBJ["J1_Shoulder"], "rotation_euler", "radians(a)", 2, a="theta1_deg")
    M.drive(H.OBJ["J2_Elbow"], "rotation_euler", "radians(a)", 2, a="theta2_deg")
    z0 = H.OBJ["J3_Quill"].location.z
    M.drive(H.OBJ["J3_Quill"], "location", f"{z0:.6f}+a*.001", 2, a="z_mm")
    xs = np.linspace(0, 1, STEPS + 1)
    for j, (n, b, par) in BODY.items():
        curve_drive(H.OBJ[j], "rotation_euler", 2, xs, [rel(n, b, par, x) for x in xs])
        base = rel(n, b, par, 0)
        curve_drive(H.OBJ[j], "delta_rotation_euler", 2, xs, [rel(n, b, par, 0, x) - base for x in xs], "straight")
    for n in ["Hand_Cover"] + [f"Hand_Cover_Screw_{i + 1}" for i in range(4)]:
        for q in ("hide_viewport", "hide_render"):
            M.drive(H.OBJ[n], q, "c<1", c="cover")
    gap = dict(M.EXPLODE)
    for n in K.DIGITS:
        gap[f"{n}_Frame"] = Vector((0, 22, 0)) if n != "Thumb" else Vector((0, 0, -60))
        gap[f"{n}_Servo_Case"] = Vector((45, 0, 0))
        g = K.Digit(n)
        e1, e2 = (g.C - g.A) / np.linalg.norm(g.C - g.A), (g.E - g.C) / np.linalg.norm(g.E - g.C)
        for k, v in (("Seg2", (*(e1 * 14), 0)), ("Tip", (*(e2 * 12), 0)), ("Long", (*(e1 * 10), -26)), ("Short", (*(e1 * 14), -26)), ("Rod", (22, 0, 0)), ("Horn", (45, -50, 0))):
            gap[f"{n}_{k}_J"] = Vector(v)
        for k in range(1, 7):
            gap[f"{n}_Screw_{k}"] = Vector(K.Digit(n).axis) * 22 if k > 4 else Vector((0, 0, 22))
        gap[f"{n}_Added_Pin"] = Vector((0, 0, 22))
    gap["Servo_Hand"] = Vector((0, 0, 0))
    for n, v in gap.items():
        for i in range(3):
            if n in H.OBJ and abs(v[i]) > 1e-6:
                M.drive(H.OBJ[n], "delta_location", f"{v[i] * MM:.5f}*e", i, e="explode")
    print("DRIVERS", len(M.ALL_DRIVERS) + len(CURVES), "broken:", refresh())


def build():
    M.COLLECTIONS = ("Base", "Link1", "Link2", "Quill", "Adapter", "Hand", "Fasteners", "Rig", "Studio")
    M.ALL_DRIVERS.clear()
    CURVES.clear()
    sc = M.setup()
    sc.name = "SCARA_Servo_Hand"
    BODY.clear()
    FIX.clear()
    arm()
    hand()
    rig()
    return sc


# time s, theta1, theta2, z, grip, cover, explode
DEMO = [(0, 0, 0, 0, 0, 1, 0), (2.2, 35, 55, 0, 0, 1, 0), (3.0, 35, 55, -40, 0, 1, 0), (4.4, 35, 55, -40, 1, 1, 0), (5.2, 35, 55, 0, 1, 1, 0), (6.6, 0, 0, 0, 1, 1, 0), (7.4, 0, 0, 0, 0, 1, 0), (7.6, 0, 0, 0, 0, 0, 0), (9.0, 0, 0, 0, 1, 0, 0),
        (10.4, 0, 0, 0, 0, 0, 0), (11.6, 0, 0, 0, 0, 0, 1), (12.8, 0, 0, 0, 0, 0, 1), (14.0, 0, 0, 0, 0, 0, 0), (15.0, 0, 0, 0, 0, 1, 0)]
CAMERA = [(0, (1150, -1450, 780), (235, 0, 300)), (2.2, (1150, -1450, 780), (235, 0, 300)), (3.2, (760, 420, 330), (290, 385, 190)), (5.2, (790, 420, 360), (290, 385, 220)), (6.6, (1010, -330, 330), (450, -20, 215)), (7.3, (1010, -330, 330), (450, -20, 215)),
          (7.9, (-10, -330, 330), (440, -25, 225)), (10.4, (-10, -330, 330), (440, -25, 225)), (11.4, (700, -1750, 620), (260, 0, 330)), (13.2, (700, -1750, 620), (260, 0, 330)), (14.4, (1150, -1450, 780), (235, 0, 300)), (15.0, (1150, -1450, 780), (235, 0, 300))]


def demo(sc):
    sc.render.fps, sc.frame_start, sc.frame_end = 30, 1, 450
    c = H.OBJ["SCARA_CTRL"]
    for t, *vals in DEMO:
        for k, v in zip(("theta1_deg", "theta2_deg", "z_mm", "grip", "cover", "explode"), vals):
            c[k] = type(SLIDERS[k][0])(v)
            c.keyframe_insert(f'["{k}"]', frame=max(1, round(t * 30)))
    cam, aim = H.OBJ["Cam_Video"], bpy.data.objects.new("Cam_Video_Target", None)
    H.COLL["Studio"].objects.link(aim)
    aim.empty_display_size = .01
    k = cam.constraints.new("TRACK_TO")
    k.target, k.track_axis, k.up_axis = aim, "TRACK_NEGATIVE_Z", "UP_Y"
    cam.data.lens, cam.data.clip_start = 50, .01
    for t, loc, tgt in CAMERA:
        for o, v in ((cam, loc), (aim, tgt)):
            o.location = Vector(v) * MM
            o.keyframe_insert("location", frame=max(1, round(t * 30)))
    for f in M.fcurves(c):
        if "cover" in f.data_path:
            for q in f.keyframe_points:
                q.interpolation = "CONSTANT"
    for o in (cam, aim):
        for f in M.fcurves(o):
            for q in f.keyframe_points:
                q.handle_left_type = q.handle_right_type = "AUTO_CLAMPED"


def save(sc, path):
    H.stage_studio(sc)
    H.OBJ["Backdrop"] = bpy.data.objects["Backdrop"]
    demo(sc)
    sc["credit"] = "Hand: 'Animation Robotic hand with five servos SG90' by Luca Delbarba (GrabCAD), after the robotic hand concept by Nerman Turkic. Adapter, added screws and arm: this project."
    c = H.OBJ["Cam_Iso"]
    c.location, c.data.lens = Vector((1120, -1400, 820)) * MM, 50
    H.look_at(c, (235, 0, 300))
    H.OBJ["Cam_Front"].location, H.OBJ["Cam_Front"].data.ortho_scale = Vector((200, -1500, 300)) * MM, 1.18
    sc.camera = c
    sc.frame_set(1)
    sc.render.filepath = "//renders_servo/"
    for other in [x for x in bpy.data.scenes if x != sc]:
        for ob in list(other.objects):
            bpy.data.objects.remove(ob)
        bpy.data.scenes.remove(other)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                sp = area.spaces[0]
                sp.shading.type, sp.clip_start = "MATERIAL", .005
                sp.overlay.show_extras = sp.overlay.show_relationship_lines = False
                sp.region_3d.view_perspective = "CAMERA"
    for q in bpy.context.selected_objects:
        q.select_set(False)
    bpy.context.view_layer.objects.active = H.OBJ["SCARA_CTRL"]
    H.OBJ["SCARA_CTRL"].select_set(True)
    print("BAD DRIVERS", refresh())
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(path), compress=True)


def sliders(**k):
    c = H.OBJ["SCARA_CTRL"]
    for q, (v, *_) in SLIDERS.items():
        c[q] = type(v)(k.get(q, v))
    c.update_tag()
    refresh()


def dump(folder):
    """Local meshes once, then every part's placement in every test pose, straight from the Blender rig."""
    os.makedirs(folder, exist_ok=True)
    obs = [o for n, o in H.OBJ.items() if o.type == "MESH"]
    d, seen = {}, {}
    for o in obs:
        me = o.data
        if me.name not in seen:
            me.calc_loop_triangles()
            v = np.empty(len(me.vertices) * 3)
            me.vertices.foreach_get("co", v)
            f = np.empty(len(me.loop_triangles) * 3, int)
            me.loop_triangles.foreach_get("vertices", f)
            d[me.name + "|v"], d[me.name + "|f"], seen[me.name] = v.reshape(-1, 3), f.reshape(-1, 3), 1
    poses = {f"grip {i / 10:.1f}": dict(grip=i / 10) for i in range(11)}
    poses["straight"] = dict(straight=1)
    poses["straight low"] = dict(straight=1, z_mm=-40)
    poses["check3"] = dict(theta1_deg=30, theta2_deg=60)
    for a in (-150, -90, 0, 90, 150):
        for z in (0, -40):
            for g in (0, 1):
                poses[f"theta2 {a} z {z} grip {g}"] = dict(theta2_deg=a, z_mm=z, grip=g)
    for a in (-90, 180):
        poses[f"theta1 {a}"] = dict(theta1_deg=a)
    out = {}
    for n, k in poses.items():
        sliders(**k)
        out[n] = {o.name: [list(r) for r in o.matrix_world] for o in obs + [H.OBJ[x] for x in ("J1_Shoulder", "J2_Elbow", "TCP")]}
    sliders()
    np.savez(os.path.join(folder, "mesh.npz"), **d)
    info = dict(poses=out, mesh={o.name: o.data.name for o in obs}, group={o.name: H.GROUP.get(o.name) for o in obs}, screws=[(s["name"], s["into"], list(s["through"])) for s in M.T.screws], fix=FIX, retain=M.T.retain,
                loose=[o.name for o in obs if o.scale[:] != (1, 1, 1) and "Screw" not in o.name])
    json.dump(info, open(os.path.join(folder, "poses.json"), "w"))
    print("DUMP", len(obs), "parts", len(out), "poses")


def main():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    opt = lambda k: a[a.index(k) + 1] if k in a else None
    sc = build()
    if opt("--dump"):
        dump(opt("--dump"))
    if opt("--stl"):
        os.makedirs(opt("--stl"), exist_ok=True)
        for n in ("Hand_Bracket", "Wrist_Post"):
            H.write_stl(H.OBJ[n], os.path.join(opt("--stl"), n + ".stl"))
    if "--shot" in a:
        M.quick_light(sc)
        sliders(**{k: float(v) for k, v in (q.split("=") for q in (opt("--set") or "").split(",") if q)})
        for i, k in enumerate(a):
            if k == "--shot":
                M.shot(sc, a[i + 1])
    if opt("--save"):
        save(sc, opt("--save"))


if __name__ == "__main__":
    main()
