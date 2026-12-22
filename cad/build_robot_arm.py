"""Upright five-axis robot arm with a motor-driven human-size hand, built in Blender.

  Blender -b --factory-startup --python cad/build_robot_arm.py -- [options]
      --save file.blend    finished file with studio and demo
      --dump folder        meshes and poses for robot_arm_checks.py
      --stl folder         printable parts, mm
      --set grip=1         slider values for --shot
      --shot cam_x,y,z:target_x,y,z:lens:file

Parts come from robot_arm_parts.py (arm) and real_hand.py (hand). A new scene is made; nothing is deleted.
"""
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_scara_real_hand as M     # noqa: E402
import real_hand as R                 # noqa: E402
import real_parts as P                # noqa: E402
import robot_arm_parts as A           # noqa: E402

H, MM = M.H, M.MM
SCARA_FRAMES = dict(P.FRAMES)
SLIDERS = {"j1_deg": (0.0, *A.LIMITS["j1_deg"], "Base turns"), "j2_deg": (0.0, *A.LIMITS["j2_deg"], "Shoulder, + leans forward"), "j3_deg": (0.0, *A.LIMITS["j3_deg"], "Elbow, + lowers the forearm"),
           "j4_deg": (0.0, *A.LIMITS["j4_deg"], "Forearm rolls"), "j5_deg": (0.0, *A.LIMITS["j5_deg"], "Wrist, + lifts the hand forward"), "grip": (0.0, 0.0, 1.0, "0 = open hand, 1 = thumb and index pinch"),
           "straight": (0.0, 0.0, 1.0, "Holds the four fingers straight"), "covers": (1, 0, 1, "1 = covers on, 0 = off, shows motors"), "explode": (0.0, 0.0, 1.0, "Takes everything apart")}
SIGN = {"j1_deg": 1, "j2_deg": 1, "j3_deg": 1, "j4_deg": 1, "j5_deg": -1}
JOINT = dict(zip(SLIDERS, ("J1_Turn", "J2_Shoulder", "J3_Elbow", "J4_Roll", "J5_Wrist")))
STEEL = {"Shell_Silver": ((.50, .51, .53), .75, .36), "Cover_DarkGrey": ((.028, .03, .034), .25, .42), "Bone": ((.42, .43, .45), .55, .4)}

_prim = M.prim


def prim(p, seg=48, hole=False):
    if p[0] == "mx":
        ob = prim(p[2], seg, hole)
        ob.data.transform(Matrix([*p[1], (0, 0, 0, 1)]))
        return ob
    if p[0] == "poly":                                   # outline in (y, z), thick along x
        pts = p[1]
        return H.stack([[(x, y, z) for y, z in pts] for x in (p[2], p[3])])
    return _prim(p, seg, hole)


M.prim = prim


def build():
    M.COLLECTIONS = ("Base", "Upper_Arm", "Lower_Arm", "Wrist", "Forearm", "Hand", "Covers", "Tendons", "Fasteners", "Rig", "Studio")
    M.COLORS.update(STEEL)
    M.ALL_DRIVERS.clear()
    M.CORDS.clear()
    P.FRAMES.clear()
    P.FRAMES.update(SCARA_FRAMES)
    sc = M.setup()
    sc.name = "Robot_Arm"
    q = H.OBJ["J3_Quill"]                                # the hand is made at its own reference place first
    q.parent, q.location = None, Vector(P.FRAMES["J3_Quill"]) * MM
    for n in ("J1_Shoulder", "J2_Elbow"):
        bpy.data.objects.remove(H.OBJ.pop(n))
    parent = "Base"
    M.T = A.table()
    for n in list(A.FRAMES)[1:]:
        H.empty(n, H.OBJ[parent], Vector(A.FRAMES[n]) - Vector(A.FRAMES[parent]), 40)
        parent = n
    M.stage_forearm()
    M.stage_hand()
    M.build(lambda c: True)
    M.stage_tendons()
    q.parent = H.OBJ["J5_Wrist"]                         # then hung on the wrist, palm facing the base
    q.location = Vector((R.ARM_C[0] - R.TOOL[0], R.ARM_C[1] - R.TOOL[1], -A.HAND_DROP)) * MM
    q.rotation_euler = (0, 0, math.pi)
    bpy.context.view_layer.update()
    print("FALLBACKS", M.FALLBACKS)
    rig()
    return sc


def covers():
    for n in H.OBJ:
        if n in ("Motor_Shell", "Back_Panel", "Back_Plate") or n.endswith("_Motor_Cup") or n.startswith(("Shell_Screw", "Back_Screw", "Panel_Screw")) or "_Cup_Screw" in n:
            yield n


def rig():
    c = H.empty("ARM_CTRL", None, (-190, -190, 0), 60, "CIRCLE")
    H.OBJ["SCARA_CTRL"] = c                              # name the shared helpers look for
    for k, (v, lo, hi, text) in SLIDERS.items():
        c[k] = v
        c.id_properties_ui(k).update(min=lo, max=hi, soft_min=lo, soft_max=hi, description=text, default=v)
    c.update_tag()
    bpy.context.view_layer.update()
    H.empty("TCP", H.OBJ["J3_Quill"], (0, 0, R.PINCH[2] - SCARA_FRAMES["J3_Quill"][2]), 15, "PLAIN_AXES")
    for k, j in JOINT.items():
        M.drive(H.OBJ[j], "rotation_euler", f"{SIGN[k]}*radians(a)", A.AXIS[j], a=k)
    e = "g*g*(3-2*g)"
    for j in M.JOINTS:
        a, b = M.bend(j, 0), M.bend(j, 1)
        if j == "Thumb_Base":
            M.drive(H.OBJ[j], "rotation_euler", f"radians({a:.4f}+{b - a:.4f}*{e})", 2, g="grip")
        elif j.startswith("Thumb"):
            M.drive(H.OBJ[j], "rotation_euler", f"-radians({a:.4f}+{b - a:.4f}*{e})", 1, g="grip")
        else:
            M.drive(H.OBJ[j], "rotation_euler", f"-(1-s)*radians({a:.4f}+{b - a:.4f}*{e})", 1, g="grip", s="straight")
    for n in M.CORDS:
        for k in range(1, M.STEPS + 1):
            M.drive(H.OBJ[n].data.shape_keys.key_blocks[f"grip_{k:02d}"], "value", f"max(0,1-abs(g*{M.STEPS}-{k}))", g="grip")
        for q in ("hide_viewport", "hide_render"):
            M.drive(H.OBJ[n], q, "e>.01 or s>.01", e="explode", s="straight")
    for n, row in R.ROWS.items():                        # each drum winds in as much cord as its finger needs
        L = [M.length(s[0]) for s in M.CORDS[f"Tendon_{n}"]]
        x = np.linspace(0, 1, M.STEPS + 1)
        q = np.linalg.lstsq(np.stack([x, x ** 2, x ** 3, x ** 4], 1), (L[0] - np.array(L)) / (R.SPOOL_R + R.CORD_D / 2), rcond=None)[0]
        M.drive(H.OBJ[f"Spool_{n}"], "rotation_euler", f"{-row[3]:d}*({q[0]:.4f}*g+{q[1]:.4f}*g**2+{q[2]:.4f}*g**3+{q[3]:.4f}*g**4)", 0, g="grip")
    for n in covers():
        for q in ("hide_viewport", "hide_render"):
            M.drive(H.OBJ[n], q, "c<1", c="covers")
    gap = dict(M.EXPLODE)
    gap.update({"J1_Turn": Vector((0, 0, 90)), "J2_Shoulder": Vector((0, 0, 70)), "J3_Elbow": Vector((0, 0, 110)), "J4_Roll": Vector((70, 0, 0)), "J5_Wrist": Vector((180, 0, -20)), "J3_Quill": Vector((0, 0, -50)), "Palm": Vector((0, 0, -120)), "Thumb_Base": Vector((0, 0, -22))})
    gap.update({f"{n}_{i}": Vector((0, 0, -20)) for n in R.DIGITS for i in (1, 2, 3)})
    gap.update({f"Spool_{n}": Vector((0, 0, -45 if r[2] == 282 else -20)) for n, r in R.ROWS.items()})
    for n, v in gap.items():
        for i in range(3):
            if n in H.OBJ and abs(v[i]) > 1e-6:
                M.drive(H.OBJ[n], "delta_location", f"{v[i] * MM:.5f}*e", i, e="explode")
    print("DRIVERS", len(M.ALL_DRIVERS), "broken:", M.refresh_drivers())


def sliders(**k):
    c = H.OBJ["ARM_CTRL"]
    for q, (v, *_) in SLIDERS.items():
        c[q] = type(v)(k.get(q, v))
    c.update_tag()
    bpy.context.view_layer.update()


POSES = {f"grip {i / 10:.1f}": dict(grip=i / 10) for i in range(11)}
POSES["straight"] = dict(straight=1)
POSES.update({f"{j[:2]} {v:g}": {j: v} for j in list(JOINT)[1:] for v in (A.LIMITS[j][0], A.LIMITS[j][0] / 2, A.LIMITS[j][1] / 2, A.LIMITS[j][1])})
POSES.update({f"corner {a:g} {b:g} {r:g} {w:g}": dict(j2_deg=a, j3_deg=b, j4_deg=r, j5_deg=w) for a in A.LIMITS["j2_deg"] for b in A.LIMITS["j3_deg"] for r in (0, 90, 180) for w in A.LIMITS["j5_deg"]})
POSES["home"] = dict(j2_deg=-12, j3_deg=45, j4_deg=0, j5_deg=40)
POSES["j1 90"] = dict(j1_deg=90)


def dump(folder):
    os.makedirs(folder, exist_ok=True)
    obs = [o for n, o in H.OBJ.items() if o.type == "MESH" and n not in M.CORDS]
    d = {}
    for o in obs:
        me = o.data
        if me.name + "|v" not in d:
            me.calc_loop_triangles()
            v, f = np.empty(len(me.vertices) * 3), np.empty(len(me.loop_triangles) * 3, int)
            me.vertices.foreach_get("co", v)
            me.loop_triangles.foreach_get("vertices", f)
            d[me.name + "|v"], d[me.name + "|f"] = v.reshape(-1, 3), f.reshape(-1, 3)
    out = {}
    for n, k in POSES.items():
        sliders(**k)
        out[n] = {o.name: [list(r) for r in o.matrix_world] for o in obs + [H.OBJ[x] for x in (*JOINT.values(), "TCP")]}
    H.stage_studio(bpy.context.scene)                    # and along the demo itself, every fifth of a second
    demo(bpy.context.scene)
    for f in range(1, 511, 6):
        if not 360 < f < 492:                            # parts are pulled apart on purpose here
            bpy.context.scene.frame_set(f)
            out[f"demo {f}"] = {o.name: [list(r) for r in o.matrix_world] for o in obs + [H.OBJ[x] for x in (*JOINT.values(), "TCP")]}
    np.savez(os.path.join(folder, "mesh.npz"), **d)
    json.dump(dict(poses=out, sliders=POSES, mesh={o.name: o.data.name for o in obs}, parts={p["name"]: [p["frame"], p.get("coll", "")] for p in M.T.parts.values()},
                   screws=[(s["name"], s["into"], list(s["through"]), s["frame"]) for s in M.T.screws], retain=M.T.retain), open(os.path.join(folder, "poses.json"), "w"))
    print("DUMP", len(obs), "parts", len(out), "poses")


#        seconds: j1, j2, j3, j4, j5, grip, covers, explode
HOME = (0, -12, 45, 0, 40)
DEMO = [(0, *HOME, 0, 1, 0), (2, 35, 15, 5, 0, 32, 0, 1, 0), (3.2, 35, 30, -3, 0, 45, 0, 1, 0), (4.4, 35, 30, -3, 0, 45, 1, 1, 0), (5.6, 35, 5, 0, 0, 60, 1, 1, 0), (7, -20, -5, 10, 90, 60, 1, 1, 0), (8, -20, -5, 10, 90, 60, 0, 1, 0),
        (9.4, *HOME, 0, 1, 0), (9.6, *HOME, 0, 0, 0), (10.8, *HOME, 1, 0, 0), (12, *HOME, 0, 0, 0), (13.4, 0, 0, 0, 0, 0, 0, 1, 1), (14.8, 0, 0, 0, 0, 0, 0, 1, 1), (16.4, *HOME, 0, 1, 0), (17, *HOME, 0, 1, 0)]
CAMERA = [(0, (1250, -1750, 760), (130, 0, 350)), (2.2, (1250, -1750, 760), (150, 0, 350)), (3.4, (1130, -520, 400), (400, 250, 210)), (4.6, (1130, -520, 400), (400, 250, 210)), (6, (1700, -1650, 850), (170, 0, 390)), (8.4, (1700, -1650, 850), (170, 0, 390)),
          (9.6, (930, -760, 450), (310, 10, 240)), (12, (930, -760, 450), (310, 10, 240)), (13.4, (2100, -3100, 1150), (330, 0, 480)), (14.8, (2100, -3100, 1150), (330, 0, 480)), (16.4, (1250, -1750, 760), (130, 0, 350)), (17, (1250, -1750, 760), (130, 0, 350))]


def demo(sc):
    sc.render.fps, sc.frame_start, sc.frame_end = 30, 1, 510
    c = H.OBJ["ARM_CTRL"]
    for t, *vals in DEMO:
        for k, v in zip((*JOINT, "grip", "covers", "explode"), vals):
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
        for q in f.keyframe_points:
            if "covers" in f.data_path:
                q.interpolation = "CONSTANT"
            else:
                q.handle_left_type = q.handle_right_type = "AUTO_CLAMPED"
    for o in (cam, aim):
        for f in M.fcurves(o):
            for q in f.keyframe_points:
                q.handle_left_type = q.handle_right_type = "AUTO_CLAMPED"


def save(sc, path):
    H.stage_studio(sc)
    for n, p in (("Key", (-700, -1500, 1700)), ("Fill", (1700, -1200, 900)), ("Rim", (700, 850, 1600))):
        o = bpy.data.objects["Light_" + n]
        o.location, o.data.energy = Vector(p) * MM, o.data.energy * 1.9
        H.look_at(o, (150, 0, 350))
    demo(sc)
    sc["credit"] = "Own design for this project, styled after a stock picture of an industrial arm with a hand."
    c = H.OBJ["Cam_Iso"]
    c.location, c.data.lens = Vector((1250, -1750, 760)) * MM, 50
    H.look_at(c, (130, 0, 350))
    sc.camera = c
    sc.frame_set(1)
    sc.render.filepath = "//renders_arm/"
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
    bpy.context.view_layer.objects.active = H.OBJ["ARM_CTRL"]
    H.OBJ["ARM_CTRL"].select_set(True)
    print("BAD DRIVERS", M.refresh_drivers())
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(path), compress=True)


def main():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    opt = lambda k: a[a.index(k) + 1] if k in a else None
    sc = build()
    if opt("--dump"):
        dump(opt("--dump"))
    if opt("--stl"):
        os.makedirs(opt("--stl"), exist_ok=True)
        for p in M.T.parts.values():
            if p["make"] == "make" and not p["name"].startswith(("Wrist_Post",)):
                H.write_stl(H.OBJ[p["name"]], os.path.join(opt("--stl"), p["name"] + ".stl"))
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
