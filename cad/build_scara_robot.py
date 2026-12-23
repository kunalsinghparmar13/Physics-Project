"""Industrial-style SCARA with a two-jaw gripper, built in Blender from scara_robot_parts.py.

  Blender -b --factory-startup --python cad/build_scara_robot.py -- [options]
      --save file.blend      finished file with studio and demo
      --dump DIR             solids and positions for scara_robot_checks.py
      --stl DIR              one STL per part you would make, in mm
      --set grip=1,covers=0  sliders for the quick pictures
      --shot cam_x,y,z:target_x,y,z:lens:file      quick picture (mm; lens < 0 = parallel view width)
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
import build_scara_hand as H           # noqa: E402  mesh tools
import build_scara_real_hand as M      # noqa: E402  part builder, screws, drivers
import real_parts as P                 # noqa: E402
import scara_robot_parts as A          # noqa: E402

MM = .001
M.COLORS.update({"Paint_White": ((.74, .75, .76), 0, .32), "Trim_Grey": ((.13, .14, .155), .1, .42), "Hose_Black": ((.02, .02, .022), 0, .5), "Lamp_Green": ((.03, .6, .12), 0, .25)})
SLIDERS = {"theta1_deg": (0.0, -90.0, 180.0, "Shoulder angle"), "theta2_deg": (0.0, -150.0, 150.0, "Elbow angle"), "z_mm": (0.0, -40.0, 0.0, "Shaft down"),
           "grip": (0.0, 0.0, 1.0, "0 open, 1 closed"), "covers": (1, 0, 1, "0 hides the hood, cable and column cover"), "explode": (0.0, 0.0, 1.0, "Pulls the parts apart")}
old_prim = M.prim


def prim(p, seg=48, hole=False):
    if p[0] == "loft":
        return H.stack(p[1])
    if p[0] == "pipe":
        pts = [Vector(q) for q in p[2]]
        d = p[1] if isinstance(p[1], list) else [p[1]] * len(pts)
        rings, up = [], None
        for i, c in enumerate(pts):
            t = (pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]).normalized()
            up = (up - t * up.dot(t)).normalized() if up else t.orthogonal().normalized()
            side = t.cross(up)
            rings.append([tuple(c + d[i] / 2 * (up * math.cos(a) + side * math.sin(a))) for a in (2 * math.pi * k / 28 for k in range(28))])
        return H.stack(rings)
    return old_prim(p, seg, hole)


M.prim = prim


def build():
    M.COLLECTIONS = ("Base", "Link1", "Link2", "Quill", "Gripper", "Fasteners", "Rig", "Studio")
    M.FRAME_COLL.update({n: "Gripper" for n in A.FRAMES if n.startswith("Grip_")})
    M.ALL_DRIVERS.clear()
    P.FRAMES.clear()
    P.FRAMES.update(A.FRAMES)
    M.T = A.table()
    for p in M.T.parts.values():
        if p["loc"] == "Gripper":
            p["coll"] = "Gripper"
    sc = M.setup()
    sc.name = "SCARA_Robot"
    for n, up in A.PARENT.items():
        if n not in H.OBJ:
            H.empty(n, H.OBJ[up], Vector(A.FRAMES[n]) - Vector(A.FRAMES[up]), 8)
    M.build(lambda c: True)
    print("FALLBACKS", M.FALLBACKS)
    rig()
    return sc


def rig():
    c = H.empty("SCARA_CTRL", None, (-150, -150, 0), 60, "CIRCLE")
    for k, (v, lo, hi, text) in SLIDERS.items():
        c[k] = v
        c.id_properties_ui(k).update(min=lo, max=hi, soft_min=lo, soft_max=hi, description=text, default=v)
    c.update_tag()
    bpy.context.view_layer.update()
    H.empty("TCP", H.OBJ["J3_Quill"], (0, 0, A.CONTACT_Z - A.OLD_FRAMES["J3_Quill"][2]), 15, "PLAIN_AXES")
    M.drive(H.OBJ["J1_Shoulder"], "rotation_euler", "radians(a)", 2, a="theta1_deg")
    M.drive(H.OBJ["J2_Elbow"], "rotation_euler", "radians(a)", 2, a="theta2_deg")
    M.drive(H.OBJ["J3_Quill"], "location", f"{H.OBJ['J3_Quill'].location.z:.6f}+a*.001", 2, a="z_mm")
    for n, s in (("L", 1), ("R", -1)):
        for k, q in (("Arm", s), ("Link", s), ("Jaw", -s)):
            M.drive(H.OBJ[f"Grip_{n}_{k}"], "rotation_euler", f"{q}*radians({A.OPEN_DEG:g}*(1-g))", 1, g="grip")
    for n in H.OBJ:
        if n.startswith(A.HOOD_OFF):
            for q in ("hide_viewport", "hide_render"):
                M.drive(H.OBJ[n], q, "c<1", c="covers")
    gap = dict(M.EXPLODE)
    gap.update({"J1_Shoulder": Vector((0, 0, 170)), "J2_Elbow": Vector((0, 0, 80)), "J3_Quill": Vector((0, 0, -170))})
    for n, v in gap.items():
        for i in range(3):
            if n in H.OBJ and abs(v[i]) > 1e-6:
                M.drive(H.OBJ[n], "delta_location", f"{v[i] * MM:.5f}*e", i, e="explode")
    print("DRIVERS", len(M.ALL_DRIVERS), "broken:", M.refresh_drivers())


def sliders(**k):
    c = H.OBJ["SCARA_CTRL"]
    for q, (v, *_) in SLIDERS.items():
        c[q] = type(v)(k.get(q, v))
    c.update_tag()
    bpy.context.view_layer.update()


POSES = {f"grip {i / 10:.1f}": dict(grip=i / 10) for i in range(11)}
POSES.update(low=dict(z_mm=-40), check3=dict(theta1_deg=30, theta2_deg=60))
POSES.update({f"arm {a} {b} z {z} grip {g}": dict(theta1_deg=a, theta2_deg=b, z_mm=z, grip=g) for a in range(-90, 181, 30) for b in (-150, -135, -105, -60, 0, 60, 90, 105, 135, 150) for z in (0, -40) for g in (0, 1)})


def dump(folder):
    os.makedirs(folder, exist_ok=True)
    obs, d = [o for o in H.OBJ.values() if o.type == "MESH"], {}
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
        out[n] = {o.name: [list(r) for r in o.matrix_world] for o in obs + [H.OBJ[x] for x in ("J1_Shoulder", "J2_Elbow", "TCP")]}
    sliders()
    np.savez(os.path.join(folder, "mesh.npz"), **d)
    json.dump(dict(poses=out, sliders=POSES, mesh={o.name: o.data.name for o in obs}, frame={o.name: H.GROUP[o.name] for o in obs}, screws=[(s["name"], s["into"], list(s["through"])) for s in M.T.screws], retain=M.T.retain), open(os.path.join(folder, "poses.json"), "w"))
    print("DUMP", len(obs), "parts", len(out), "poses")


#        seconds: theta1, theta2, z, grip, covers, explode
DEMO = [(0, 0, 0, 0, 0, 1, 0), (2, 40, 60, 0, 0, 1, 0), (2.8, 40, 60, -40, 0, 1, 0), (3.6, 40, 60, -40, 1, 1, 0), (4.4, 40, 60, 0, 1, 1, 0), (6.4, 85, -45, 0, 1, 1, 0), (7.2, 85, -45, -40, 1, 1, 0), (7.8, 85, -45, -40, 0, 1, 0), (8.6, 85, -45, 0, 0, 1, 0),
        (9.8, 0, 0, 0, 0, 1, 0), (10, 0, 0, 0, 0, 0, 0), (11, 0, 0, 0, 1, 0, 0), (12, 0, 0, 0, 0, 0, 0), (12.2, 0, 0, 0, 0, 1, 0), (13.4, 0, 0, 0, 0, 1, 1), (14.6, 0, 0, 0, 0, 1, 1), (16, 0, 0, 0, 0, 1, 0)]
WIDE, NEAR, APART = ((1000, -1500, 760), (215, 0, 290)), ((1080, -930, 420), (390, 0, 235)), ((2350, -3600, 1250), (240, 0, 570))
CAMERA = [(0, *WIDE), (8.6, *WIDE), (10, *NEAR), (12, *NEAR), (13.3, *APART), (14.6, *APART), (16, *WIDE)]


def demo(sc):
    sc.render.fps, sc.frame_start, sc.frame_end = 30, 1, 480
    c = H.OBJ["SCARA_CTRL"]
    for t, *vals in DEMO:
        for k, v in zip(SLIDERS, vals):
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
    for o in (c, cam, aim):
        for f in M.fcurves(o):
            for q in f.keyframe_points:
                q.handle_left_type = q.handle_right_type = "AUTO_CLAMPED"
                if "covers" in f.data_path:
                    q.interpolation = "CONSTANT"


def save(sc, path):
    H.stage_studio(sc)
    b = next(n for n in H.MAT["Studio_Backdrop"].node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Base Color"].default_value = (.22, .27, .33, 1)          # darker, so the white robot stands out
    demo(sc)
    sc["credit"] = "Own design for this project, in the general style of industrial SCARA robots."
    c = H.OBJ["Cam_Iso"]
    c.location, c.data.lens = Vector(WIDE[0]) * MM, 50
    H.look_at(c, WIDE[1])
    sc.camera = c
    sc.frame_set(1)
    sc.render.filepath = "//renders_robot/"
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
            if p["make"] == "make":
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
