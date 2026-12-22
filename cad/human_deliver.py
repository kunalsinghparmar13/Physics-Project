"""Everything build_scara_human.py saves: checks, STLs, renders, .blend, .glb, video.
Options pick one job so that several can run side by side:
  --only checks | files | stills:a,b | frames:first-last:folder"""
import json
import math
import os

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "renders_human")
MM = 0.001
#            seconds, theta1, theta2, z, grip, skin, cover
ANIMATION = [(0.0, 0, 0, 0, 0, 1, 1), (1.6, 40, 50, 0, 0, 1, 1), (2.5, 40, 50, -40, 0, 1, 1), (3.5, 40, 50, -40, 1, 1, 1),
             (4.4, 40, 50, 0, 1, 1, 1), (6.4, -30, 80, 0, 1, 1, 1), (7.3, -30, 80, 0, 0, 1, 1), (8.0, -30, 80, 0, 0, 1, 1),
             (8.8, -30, 80, 0, 0, 0, 0.12), (9.8, -30, 80, 0, 1, 0, 0.12), (10.8, -30, 80, 0, 0, 0, 0.12), (11.6, -30, 80, 0, 0, 1, 1), (12.0, -30, 80, 0, 0, 1, 1)]
KEYS = ("theta1_deg", "theta2_deg", "z_mm", "grip", "skin", "cover")
# name: (camera position, target, lens or -ortho width, pose)
VIEWS = {
    "front": ((200, -1500, 245), (200, 0, 245), -960, {}),
    "top": ((200, 0, 1500), (200, 0, 0), -900, {}),
    "isometric": ((1080, -1200, 860), (225, 0, 215), 58, dict(t1=-20, t2=50)),
    "hand_open": ((830, -400, 235), (460, 0, 150), 62, {}),
    "hand_pinch": ((830, -400, 235), (466, -2, 158), 66, dict(grip=1)),
    "hand_back": ((150, 235, 235), (452, 16, 146), 39, dict(grip=0.15)),
    "hand_see_through": ((830, -400, 235), (460, 0, 160), 58, dict(skin=0.2, cover=0.12)),
    "hand_mechanism": ((830, -400, 260), (462, 4, 183), 45, dict(skin=0, cover=0.12, grip=0.35)),
    "arm_inside": ((900, -1150, 560), (215, 0, 235), 52, dict(skin=0, cover=0.12)),
    "joint_close_up": ((590, -190, 165), (443, -8, 108), 85, dict(skin=0, grip=0.45)),
    "servo_pack": ((760, -230, 330), (455, 25, 262), 85, dict(skin=0, cover=0.1)),
}
LABELS = {
    "arm_inside": {"Shoulder motor (NEMA 17)": "J1_Motor", "Planetary gearbox": "J1_Gearbox", "Shoulder bearings, 2x": "J1_Bearings", "Elbow motor + gearbox": "J2_Motor",
                   "Elbow bearings in link 2": "J2_Bearings", "Lead screw (up / down)": "Lead_Screw", "Z motor (NEMA 11)": "Z_Motor", "Linear bearing LM16UU": "Linear_Bearing",
                   "6 servos pull the tendons": "Servo_Middle", "Link 1, 300 mm": "Link_1", "Link 2, 200 mm": "Link_2", "Base bolts M8": ("Base_Bolts", "first")},
    "hand_mechanism": {"Servos": "Servo_Index", "Tendon spools": "Spool_Middle", "Wrist plate": "Wrist", "Thumb turn pulley": ("Thumb_Base", "top"), "Hinge pin with head": ("Index_1_Pin", "front"),
                       "Bearings inside each joint": "Middle_1_Bearings", "Rubber fingertip pad": "Index_Pad", "Red tendon bends, white opens": ("Tendon_Little_Flexor", "end"), "Palm": "Palm"},
}


def aim(M, sc, name):
    loc, tgt, lens, pose = VIEWS[name]
    H = M.H
    cam = H.OBJ["Cam_Hand"]
    cam.location = Vector(loc) * MM
    H.look_at(cam, tgt)
    if name == "top":
        cam.rotation_euler = (0, 0, 0)
    cam.data.type = "ORTHO" if lens < 0 else "PERSP"
    if lens < 0:
        cam.data.ortho_scale = -lens * MM
    else:
        cam.data.lens = lens
    sc.camera = cam
    M.show(**pose)


def still(M, sc, name):
    aim(M, sc, name)
    r = sc.render
    r.resolution_x, r.resolution_y, r.resolution_percentage = 1920, 1080, 100
    r.image_settings.file_format = "PNG"
    r.filepath = os.path.join(OUT, name + ".png")
    bpy.ops.render.render(write_still=True)
    if name in LABELS:                                        # where each named part is in the picture
        dg = bpy.context.evaluated_depsgraph_get()
        pts = {}
        for text, part in LABELS[name].items():
            part, where = part if isinstance(part, tuple) else (part, "")
            o = M.H.OBJ[part].evaluated_get(dg)
            me = o.to_mesh()
            a = np.empty(len(me.vertices) * 3, np.float32)
            me.vertices.foreach_get("co", a)
            a = a.reshape(-1, 3)
            mid = (a.max(0) + a.min(0)) / 2
            mid = {"end": a[50:60].mean(0), "first": a[a[:, 2].argmax()], "top": np.array([mid[0], mid[1], a[:, 2].max()]),
                   "front": np.array([mid[0], a[:, 1].min(), mid[2]])}.get(where, mid)
            c = o.matrix_world @ Vector(mid.tolist())
            v = world_to_camera_view(sc, sc.camera, c)
            pts[text] = [v.x * 1920, (1 - v.y) * 1080]
            o.to_mesh_clear()
        json.dump(pts, open(os.path.join(OUT, name + ".labels.json"), "w"))


def animate(sc, M):
    sc.render.fps, sc.frame_start, sc.frame_end = 30, 1, 360
    c = M.H.OBJ["SCARA_CTRL"]
    for t, *vals in ANIMATION:
        for k, v in zip(KEYS, vals):
            c[k] = float(v)
            c.keyframe_insert(f'["{k}"]', frame=max(1, round(t * 30)))
    c.animation_data.action.name = "Demo"
    sc.frame_set(1)


def soft_checks(M):
    """Skin and tendon checks that the rigid-part checks do not cover."""
    H, rows = M.H, []
    parts = [n for n in H.GROUP if n[:4] in ("Inde", "Midd", "Ring", "Litt", "Thum", "Palm") and n != "Palm_Screws"]
    far, out, long = 0, 0, {"part": "none", "grip": "any"}
    dirs = [Vector((x, y, z)).normalized() for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1) if (x, y, z) != (0, 0, 0)]
    for g in (0, 0.25, 0.5, 0.75, 1):
        M.show(grip=g)
        dg = bpy.context.evaluated_depsgraph_get()
        o = H.OBJ["Human_Skin"].evaluated_get(dg)
        me = o.to_mesh()
        a = np.empty(len(me.vertices) * 3, np.float32)
        me.vertices.foreach_get("co", a)
        a = (a.reshape(-1, 3) @ np.array(o.matrix_world)[:3, :3].T + np.array(o.matrix_world)[:3, 3]) / MM
        tcp = np.array(H.pos("TCP"))
        far = max(far, float(np.hypot(*(a - tcp)[:, :2].T).max()))
        tree = BVHTree.FromPolygons(a.tolist(), [tuple(p.vertices) for p in me.polygons])
        o.to_mesh_clear()
        for n in parts:
            for v in H.world_verts(n)[::7]:
                # hidden means: in every direction, the eye meets skin before this point
                if v.z < 229 and any(tree.ray_cast(v, d)[0] is None for d in dirs):
                    gap = tree.find_nearest(v)[3]
                    if gap > out:
                        out, long = gap, {"part": n, "grip": g}
    rows.append(("S1", "Skin reach from tool axis, 5 grips", "up to 110 mm", f"{far:.2f}", "PASS" if far <= 110 else "FAIL"))
    rows.append(("S2", f"Mechanism showing through skin ({long.get('part')}, grip {long.get('grip')})", "up to 0.5 mm", f"{out:.2f}", "PASS" if out <= 0.5 else "FAIL"))
    bad = M.refresh_drivers()
    rows.append(("S3", "Slider links working", "all", "all" if not bad else str(bad), "PASS" if not bad else "FAIL"))
    M.show()
    return rows


def run(M, sc, argv):
    H = M.H
    os.makedirs(OUT, exist_ok=True)
    only = argv[argv.index("--only") + 1] if "--only" in argv else ""
    if not only or only == "checks":
        rows, notes = H.run_checks()
        soft = soft_checks(M)
        for r in soft:
            print("  ".join(str(c) for c in r))
        json.dump({"rows": rows + soft, "notes": notes}, open(os.path.join(HERE, "human_checks.json"), "w"), indent=1)
    if only.startswith("stills:"):
        for n in only[7:].split(","):
            still(M, sc, n)
    elif not only:
        for n in VIEWS:
            still(M, sc, n)
    if only.startswith("frames:"):
        _, span, folder = only.split(":")
        a, b = map(int, span.split("-"))
        animate(sc, M)
        sc.camera = H.OBJ["Cam_Video"]
        H.OBJ["Cam_Video"].location = Vector((980, -1120, 640)) * MM
        H.look_at(H.OBJ["Cam_Video"], (215, 20, 215))
        sc.eevee.taa_render_samples = 24
        r = sc.render
        r.resolution_x, r.resolution_y = 1280, 720
        r.image_settings.file_format = "PNG"
        r.filepath = os.path.join(folder, "f_")
        sc.frame_start, sc.frame_end = a, b
        bpy.ops.render.render(animation=True)
    if not only or only == "files":
        save_files(M, sc)


def save_files(M, sc):
    H = M.H
    stl = os.path.join(HERE, "stl_human")
    os.makedirs(stl, exist_ok=True)
    made = {p["name"] for p in M.P.table() if p["make"] == "make"}
    for n in H.GROUP:                                              # parts you make; bought parts are not printed
        if n in made or (n[:4] in ("Inde", "Midd", "Ring", "Litt", "Thum") and not n.endswith(("_Bearings", "_Clip", "_Pin"))) or n == "Palm":
            H.write_stl(H.OBJ[n], os.path.join(stl, n + ".stl"))
    M.show()
    animate(sc, M)
    aim(M, sc, "isometric")
    sc.frame_set(1)
    if bpy.app.background and not bpy.data.filepath:
        for other in [x for x in bpy.data.scenes if x != sc]:
            for ob in list(other.objects):
                bpy.data.objects.remove(ob)
            bpy.data.scenes.remove(other)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                sp = area.spaces[0]
                sp.shading.type, sp.clip_start = "MATERIAL", 0.005
                sp.overlay.show_extras = sp.overlay.show_bones = False
                sp.region_3d.view_perspective = "CAMERA"
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.view_layer.objects.active = H.OBJ["SCARA_CTRL"]
    H.OBJ["SCARA_CTRL"].select_set(True)
    sc.render.filepath = "//renders_human/"
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "scara_human.blend"), compress=True)
    H.OBJ["Soft_Rig"].hide_set(False)
    for n in ["Human_Skin"] + [f"{d}_Nail" for d in M.digits()]:   # GLB always has the skin on
        H.OBJ[n].animation_data_clear()
        H.OBJ[n].hide_viewport = H.OBJ[n].hide_render = False
    H.export_glb(sc, os.path.join(HERE, "scara_human.glb"))
