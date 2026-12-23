"""Pictures and video frames from the finished scara_robot.blend, and the two lists.

  Blender -b cad/scara_robot.blend --python cad/scara_robot_deliver.py -- stills a,b | frames 1-90 folder
  python cad/scara_robot_deliver.py          parts list and retention table
"""
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "renders_robot")
MM = .001
#        camera, target, lens (minus = parallel view width in mm), sliders
VIEWS = {
    "full_arm": ((1000, -1500, 760), (215, 0, 315), 52, dict(theta1_deg=-12.0, theta2_deg=35.0)),
    "full_arm_back": ((-560, -1480, 760), (190, 0, 300), 43, dict(theta1_deg=20.0, theta2_deg=-50.0)),
    "side": ((230, -2600, 330), (230, 0, 330), -1350, {}),
    "top": ((230, 0, 2600), (230, 0, 0), -1050, {}),
    "covers_off": ((1000, -1300, 760), (240, 0, 280), 50, dict(covers=0)),
    "gripper_open": ((680, -330, 190), (500, 0, 140), 48, {}),
    "gripper_closed": ((680, -330, 190), (500, 0, 140), 48, dict(grip=1.0)),
    "exploded": ((2350, -3600, 1250), (240, 0, 570), 58, dict(explode=1.0)),
    "section": ((230, -2600, 330), (230, 0, 330), -1350, dict(cut=1)),
}
LABELS = {
    "section": {"Shoulder motor": (0, 0, 92), "Gearbox": (0, 0, 148), "Coupling": (12, 0, 205), "Bearing 6002 (1 of 2)": (11, 0, 246), "Shoulder shaft": (0, 0, 265), "Bearing housing": (50, 0, 262), "Column": (-72, 0, 230), "Link 1, 300 mm": (150, 0, 310),
                "Swivel gland": (-10, 0, 466), "Cable duct": (0, 0, 432), "Elbow motor": (300, 0, 450), "Elbow bearing 6002": (311, 0, 350), "Link 2, 200 mm": (400, 0, 342), "Up-down motor": (440, 0, 372), "Lead screw": (440, 0, 425), "Bridge": (470, 0, 451),
                "Linear bearing": (511, 0, 342), "Shaft, 16 mm": (506, 0, 260), "Hood": (540, 0, 420), "Gripper": (500, 0, 188)},
    "gripper_open": {"Clamp on the shaft": (500, -18, 215), "Front plate": (520, -14, 160), "Jaw arm with gear": (530, -9, 141), "Side link": (548, 4, 157), "Jaw": (537, -9, 105), "Rubber pad": (468, -8, 100), "E-clip": (556, -4, 143)},
}


def lists():
    import scara_robot_parts as A
    t, rows = A.table(), {}
    for p in t.parts.values():
        r = rows.setdefault((p["bom"], p["size"], p["make"]), [0, p["why"], p["loc"]])
        r[0] += 1
    for s in t.screws:
        rows.setdefault((f"{s['kind'].capitalize()} screw", f"M{s['d']:g} x {s['len']:g}", "buy"), [0, s["why"], ""])[0] += 1
    with open(os.path.join(HERE, "scara_robot_parts_list.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Part", "Size (mm)", "Quantity", "Purpose", "Location", "Make or buy"])
        w.writerows([n, z, q, why, loc, m] for (n, z, m), (q, why, loc) in sorted(rows.items(), key=lambda x: (x[0][2], x[0][0], x[0][1])))
    with open(os.path.join(HERE, "scara_robot_retention.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Pin, shaft or bearing", "Supported by", "Stopped at end A by", "Stopped at end B by"])
        w.writerows(t.retain)
    print(len(rows), "list rows,", len(t.retain), "retention rows")


def still(name):
    from bpy_extras.object_utils import world_to_camera_view
    from mathutils import Vector
    loc, tgt, lens, pose = VIEWS[name]
    pose = dict(pose)
    cut = pose.pop("cut", None)
    C.animation_data_clear()
    for q, v in dict(dict(theta1_deg=0.0, theta2_deg=0.0, z_mm=0.0, grip=0.0, covers=1, explode=0.0), **pose).items():
        C[q] = v
    C.update_tag()
    cam = O.new("Cam_Still", bpy.data.cameras.new("Cam_Still"))
    sc.collection.objects.link(cam)
    cam.location = Vector(loc) * MM
    cam.rotation_euler = (0, 0, 0) if name == "top" else (Vector(tgt) * MM - cam.location).to_track_quat("-Z", "Y").to_euler()
    cam.data.type = "ORTHO" if lens < 0 else "PERSP"
    if lens < 0:
        cam.data.ortho_scale = -lens * MM
    else:
        cam.data.lens = lens
    cam.data.clip_start, cam.data.clip_end = .01, 20
    sc.camera = cam
    bpy.context.view_layer.update()
    if cut:
        sys.path.insert(0, HERE)
        import real_deliver_cut
        for o in sc.objects:
            for f in list(o.animation_data.drivers) if o.animation_data else ():
                if f.data_path == "hide_render":
                    o.animation_data.drivers.remove(f)
        real_deliver_cut.cut_model(sc, (0, -1, 0))
    r = sc.render
    r.resolution_x, r.resolution_y, r.resolution_percentage, r.image_settings.file_format = 1920, 1080, 100, "PNG"
    r.filepath = os.path.join(OUT, name + ".png")
    sc.eevee.taa_render_samples = 64
    bpy.ops.render.render(write_still=True)
    pts = {k: world_to_camera_view(sc, cam, Vector(p) * MM) for k, p in LABELS.get(name, {}).items()}
    if pts:
        json.dump({k: [v.x * 1920, (1 - v.y) * 1080] for k, v in pts.items()}, open(os.path.join(OUT, name + ".labels.json"), "w"))


def frames(span, folder):
    sc.camera = O["Cam_Video"]
    sc.eevee.taa_render_samples = 20
    r = sc.render
    r.resolution_x, r.resolution_y, r.image_settings.file_format = 1280, 720, "PNG"
    r.filepath = os.path.join(folder, "f_")
    sc.frame_start, sc.frame_end = map(int, span.split("-"))
    bpy.ops.render.render(animation=True)


if "--" not in sys.argv:
    lists()
else:
    import bpy
    O, sc = bpy.data.objects, bpy.context.scene
    C = O["SCARA_CTRL"]
    a = sys.argv[sys.argv.index("--") + 1:]
    os.makedirs(OUT, exist_ok=True)
    if a[0] == "stills":
        for n in a[1].split(","):
            still(n)
    else:
        frames(a[1], a[2])
