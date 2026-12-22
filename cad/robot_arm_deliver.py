"""Pictures and video frames from the finished robot_arm.blend.

  Blender -b cad/robot_arm.blend --python cad/robot_arm_deliver.py -- stills a,b | frames 1-90 folder
"""
import json
import os
import sys

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "renders_arm")
MM = .001
O, sc = bpy.data.objects, bpy.context.scene
C = O["ARM_CTRL"]
#        camera, target, lens (minus = parallel view width in mm), sliders
HOME = dict(j2_deg=-12.0, j3_deg=45.0, j5_deg=40.0)
VIEWS = {
    "full_arm": ((1150, -1650, 720), (145, 0, 312), 56, HOME),
    "full_arm_back": ((-840, 900, 620), (130, 0, 305), 33, HOME),
    "side": ((130, -2600, 390), (180, 0, 390), -1500, {}),
    "top": ((180, 0, 2600), (180, 0, 0), -900, {}),
    "hand_open": ((840, -430, 300), (335, 5, 105), 62, HOME),
    "hand_pinch": ((-130, -560, 300), (300, 5, 125), 52, dict(HOME, grip=1.0)),
    "hand_motors": ((830, -430, 390), (330, 5, 215), 42, dict(HOME, covers=0, grip=.3)),
    "exploded": ((2100, -3100, 1150), (290, 0, 500), 66, dict(explode=1.0)),
    "section_shoulder": ((900, 30, 290), (0, 30, 290), -290, dict(cut=0.0)),
    "section_forearm": ((215, -900, 590), (215, 0, 590), -600, dict(cut=1.0)),
    "section_base": ((0, -900, 95), (0, 0, 95), -390, dict(cut=1.0)),
}
LABELS = {
    "section_shoulder": {"Motor lid": (0, 88, 325), "Flat gear motor": (0, 70, 290), "Coupling": (0, 43, 298), "Bearing 6002 (1 of 2)": (0, 23, 303), "Circlip": (0, 28, 299.5), "Shaft, 18 mm": (0, 0, 290), "Key, turns the arm": (0, 8, 299.5),
                         "Grub screw": (0, 0, 276), "Bearing 6002 (2 of 2)": (0, -23, 277), "End cap": (0, -33, 322), "Turning yoke": (0, 22, 250), "Upper arm": (0, 0, 325)},
    "section_forearm": {"Elbow block": (30, 0, 595), "Spindle, bolted to elbow": (64, 0, 585), "Bolted ring": (72.5, 0, 616), "Bearing 6004 (1 of 2)": (80, 0, 574), "Bearing 6004 (2 of 2)": (106, 0, 606), "Circlip": (112.5, 0, 577.5), "Coupling": (126, 0, 599),
                        "Motor plate": (142.5, 0, 565), "Gear motor, turns the forearm": (166, 0, 590), "Forearm tube": (215, 0, 624), "Wrist yoke": (293, 0, 620), "Wrist shaft": (360, 0, 590), "Wrist block": (360, 0, 556)},
    "section_base": {"Turning yoke": (45, 0, 169), "Spindle": (0, 0, 135), "Bolted ring": (42, 0, 150.5), "Bearing 6008 (1 of 2)": (27, 0, 141), "Bearing 6008 (2 of 2)": (-27, 0, 117), "Circlip": (-20.5, 0, 108), "Coupling": (10, 0, 85),
                     "Motor plate": (-52, 0, 74), "Gear motor, turns the arm": (0, 0, 48), "Base drum": (89, 0, 60), "Foot": (-104, 0, 7), "Drum screw": (89, 0, 20)},
    "hand_motors": {"Finger motors, 6x": "Motor_Index", "Motor clamp": "Motor_Clamp_Upper", "Control board": "Control_Board", "Tendon spool": "Spool_Ring_Drum", "Cable guide": "Cable_Guide", "Wrist adapter": "Wrist_Adapter", "Rubber fingertip": "Little_Fingertip",
                    "Finger joint pin": "Middle_1_Pin"},
}


def still(name):
    loc, tgt, lens, pose = VIEWS[name]
    pose = dict(pose)
    cut = pose.pop("cut", None)
    C.animation_data_clear()
    for q, v in dict(dict(j1_deg=0.0, j2_deg=0.0, j3_deg=0.0, j4_deg=0.0, j5_deg=0.0, grip=0.0, straight=0.0, covers=1, explode=0.0), **pose).items():
        C[q] = int(v) if q == "covers" else float(v)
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
    if cut is not None:
        sys.path.insert(0, HERE)
        import real_deliver_cut
        for o in sc.objects:                                # the covers slider would switch parts back on
            for f in list(o.animation_data.drivers) if o.animation_data else ():
                if f.data_path == "hide_render":
                    o.animation_data.drivers.remove(f)
            if o.name.startswith(("Tendon", "Return")):
                o.hide_render = True
        real_deliver_cut.cut_model(sc, (1, 0, 0) if cut == 0 else (0, -1, 0))
    d = (Vector(loc) - Vector(tgt)).length * MM
    if d < 1:                                                  # soft light beside the camera for close views
        li = bpy.data.lights.new("Cam_Light", "AREA")
        li.size, li.energy = d * .8, 3 * d * d
        lo = O.new("Cam_Light", li)
        sc.collection.objects.link(lo)
        lo.matrix_world = cam.matrix_world @ Matrix.Translation((-d * .35, d * .35, 0))
    r = sc.render
    r.resolution_x, r.resolution_y, r.resolution_percentage = 1920, 1080, 100
    r.image_settings.file_format = "PNG"
    r.filepath = os.path.join(OUT, name + ".png")
    sc.eevee.taa_render_samples = 64
    bpy.ops.render.render(write_still=True)
    dg, pts = bpy.context.evaluated_depsgraph_get(), {}
    for text, what in LABELS.get(name, {}).items():
        if isinstance(what, str):
            o = O[what].evaluated_get(dg)
            p = o.matrix_world @ (sum((Vector(c) for c in o.bound_box), Vector()) / 8)
        else:
            p = Vector(what) * MM
        v = world_to_camera_view(sc, cam, p)
        pts[text] = [v.x * 1920, (1 - v.y) * 1080]
    if pts:
        json.dump(pts, open(os.path.join(OUT, name + ".labels.json"), "w"))


def frames(span, folder):
    sc.camera = O["Cam_Video"]
    sc.eevee.taa_render_samples = 20
    r = sc.render
    r.resolution_x, r.resolution_y, r.image_settings.file_format = 1280, 720, "PNG"
    r.filepath = os.path.join(folder, "f_")
    sc.frame_start, sc.frame_end = map(int, span.split("-"))
    bpy.ops.render.render(animation=True)


a = sys.argv[sys.argv.index("--") + 1:]
os.makedirs(OUT, exist_ok=True)
if a[0] == "stills":
    for n in a[1].split(","):
        still(n)
else:
    frames(a[1], a[2])
