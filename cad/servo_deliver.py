"""Pictures and video frames from the finished scara_servo_hand.blend.

  Blender -b cad/scara_servo_hand.blend --python cad/servo_deliver.py -- stills a,b | frames 1-90 folder
"""
import json
import os
import sys

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "renders_servo")
MM = .001
O, sc = bpy.data.objects, bpy.context.scene
C = O["SCARA_CTRL"]
#        camera, target, lens (minus = parallel view width in mm), sliders
VIEWS = {
    "full_arm_isometric": ((1120, -1400, 820), (235, 0, 300), 52, {}),
    "front": ((200, -1800, 298), (200, 0, 298), -1180, {}),
    "top": ((200, 0, 1800), (200, 0, 0), -900, {}),
    "hand_open": ((1000, -330, 330), (452, -20, 200), 41, {}),
    "hand_pinch": ((1000, -250, 300), (458, -22, 240), 52, dict(grip=1)),
    "servos_cover_off": ((-60, -330, 350), (440, -28, 230), 46, dict(grip=.3, cover=0)),
    "adapter": ((640, -560, 520), (455, -20, 352), 58, dict(cover=0)),
    "exploded": ((760, -1700, 620), (270, 0, 330), 44, dict(explode=1)),
}
LABELS = {
    "servos_cover_off": {"Servo, index finger": "Index_Servo_Case", "Servo, middle finger": "Middle_Servo_Case", "Servo, ring finger": "Ring_Servo_Case", "Servo, little finger": "Little_Servo_Case", "Servo, thumb": "Thumb_Servo_Case",
                         "Servo horn": "Little_Horn", "Pull rod": "Little_Rod", "Finger bone 1": "Little_Seg1"},
    "adapter": {"16 mm shaft": (500, 0, 425), "Hand bracket, clamps the shaft": "Hand_Bracket", "4x M4 screws": "Bracket_Screw_3", "Wrist post, 44 mm": "Wrist_Post", "4x M3 screws up from inside the wrist": "Wrist_Screw_3", "Hand": "Hand_Base"},
}


def still(name):
    loc, tgt, lens, pose = VIEWS[name]
    C.animation_data_clear()
    for q, v in dict(dict(theta1_deg=0.0, theta2_deg=0.0, z_mm=0.0, grip=0.0, straight=0.0, cover=1, explode=0.0), **pose).items():
        C[q] = int(v) if q == "cover" else float(v)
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
    d = (Vector(loc) - Vector(tgt)).length * MM
    if d < .8:                                                  # soft light beside the camera for close views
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
