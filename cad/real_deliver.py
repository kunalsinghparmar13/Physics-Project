"""Pictures, video, GLB and STL files from the finished scara_real_hand.blend.

  Blender -b cad/scara_real_hand.blend --python cad/real_deliver.py -- stills a,b | frames 2-90 folder | glb | stl
"""
import json
import math
import os
import struct
import sys

import bmesh
import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
OUT = os.path.join(HERE, "renders_real")
MM = 0.001
O = bpy.data.objects
sc = bpy.context.scene
C = O["SCARA_CTRL"]
#        camera, target, lens (minus = parallel view width in mm), sliders
VIEWS = {
    "full_arm_isometric": ((1120, -1400, 820), (235, 0, 290), 52, {}),
    "front": ((200, -1800, 298), (200, 0, 298), -1180, {}),
    "top": ((200, 0, 1800), (200, 0, 0), -900, {}),
    "hand_full_skin": ((800, -330, 225), (447, 15, 158), 50, dict(skin_mode=0)),
    "hand_back_skin": ((120, 270, 225), (445, 25, 155), 50, dict(skin_mode=0, grip=.12)),
    "hand_pinch": ((830, -330, 235), (452, 8, 180), 58, dict(skin_mode=0, grip=1)),
    "hand_cutaway": ((860, -190, 285), (446, 18, 218), 32, dict(skin_mode=1, grip=.2)),
    "hand_mechanism": ((840, -260, 300), (446, 16, 236), 31, dict(grip=.3)),
    "section_shoulder": ((0, -900, 330), (0, 0, 330), -520, dict(cut=((0, -1, 0), (0, 0, 0)), near=(-62, 62, 186, 470))),
    "section_elbow": ((300, -900, 510), (300, 0, 510), -370, dict(cut=((0, -1, 0), (0, 0, 0)), near=(225, 352, 415, 606))),
    "section_finger_hinge": (None, None, -46, dict(straight=1, cut="Index_2")),
    "exploded_finger_hinge": ((655, -150, 112), (449, -5, 88), 54, dict(explode_joint=1, only="Index")),
    "exploded_full": ((1500, -1900, 1150), (240, 0, 555), 43, dict(explode=1)),
}
#        text: object name, or a point (x, y, z); for the finger section (y, z) from the hinge
LABELS = {
    "section_shoulder": {"M6 screw + end washer": (9, 0, 456.5), "Link 1": (48, 0, 440), "Spacer, touches inner ring only": (8.8, 0, 422.5), "Bolted ring holds the outer ring": (24, 0, 421.8),
                         "Upper bearing 6002": (11.8, 0, 415.5), "Shaft 16, stepped to 15": (0, 0, 396), "Bearing housing": (28, 0, 395), "Lower bearing 6002": (-11.8, 0, 375.5),
                         "Circlip DIN 471": (-8.6, 0, 370.4), "Clamp coupling": (-11.5, 0, 342), "Motor plate": (-28, 0, 304), "Planetary gearbox": (18, 0, 278), "NEMA 23 motor": (0, 0, 220), "Column": (-43, 0, 260)},
    "section_elbow": {"NEMA 17 motor": (300, 0, 580), "Planetary gearbox": (300, 0, 545), "Clamp coupling": (290.5, 0, 513), "Circlip DIN 471, inner ring": (308.4, 0, 484.6), "Circlip DIN 472, outer ring": (284.6, 0, 484.7),
                      "Upper bearing 6002": (311.8, 0, 479.5), "4 mm spacer": (291.3, 0, 473), "Lower bearing 6002": (288.2, 0, 466.5), "Lip in link 2": (314.8, 0, 461), "Spacer, inner ring only": (308.8, 0, 458),
                      "Link 2": (340, 0, 472), "Link 1": (245, 0, 440), "Elbow shaft, fixed to link 1": (300, 0, 445), "End washer + M6 screw": (290, 0, 423.5)},
    "section_finger_hinge": {"Hinge pin, 3 mm": (0, 0), "Pin head stops this end": (-5.1, 1.2), "E-clip DIN 6799 stops this end": (5.05, 2.2), "Bearing 683ZZ": (-1.6, 2.7), "Second bearing 683ZZ": (1.6, -2.7),
                             "Bone 1 ends in a tongue": (0, 9), "Bone 2 is a fork": (-4.0, -3), "Bone 2": (0, -8.8)},
    "exploded_finger_hinge": {"Bone 1 with tongue": "Index_1_Bone", "Bearing 683ZZ (1 of 2)": "Index_2_Bearing_1", "Bearing 683ZZ (2 of 2)": "Index_2_Bearing_2", "Hinge pin with head": "Index_2_Pin",
                              "E-clip DIN 6799-2.3": "Index_2_Clip", "Bone 2 with fork": "Index_2_Bone", "Bone 3, fingertip": "Index_3_Bone"},
    "hand_mechanism": {"Shaft clamp bracket": "Forearm_Bracket", "Gear motors N20 behind, 6x": "Motor_Clamp_Upper", "Tendon spools": "Spool_Middle_Drum", "Cable guide": "Cable_Guide", "Wrist adapter": "Wrist_Adapter",
                       "Guide pulley": "Little_Pulley", "Thumb rotation pulley": "Thumb_Base_Block", "Hinge pin": "Middle_1_Pin", "Red cord bends the finger": "Little_Flexor_Anchor", "Blue elastic cord opens it": "Thumb_Return_Anchor"},
}


def sliders(**k):
    base = dict(theta1_deg=0.0, theta2_deg=0.0, z_mm=0.0, grip=0.0, skin_mode=2, explode=0.0, explode_joint=0.0, straight=0.0)
    base.update({q: v for q, v in k.items() if q in base})
    for q, v in base.items():
        C[q] = type(base[q])(v)
    C.update_tag()
    bpy.context.view_layer.update()


def cut_model(normal, at, near=None):
    """Slice the solids with a plane and close the cut faces (works on throw-away copies)."""
    no, co = Vector(normal), Vector(at) * MM
    paint = {}
    for key, rgb in {"Bearing_": (0, .25, .30), "LM16": (0, .25, .30), "_Pin": (.13, .16, .24), "Shaft": (.13, .16, .24), "Housing": (.34, .35, .37), "Coupling": (.30, .19, .36), "Gearbox": (.24, .25, .27),
                     "Plate": (.20, .30, .20), "Spacer": (.60, .30, .03), "Circlip": (.55, .02, .02), "Clip": (.55, .02, .02), "Retaining_Ring": (.20, .30, .20), "Washer": (.20, .30, .20), "Standoff": (.24, .25, .27)}.items():
        m = paint[key] = bpy.data.materials.new("Section_" + key)
        m.use_nodes = True
        b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Base Color"].default_value, b.inputs["Roughness"].default_value = (*rgb, 1), .65
    for o in list(sc.objects):
        if o.type != "MESH" or o.name.startswith(("Skin", "Nail", "Tendon", "Return", "Backdrop")):
            continue
        bb = [o.matrix_world @ Vector(c) for c in o.bound_box]
        d = [(p - co).dot(no) for p in bb]
        if near and not (max(p.x for p in bb) > near[0] * MM and min(p.x for p in bb) < near[1] * MM and max(p.z for p in bb) > near[2] * MM and min(p.z for p in bb) < near[3] * MM):
            o.hide_render = True
            continue
        if min(d) > 0:
            o.hide_render = True
            continue
        me = o.data.copy()
        if max(d) > 0:
            bm = bmesh.new()
            bm.from_mesh(me)
            inv = o.matrix_world.inverted()
            g = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=inv @ co, plane_no=(inv.to_3x3() @ no).normalized(), clear_outer=True, dist=1e-7)
            e = [x for x in g["geom_cut"] if isinstance(x, bmesh.types.BMEdge)]
            if e:
                for f in bmesh.ops.triangle_fill(bm, use_beauty=True, edges=e)["geom"]:
                    if isinstance(f, bmesh.types.BMFace):
                        f.smooth = False
            bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
            bm.to_mesh(me)
            bm.free()
        key = "Housing" if "Housing" in o.name else next((k for k in paint if k in o.name and not o.name.startswith("Link")), None)
        if key and "Screw" not in o.name:
            me.materials[0] = paint[key]
        o.modifiers.clear()
        o.data = me


def still(name):
    loc, tgt, lens, pose = VIEWS[name]
    pose = dict(pose)
    cut, near, only = pose.pop("cut", None), pose.pop("near", None), pose.pop("only", None)
    sliders(**pose)
    cam = bpy.data.objects.new("Cam_Still", bpy.data.cameras.new("Cam_Still"))
    sc.collection.objects.link(cam)
    hinge = None
    if cut == "Index_2":
        m = O["Index_2"].matrix_world
        hinge = Matrix.Translation(m.translation) @ m.to_3x3().normalized().to_4x4()
        cut = (tuple(hinge.col[0][:3]), tuple(hinge.translation / MM))
        cam.matrix_world = hinge @ Matrix(((0, 0, 1, .3), (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
    else:
        cam.location = Vector(loc) * MM
        cam.rotation_euler = (Vector(tgt) * MM - cam.location).to_track_quat("-Z", "Y").to_euler() if name != "top" else (0, 0, 0)
    if cut:
        cut_model(*cut, near)
        if hinge:
            for o in sc.objects:
                if o.type == "MESH" and not o.name.startswith(("Index", "Backdrop")):
                    o.hide_render = True
    if only or cut:
        for o in sc.objects:                               # cords are switched by drivers, which would undo hiding them here
            if o.name.startswith(("Tendon", "Return")):
                o.animation_data_clear()
                o.hide_render = True
    if only:
        for o in sc.objects:
            if o.type == "MESH" and not o.name.startswith((only, "Backdrop")):
                o.hide_render = True
    cam.data.type = "ORTHO" if lens < 0 else "PERSP"
    if lens < 0:
        cam.data.ortho_scale = -lens * MM
    else:
        cam.data.lens = lens
    cam.data.clip_start, cam.data.clip_end = .01, 20
    sc.camera = cam
    bpy.context.view_layer.update()
    if hinge or cut or (Vector(loc) - Vector(tgt)).length < 600:               # soft light beside the camera for close views
        d = .3 if hinge else (Vector(loc) - Vector(tgt)).length * MM
        li = bpy.data.lights.new("Cam_Light", "AREA")
        li.size, li.energy = d * .8, (5 if not cut else 2.2) * d * d
        lo = bpy.data.objects.new("Cam_Light", li)
        sc.collection.objects.link(lo)
        lo.matrix_world = cam.matrix_world @ Matrix.Translation((-d * .35, d * .35, 0))
    r = sc.render
    r.resolution_x, r.resolution_y, r.resolution_percentage = 1920, 1080, 100
    r.image_settings.file_format = "PNG"
    r.filepath = os.path.join(OUT, name + ".png")
    sc.eevee.taa_render_samples = 64
    bpy.ops.render.render(write_still=True)
    pts = {}
    dg = bpy.context.evaluated_depsgraph_get()
    for text, what in LABELS.get(name, {}).items():
        if isinstance(what, str):
            o = O[what].evaluated_get(dg)
            p = o.matrix_world @ (sum((Vector(c) for c in o.bound_box), Vector()) / 8)
        elif len(what) == 2:
            p = hinge @ (Vector((0, *what)) * MM)
        else:
            p = Vector(what) * MM
        v = world_to_camera_view(sc, cam, p)
        pts[text] = [v.x * 1920, (1 - v.y) * 1080]
    if pts:
        json.dump(pts, open(os.path.join(OUT, name + ".labels.json"), "w"))


def frames(span, folder):
    a, b = map(int, span.split("-"))
    sc.camera = O["Cam_Video"]
    sc.eevee.taa_render_samples = 20
    r = sc.render
    r.resolution_x, r.resolution_y = 1280, 720
    r.image_settings.file_format = "PNG"
    r.filepath = os.path.join(folder, "f_")
    sc.frame_start, sc.frame_end = a, b
    bpy.ops.render.render(animation=True)


def bake(name="Skin", size=2048):
    """Skin colour, roughness and relief as pictures, so other programs can show them."""
    o = O[name]
    sliders(skin_mode=0)
    for q in [f for f in o.animation_data.drivers]:
        o.animation_data.drivers.remove(q)
    o.hide_render = o.hide_viewport = False
    o.modifiers["Skin_Thickness"].show_render = False
    m = o.data.materials[0]
    nt = m.node_tree
    b = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    out = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")
    sc.render.engine = "CYCLES"
    sc.cycles.samples, sc.cycles.device = 4, "CPU"
    sc.render.bake.margin = 12
    for q in bpy.context.selected_objects:
        q.select_set(False)
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    tex = nt.nodes.new("ShaderNodeTexImage")
    nt.nodes.active = tex
    em = nt.nodes.new("ShaderNodeEmission")
    img = {}
    for kind in ("color", "roughness", "normal"):
        i = img[kind] = bpy.data.images.new("Skin_" + kind, size, size)
        i.colorspace_settings.name = "sRGB" if kind == "color" else "Non-Color"
        tex.image = i
        if kind == "color":
            nt.links.new(b.inputs["Base Color"].links[0].from_socket, em.inputs[0])
            nt.links.new(em.outputs[0], out.inputs[0])
            bpy.ops.object.bake(type="EMIT")
            nt.links.new(b.outputs[0], out.inputs[0])
        else:
            bpy.ops.object.bake(type=kind.upper())
        i.pack()
        a = np.empty(size * size * 4, np.float32)
        i.pixels.foreach_get(a)
        print("BAKED", kind, a.reshape(-1, 4)[:, :3].mean(0).round(3), "spread", a.reshape(-1, 4)[:, :3].std(0).round(3))
    n = bpy.data.materials.new("Skin_Baked")
    n.use_nodes = True
    t = n.node_tree
    p = next(x for x in t.nodes if x.type == "BSDF_PRINCIPLED")
    for kind, sock in (("color", "Base Color"), ("roughness", "Roughness"), ("normal", "Normal")):
        x = t.nodes.new("ShaderNodeTexImage")
        x.image = img[kind]
        if kind == "normal":
            nm = t.nodes.new("ShaderNodeNormalMap")
            t.links.new(x.outputs[0], nm.inputs["Color"])
            t.links.new(nm.outputs[0], p.inputs[sock])
        else:
            t.links.new(x.outputs[0], p.inputs[sock])
    for i in range(len(o.data.materials)):
        o.data.materials[i] = n


def glb():
    """Arm and hand motion of the demo as keyframes, cords as shape keys, skin with baked textures."""
    bake()
    act = C.animation_data.action
    bags = [b for l in act.layers for s in l.strips for b in s.channelbags]
    for b in bags:
        for f in list(b.fcurves):
            if "skin_mode" in f.data_path or "explode" in f.data_path:
                b.fcurves.remove(f)
    C["skin_mode"], C["explode_joint"] = 0, 0.0
    joints = [o for o in sc.objects if o.type == "EMPTY" and o.animation_data and o.animation_data.drivers and o != C]
    cords = [o for o in sc.objects if o.type == "MESH" and o.data.shape_keys]
    span = list(range(2, 151, 2)) + [150]
    log = {o: [] for o in joints}
    val = {o: [] for o in cords}
    rig, moves = O["Skin_Rig"], []
    for f in span:
        sc.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        moves.append({b.name: b.matrix.copy() for b in rig.evaluated_get(dg).pose.bones})
        for o in joints:
            log[o].append((o.location.copy(), o.rotation_euler.copy()))
        for o in cords:
            val[o].append([k.value for k in o.data.shape_keys.key_blocks[1:]])
    print("GRIP BAKE", [round(math.degrees(v[1][1]), 1) for v in log[O["Index_1"]]][::12])
    for b in rig.pose.bones:                                          # the skin's bones get their own keyframes
        for c in list(b.constraints):
            b.constraints.remove(c)
        b.rotation_mode = "QUATERNION"
        last = None
        for f, m in zip(span, moves):
            loc, rot, _ = (b.bone.matrix_local.inverted() @ m[b.name]).decompose()      # bones have no parents
            if last and last.dot(rot) < 0:
                rot.negate()
            last = rot.copy()
            b.location, b.rotation_quaternion = loc, rot
            b.keyframe_insert("location", frame=f)
            b.keyframe_insert("rotation_quaternion", frame=f)
    for o, v in log.items():
        o.animation_data_clear()
        o.delta_location = (0, 0, 0)
        for f, (loc, rot) in zip(span, v):
            o.location, o.rotation_euler = loc, rot
            o.keyframe_insert("location" if o.name == "J3_Quill" else "rotation_euler", frame=f)
    for o, v in val.items():
        o.data.shape_keys.animation_data_clear()
        for i, k in enumerate(o.data.shape_keys.key_blocks[1:]):
            for f, row in zip(span, v):
                k.value = row[i]
                k.keyframe_insert("value", frame=f)
    for o in sc.objects:
        if o.type == "MESH" and o.animation_data:
            o.animation_data_clear()
            o.delta_location = (0, 0, 0)
            o.hide_viewport = o.hide_render = o.name == "Skin_Cutaway"
    sc.frame_start, sc.frame_end = 2, 150
    sc.frame_set(2)
    O["Skin_Rig"].hide_set(False)
    for o in bpy.context.selected_objects:
        o.select_set(False)
    studio = set(bpy.data.collections["Studio"].objects)
    for o in sc.objects:
        if o not in studio and o.name != "Skin_Cutaway" and o != C and not o.hide_viewport:
            o.select_set(True)
    bpy.ops.export_scene.gltf(filepath=os.path.join(HERE, "scara_real_hand.glb"), use_selection=True, export_format="GLB", export_apply=False, export_animations=True,
                              export_animation_mode="SCENE", export_anim_scene_split_object=False, export_morph_normal=False, export_image_format="JPEG", export_jpeg_quality=88, export_frame_step=2, export_optimize_animation_size=True)


def stl():
    import real_hand as R
    import real_parts as P
    folder = os.path.join(HERE, "stl_real")
    os.makedirs(folder, exist_ok=True)
    t, n = R.add_to(P.table()), 0
    skip = ("_Pin", "Shaft", "Rod", "Washer", "Spacer", "_Key", "Crimp")            # turned metal parts
    seen = set()
    for name, p in t.parts.items():
        if p["make"] != "make" or any(s in name for s in skip):
            continue
        key = (p["bom"], p["size"]) if p["bom"] in ("Tendon spool", "Guide pulley, bronze") else name
        if key in seen:
            continue
        seen.add(key)
        me = O[name].data
        me.calc_loop_triangles()
        with open(os.path.join(folder, name + ".stl"), "wb") as f:
            f.write(b"SCARA real hand part, units mm".ljust(80, b" ") + struct.pack("<I", len(me.loop_triangles)))
            for q in me.loop_triangles:
                f.write(struct.pack("<3f", *q.normal) + b"".join(struct.pack("<3f", *(me.vertices[v].co / MM)) for v in q.vertices) + b"\0\0")
        n += 1
    print("STL files", n)


if __name__ == "__main__":
    a = sys.argv[sys.argv.index("--") + 1:]
    os.makedirs(OUT, exist_ok=True)
    if a[0] == "stills":
        C.animation_data.action = None                     # sliders are set by hand for stills
        for v in a[1].split(","):
            still(v)
    elif a[0] == "frames":
        frames(a[1], a[2])
    elif a[0] == "glb":
        glb()
    else:
        stl()
