# cad/build_blender.py -- owner: Member 4 (CAD and Integration Lead, "Glue")
"""Builds the SCARA arm CAD model in Blender, checks its reach and renders it.

Run from the repo root (no Blender GUI needed):
    /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup \
        --python cad/build_blender.py
    # Windows / Linux: blender -b --factory-startup --python cad/build_blender.py

Outputs (in cad/):
    scara_arm.blend          rigged model: rotate empties J1 / J2 about Z, set Tip["grip"] 0..1
    scara_arm.stl            mesh of the assembly at theta1 = theta2 = 0 (mm)
    reach_check.json         measured tip reach vs config
    renders/*.png            front, top, isometric, workspace and pose renders

Units: 1 Blender unit = 1 mm (scene unit scale 0.001), so lengths read directly in mm.
"""
import json
import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dimensions as D  # noqa: E402

RENDER_DIR = os.path.join(HERE, "renders")
os.makedirs(RENDER_DIR, exist_ok=True)


# ----------------------------------------------------------------------------- scene
def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.unit_settings.system = "METRIC"
    s.unit_settings.scale_length = 0.001
    s.unit_settings.length_unit = "MILLIMETERS"
    return s


def material(name, rgb, metallic=0.0, rough=0.45):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*[c / 255 for c in rgb], 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = rough
    m.diffuse_color = (*[c / 255 for c in rgb], 1.0)
    return m


def new_object(name, bm, mat=None, parent=None, loc=(0, 0, 0)):
    me = bpy.data.meshes.new(name)
    bm.normal_update()
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = False
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    if mat:
        ob.data.materials.append(mat)
    if parent:
        ob.parent = parent
    ob.location = loc
    return ob


def empty(name, parent=None, loc=(0, 0, 0), size=40):
    ob = bpy.data.objects.new(name, None)
    ob.empty_display_type = "ARROWS"
    ob.empty_display_size = size
    bpy.context.scene.collection.objects.link(ob)
    ob.parent = parent
    ob.location = loc
    return ob


# ----------------------------------------------------------------------------- shapes
def bm_box(sx, sy, sz, cx=0.0, cy=0.0, z0=0.0):
    """Box sx * sy * sz with its bottom face at z0, centred on (cx, cy)."""
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
    bmesh.ops.translate(bm, vec=(cx, cy, z0 + sz / 2), verts=bm.verts)
    return bm


def bm_cyl(d, h, cx=0.0, cy=0.0, z0=0.0, seg=64, bm=None):
    """Vertical cylinder of diameter d and height h, bottom at z0."""
    bm = bm or bmesh.new()
    geom = bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=seg,
                                 radius1=d / 2, radius2=d / 2, depth=h)
    bmesh.ops.translate(bm, vec=(cx, cy, z0 + h / 2), verts=geom["verts"])
    return bm


def bm_stadium(length, width, thick, hole_d, seg=40):
    """Flat link: round ends centred on (0,0) and (length,0). hole_d is cut later
    by punch_holes(), so the link mesh stays a simple closed solid here."""
    r, rh = width / 2, hole_d / 2
    bm = bmesh.new()

    def ring(points, z):
        return [bm.verts.new((x, y, z)) for x, y in points]

    outer = []
    for i in range(seg + 1):                       # right end, -90..+90 deg
        a = -math.pi / 2 + math.pi * i / seg
        outer.append((length + r * math.cos(a), r * math.sin(a)))
    for i in range(seg + 1):                       # left end, +90..+270 deg
        a = math.pi / 2 + math.pi * i / seg
        outer.append((r * math.cos(a), r * math.sin(a)))

    # Solid outline plate; the pin holes are cut afterwards by punch_holes().
    bot = ring(outer, 0.0)
    top = ring(outer, thick)
    bm.faces.new(list(reversed(bot)))
    bm.faces.new(top)
    n = len(outer)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((bot[i], bot[j], top[j], top[i]))
    return bm


def punch_holes(ob, holes, depth):
    """Cut vertical holes [(x, y, d), ...] through ob with an exact boolean and
    bake the result into the mesh."""
    cutters = []
    for k, (x, y, d) in enumerate(holes):
        c = new_object(f"_cut{k}", bm_cyl(d, depth + 4, x, y, -2, seg=48))
        c.parent = ob.parent
        c.matrix_parent_inverse = Matrix.Identity(4)
        c.location = ob.location
        mod = ob.modifiers.new(f"hole{k}", "BOOLEAN")
        mod.operation = "DIFFERENCE"
        mod.object = c
        try:
            mod.solver = "EXACT"
        except TypeError:
            pass
        cutters.append(c)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    baked = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    old = ob.data
    ob.modifiers.clear()
    ob.data = baked
    bpy.data.meshes.remove(old)
    for c in cutters:
        bpy.data.objects.remove(c)


# ----------------------------------------------------------------------------- model
def build():
    mats = {
        "base": material("Base (anodised grey)", (70, 74, 80), 0.3, 0.5),
        "column": material("Column (aluminium)", (175, 180, 188), 0.8, 0.3),
        "link1": material("Link 1 (blue)", (40, 90, 200), 0.1, 0.4),
        "link2": material("Link 2 (orange)", (230, 120, 30), 0.1, 0.4),
        "steel": material("Steel pins", (200, 200, 205), 1.0, 0.25),
        "grip": material("Gripper (dark)", (45, 45, 50), 0.2, 0.5),
        "jaw": material("Jaws (green)", (0, 160, 0), 0.1, 0.45),
    }

    # Base plate with 4 bolt holes, column and bearing hub (fixed parts)
    base = new_object("Base_Plate", bm_box(D.BASE_W, D.BASE_W, D.BASE_T), mats["base"])
    o = D.BASE_BOLT_OFFSET
    punch_holes(base, [(sx * o, sy * o, D.BASE_BOLT_D) for sx in (-1, 1) for sy in (-1, 1)],
                D.BASE_T)
    new_object("Column", bm_cyl(D.COLUMN_D, D.COLUMN_TOP - D.BASE_T, z0=D.BASE_T),
               mats["column"])
    new_object("Bearing_Hub", bm_cyl(D.HUB_D, D.HUB_T, z0=D.COLUMN_TOP), mats["steel"])

    # Joint 1: revolute about Z on top of the column
    j1 = empty("J1", loc=(0, 0, D.J1_Z), size=60)
    link1 = new_object("Link_1", bm_stadium(D.L1, D.LINK1_W, D.LINK1_T, D.PIN_D),
                       mats["link1"], parent=j1)
    punch_holes(link1, [(0, 0, D.PIN_D), (D.L1, 0, D.PIN_D)], D.LINK1_T)
    pin1 = bm_cyl(D.PIN_D, D.PIN1_LEN, z0=D.LINK1_T - D.PIN1_LEN)
    bm_cyl(D.PIN_HEAD_D, D.PIN_HEAD_T, z0=D.LINK1_T, bm=pin1)
    new_object("Pin_J1", pin1, mats["steel"], parent=j1)

    # Joint 2: revolute about Z at the end of link 1; link 2 sits on top of link 1
    j2 = empty("J2", parent=j1, loc=(D.L1, 0, D.LINK1_T), size=50)
    link2 = new_object("Link_2", bm_stadium(D.L2, D.LINK2_W, D.LINK2_T, D.PIN_D),
                       mats["link2"], parent=j2)
    punch_holes(link2, [(0, 0, D.PIN_D), (D.L2, 0, D.PIN_D)], D.LINK2_T)
    pin2_len = D.PIN2_LEN
    pin2 = bm_cyl(D.PIN_D, pin2_len, z0=-D.LINK1_T - 8)
    bm_cyl(D.PIN_HEAD_D, D.PIN_HEAD_T, z0=-D.LINK1_T - 8 + pin2_len, bm=pin2)
    bm_cyl(D.PIN_HEAD_D, D.PIN_HEAD_T, z0=-D.LINK1_T - 8 - D.PIN_HEAD_T, bm=pin2)
    new_object("Pin_J2", pin2, mats["steel"], parent=j2)

    # Tool point (end effector) at the end of link 2
    tip = empty("Tip", parent=j2, loc=(D.L2, 0, 0), size=30)
    tip["grip"] = 0.0                                   # 0 = open, 1 = closed (pinch)
    ui = tip.id_properties_ui("grip")
    ui.update(min=0.0, max=1.0, soft_min=0.0, soft_max=1.0,
              description="Gripper closure: 0 open, 1 closed (pinch)")
    quill_len = D.QUILL_ABOVE + D.LINK2_T + D.QUILL_BELOW
    new_object("Quill", bm_cyl(D.QUILL_D, quill_len, z0=-D.QUILL_BELOW), mats["steel"],
               parent=tip)
    gx, gy, gz = D.GRIP_BODY
    body_z = -D.QUILL_BELOW - gz
    new_object("Gripper_Body", bm_box(gx, gy, gz, z0=body_z), mats["grip"], parent=tip)

    jx, jy, jz = D.JAW
    for side, name in ((1, "Jaw_L"), (-1, "Jaw_R")):
        jaw = new_object(name, bm_box(jx, jy, jz, z0=-jz), mats["jaw"], parent=tip,
                         loc=(0, side * (D.JAW_GAP_OPEN / 2 + jy / 2), body_z))
        # Driver: jaw slides between the open and closed gap as Tip["grip"] goes 0 -> 1
        fc = jaw.driver_add("location", 1)
        drv = fc.driver
        drv.type = "SCRIPTED"
        var = drv.variables.new()
        var.name = "g"
        var.targets[0].id = tip
        var.targets[0].data_path = '["grip"]'
        half_open = D.JAW_GAP_OPEN / 2 + jy / 2
        half_closed = D.JAW_GAP_CLOSED / 2 + jy / 2
        drv.expression = f"{side} * ({half_open} - g * {half_open - half_closed})"

    # Joint limits from config.py, same as the simulation
    for j, lo, hi in ((j1, D.T1_MIN, D.T1_MAX), (j2, D.T2_MIN, D.T2_MAX)):
        c = j.constraints.new("LIMIT_ROTATION")
        c.name = "Joint limit (config.py)"
        c.use_limit_z = True
        c.min_z, c.max_z = lo, hi
        c.owner_space = "LOCAL"
        j.lock_rotation = (True, True, False)          # revolute: only Z may turn
        j.lock_location = (True, True, True)
    return j1, j2, tip


def set_pose(j1, j2, t1, t2, grip=None, tip=None):
    j1.rotation_euler = (0, 0, t1)
    j2.rotation_euler = (0, 0, t2)
    if grip is not None:
        tip["grip"] = grip
    bpy.context.view_layer.update()
    bpy.context.evaluated_depsgraph_get().update()


def tip_xy(tip):
    dg = bpy.context.evaluated_depsgraph_get()
    p = tip.evaluated_get(dg).matrix_world.translation
    return p.x, p.y


def fk_mm(t1, t2):
    return (D.L1 * math.cos(t1) + D.L2 * math.cos(t1 + t2),
            D.L1 * math.sin(t1) + D.L2 * math.sin(t1 + t2))


def reach_check(j1, j2, tip):
    """Move the joints and measure the tip, as the plan asks (Part 1, step 3)."""
    out = {"units": "mm", "L1": D.L1, "L2": D.L2}
    set_pose(j1, j2, 0.0, 0.0)
    out["full_stretch"] = math.hypot(*tip_xy(tip))

    # Fully folded (t2 = 180 deg) is outside the t2 joint limit, so mute the limit
    # just for this geometric measurement.
    lim = j2.constraints[0]
    lim.mute = True
    set_pose(j1, j2, 0.0, math.pi)
    out["fully_folded"] = math.hypot(*tip_xy(tip))
    lim.mute = False
    set_pose(j1, j2, 0.0, math.pi)                     # limit active: clamps to T2_MAX
    out["folded_at_joint_limit"] = math.hypot(*tip_xy(tip))
    out["t2_limit_deg"] = math.degrees(max(abs(D.T2_MIN), abs(D.T2_MAX)))

    # Compare the rig with the kinematics formula at many poses inside the limits
    worst = 0.0
    n = 0
    for a in range(-90, 181, 15):
        for b in range(-150, 151, 15):
            t1, t2 = math.radians(a), math.radians(b)
            set_pose(j1, j2, t1, t2)
            x, y = tip_xy(tip)
            fx, fy = fk_mm(t1, t2)
            worst = max(worst, math.hypot(x - fx, y - fy))
            n += 1
    out["fk_poses_checked"] = n
    out["fk_max_error_mm"] = worst

    # Clearance: at the t2 limit the tool quill must not hit link 1
    t2 = max(abs(D.T2_MIN), abs(D.T2_MAX))
    dist_to_link1_axis = abs(D.L2 * math.sin(t2))      # perpendicular distance of tool axis
    out["quill_clearance_to_link1_at_limit"] = dist_to_link1_axis - D.LINK1_W / 2 - D.QUILL_D / 2

    out["config_expected"] = {"full_stretch": D.REACH_MAX, "fully_folded": D.REACH_FOLDED,
                              "folded_at_joint_limit": D.REACH_MIN_LIMITED}
    out["pass"] = (abs(out["full_stretch"] - D.REACH_MAX) < 0.01 and
                   abs(out["fully_folded"] - D.REACH_FOLDED) < 0.01 and
                   abs(out["folded_at_joint_limit"] - D.REACH_MIN_LIMITED) < 0.01 and
                   worst < 0.01 and out["quill_clearance_to_link1_at_limit"] > 0)
    set_pose(j1, j2, 0.0, 0.0)
    return out


# ----------------------------------------------------------------------------- rendering
def workspace_rings():
    """Thin rings at the reach radii, shown only in the workspace render."""
    col = bpy.data.collections.new("Workspace_Overlay")
    bpy.context.scene.collection.children.link(col)
    specs = [(D.REACH_MAX, (220, 0, 0), "Reach_Max_500"),
             (D.REACH_MIN_LIMITED, (230, 140, 0), "Reach_Min_JointLimit"),
             (D.REACH_FOLDED, (40, 40, 40), "Reach_Folded_100")]
    for r, rgb, name in specs:
        cu = bpy.data.curves.new(name, "CURVE")
        cu.dimensions = "3D"
        cu.bevel_depth = 2.5
        sp = cu.splines.new("POLY")
        n = 256
        sp.points.add(n - 1)
        for i in range(n):
            a = 2 * math.pi * i / n
            sp.points[i].co = (r * math.cos(a), r * math.sin(a), D.BASE_T + 1, 1)
        sp.use_cyclic_u = True
        ob = bpy.data.objects.new(name, cu)
        ob.data.materials.append(material(name, rgb, 0, 0.6))
        col.objects.link(ob)
    return col


def setup_render(scene):
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x, scene.render.resolution_y = 1600, 1200
    scene.render.film_transparent = False
    scene.render.image_settings.file_format = "PNG"
    try:
        scene.view_settings.view_transform = "Standard"
    except TypeError:
        pass
    world = bpy.data.worlds.new("World")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (0.92, 0.93, 0.95, 1)
    bg.inputs["Strength"].default_value = 0.35

    sun = bpy.data.lights.new("Key", "SUN")
    sun.energy = 2.2
    sun.angle = math.radians(8)
    key = bpy.data.objects.new("Key", sun)
    key.rotation_euler = (math.radians(40), math.radians(10), math.radians(35))
    scene.collection.objects.link(key)
    fill = bpy.data.lights.new("Fill", "SUN")
    fill.energy = 0.5
    f = bpy.data.objects.new("Fill", fill)
    f.rotation_euler = (math.radians(60), 0, math.radians(-140))
    scene.collection.objects.link(f)

    # Floor so the arm does not float
    floor = new_object("Floor", bm_box(4000, 4000, 1, z0=-1),
                       material("Floor", (200, 203, 210), 0, 0.9))
    floor.hide_select = True


def camera(name, loc, look_at, ortho_scale=None, lens=50):
    cam = bpy.data.cameras.new(name)
    cam.clip_start, cam.clip_end = 1, 20000
    if ortho_scale:
        cam.type = "ORTHO"
        cam.ortho_scale = ortho_scale
    else:
        cam.lens = lens
    ob = bpy.data.objects.new(name, cam)
    bpy.context.scene.collection.objects.link(ob)
    ob.location = loc
    d = Vector(look_at) - Vector(loc)
    ob.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    return ob


def render(scene, cam, filename):
    scene.camera = cam
    scene.render.filepath = os.path.join(RENDER_DIR, filename)
    bpy.ops.render.render(write_still=True)
    return filename


def render_all(scene, j1, j2, tip, rings):
    setup_render(scene)
    cams = {
        "front": camera("Cam_Front", (250, -2000, 200), (250, 0, 200), ortho_scale=760),
        "top": camera("Cam_Top", (180, 0, 3000), (180, 0, 0), ortho_scale=900),
        "iso": camera("Cam_Iso", (900, -1100, 850), (190, 40, 190), lens=70),
        "workspace": camera("Cam_Workspace", (0, 0, 3000), (0, 0, 0), ortho_scale=1150),
    }
    done = []
    rings.hide_render = True
    set_pose(j1, j2, 0.0, 0.0, grip=0.0, tip=tip)                  # full stretch, open
    done.append(render(scene, cams["front"], "front_full_stretch.png"))
    done.append(render(scene, cams["top"], "top_full_stretch.png"))

    set_pose(j1, j2, math.radians(35), math.radians(-70), grip=0.0, tip=tip)
    done.append(render(scene, cams["iso"], "isometric.png"))
    set_pose(j1, j2, math.radians(35), math.radians(-70), grip=1.0, tip=tip)
    done.append(render(scene, cams["iso"], "isometric_gripper_closed.png"))

    rings.hide_render = False
    set_pose(j1, j2, math.radians(60), math.radians(-150), grip=0.0, tip=tip)
    done.append(render(scene, cams["workspace"], "workspace_top.png"))
    rings.hide_render = True
    set_pose(j1, j2, 0.0, 0.0, grip=0.0, tip=tip)
    return done


# ----------------------------------------------------------------------------- export
def export_stl(path):
    for name in ("Floor",):
        ob = bpy.data.objects.get(name)
        if ob:
            ob.hide_set(True)
            ob.select_set(False)
    for ob in bpy.data.objects:
        ob.select_set(ob.type == "MESH" and ob.name != "Floor")
    try:
        bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True,
                              apply_modifiers=True, global_scale=1.0)
    except AttributeError:
        bpy.ops.export_mesh.stl(filepath=path, use_selection=True)
    for ob in bpy.data.objects:
        ob.select_set(False)
    fl = bpy.data.objects.get("Floor")
    if fl:
        fl.hide_set(False)


def main():
    scene = reset_scene()
    j1, j2, tip = build()
    check = reach_check(j1, j2, tip)
    with open(os.path.join(HERE, "reach_check.json"), "w") as f:
        json.dump(check, f, indent=2)
    print("REACH_CHECK", json.dumps(check))

    rings = workspace_rings()
    rings.hide_viewport = True
    skip_render = "--no-render" in sys.argv
    renders = [] if skip_render else render_all(scene, j1, j2, tip, rings)
    print("RENDERS", renders)

    export_stl(os.path.join(HERE, "scara_arm.stl"))
    scene.camera = bpy.data.objects.get("Cam_Iso")
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "scara_arm.blend"),
                                compress=True)
    print("SAVED", os.path.join(HERE, "scara_arm.blend"))


if __name__ == "__main__":
    main()
