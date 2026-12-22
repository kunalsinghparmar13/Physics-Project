"""Slices a model for section pictures; same method as in real_deliver.py."""
import bmesh
import bpy
from mathutils import Vector

MM = 0.001


def cut_model(sc, normal, at=(0, 0, 0), near=None):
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
        if o.type != "MESH" or o.name.startswith(("Skin", "Nail", "Tendon", "Return", "Backdrop", "Spool")):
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
