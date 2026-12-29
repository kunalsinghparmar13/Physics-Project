"""Copies every part of one arm out of its Blender file (which is never saved) into a .js file for this page.

Blender -b --factory-startup --disable-autoexec ../../cad/<file>.blend --python export_parts.py -- <out.js> key=value ...
"""
import base64, gzip, json, os, sys
import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
args = sys.argv[sys.argv.index("--") + 1:]
C = bpy.data.objects.get("SCARA_CTRL") or next(o for o in bpy.data.objects if o.name.endswith("CTRL"))
print("OUT", C.name, {k: C[k] for k in C.keys() if isinstance(C[k], (int, float))})
C.animation_data_clear()
for a in args[1:]:
    k, v = a.split("=")
    C[k] = type(C[k])(float(v))
C.update_tag()
bpy.context.view_layer.update()
dg = bpy.context.evaluated_depsgraph_get()

blob, meshes, mats, parts = b"", {}, {}, []
studio = set(bpy.data.collections["Studio"].objects)
for o in bpy.data.objects:
    if o.type != "MESH" or o in studio:
        continue
    e = o.evaluated_get(dg)
    own = bool(o.modifiers) or bool(o.data.shape_keys)
    key = o.name if own else o.data.name
    me = e.to_mesh() if own else o.data
    if key not in meshes:
        me.calc_loop_triangles()
        n = len(me.loop_triangles)
        v, vi, sn = np.empty(len(me.vertices) * 3), np.empty(n * 3, int), np.empty(n * 9)
        me.vertices.foreach_get("co", v)
        me.loop_triangles.foreach_get("vertices", vi)
        me.loop_triangles.foreach_get("split_normals", sn)
        P, N = v.reshape(-1, 3)[vi], sn.reshape(-1, 3)
        lo, size = P.min(0), max(np.ptp(P, 0).max(), 1e-9)
        rec = np.zeros(len(P), dtype=[("p", "<u2", 4), ("n", "i1", 4)])
        rec["p"][:, :3], rec["n"][:, :3] = np.round((P - lo) / size * 65535), np.clip(np.round(N * 127), -127, 127)
        u, inv = np.unique(rec, return_inverse=True)
        idx = inv.ravel().astype(np.uint32)
        blob += b"\0" * (-len(blob) % 4)
        meshes[key] = dict(at=len(blob), n=len(u), count=len(idx), lo=np.round(lo, 7).tolist(), size=float(size))
        blob += u.tobytes() + idx.tobytes()
    m = o.material_slots[0].material
    b = next(x for x in m.node_tree.nodes if x.type == "BSDF_PRINCIPLED").inputs
    mats[m.name] = dict(color=[round(c, 4) for c in b["Base Color"].default_value[:3]], metal=round(b["Metallic"].default_value, 2), rough=round(b["Roughness"].default_value, 2))
    parts.append(dict(name=o.name, mesh=key, mat=m.name, m=np.round(np.array(e.matrix_world).T.ravel(), 6).tolist()))
    if own:
        e.to_mesh_clear()
# where every part goes when the model is pulled apart
C["explode"] = 1.0
C.update_tag()
bpy.context.view_layer.update()
dg = bpy.context.evaluated_depsgraph_get()
for p in parts:
    p["out"] = np.round(np.array(bpy.data.objects[p["name"]].evaluated_get(dg).matrix_world).T.ravel(), 6).tolist()
out = os.path.join(HERE, args[0])
with open(out, "w") as f:
    f.write("// written by export_parts.py from " + os.path.basename(bpy.data.filepath) + "\nexport const INFO = " + json.dumps(dict(meshes=meshes, mats=mats, parts=parts), separators=(",", ":")) + ";\nexport const DATA = '" + base64.b64encode(gzip.compress(blob, 9)).decode() + "';\n")
print("OUT parts", len(parts), "meshes", len(meshes), "tris", sum(m["count"] for m in meshes.values()) // 3, "KB", os.path.getsize(out) // 1000)
