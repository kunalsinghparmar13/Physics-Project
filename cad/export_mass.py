"""Weigh the two arms: volume of every part x density, summed for each moving section.

  Blender -b --factory-startup cad/scara_robot.blend --python cad/export_mass.py -- web/scara_robot.json web/scara_mass.json
  Blender -b --factory-startup cad/robot_arm.blend   --python cad/export_mass.py -- web/robot_arm.json   web/arm_mass.json

The .blend is only read. Output per section: mass (kg), centre (m, in the section's own frame) and
inertia about that centre (kg m2: xx, yy, zz, xy, xz, yz).
"""
import json
import sys

import bpy
import numpy as np

# g/cm3. Solid metal parts use handbook values; motors are an average that gives typical catalogue weights.
DENSITY = {"Steel": 7.85, "Bearing_Steel": 7.0, "Screw_Black": 7.85, "Alu": 2.70, "Brass": 8.5, "Motor_Black": 4.5, "Rubber": 1.2, "Hose_Black": 0.6,
           "Paint_White": 2.70, "Trim_Grey": 2.70, "Joint_Dark": 2.70, "Shell_Silver": 2.70, "Cover_DarkGrey": 2.70, "Bone": 1.1, "Red": 2.70, "PCB": 1.9,
           "Lamp_Green": 1.2, "Tendon_Blue": 1.1, "Tendon_Red": 1.1}
PLASTIC = ("Hood", "Access_Cover", "Cable_Duct", "Shoulder_Cap", "Elbow_Cap", "Connector_Panel", "Motor_Shell", "Back_Panel", "Shoulder_End_Cap", "Elbow_End_Cap", "Wrist_End_Cap")
OWN = {"Gripper_Servo": 2.0}                  # 14 g, like a metal-gear micro servo


def density(name, mat):
    if name in OWN:
        return OWN[name]
    if name.endswith("Fingertip"):
        return 1.2
    return 1.05 if name in PLASTIC else DENSITY[mat]


web, out = sys.argv[sys.argv.index("--") + 1:]
nodes = [n["name"] for n in json.load(open(web))["nodes"]]
for o in bpy.data.objects:
    if "explode" in o.keys():
        assert o["explode"] == 0, "close the exploded view first"
bpy.context.view_layer.update()
dg = bpy.context.evaluated_depsgraph_get()
acc = {}
for o in bpy.data.objects:
    p = o
    while p and p.name not in nodes:
        p = p.parent
    if o.type != "MESH" or not p:
        continue
    e = o.evaluated_get(dg)
    me = e.to_mesh()
    me.transform(p.evaluated_get(dg).matrix_world.inverted() @ e.matrix_world)
    me.calc_loop_triangles()
    if len(me.loop_triangles):
        co = np.array([v.co for v in me.vertices])
        t = co[np.array([t.vertices for t in me.loop_triangles])]
        d = np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2]))     # 6 x volume of each corner pyramid
        s = t.sum(1)
        v, c = d.sum() / 6, np.einsum("i,ij->j", d, s) / 24
        cc = (np.einsum("i,ij,ik->jk", d, s, s) + np.einsum("i,inj,ink->jk", d, t, t)) / 120
        k = density(o.name, o.material_slots[0].material.name) * 1000 * (1 if v > 0 else -1)
        a = acc.setdefault(p.name, [0.0, np.zeros(3), np.zeros((3, 3)), []])
        a[0] += k * v; a[1] += k * c; a[2] += k * cc; a[3].append((round(k * v * 1000), o.name))
    e.to_mesh_clear()
res = {}
for n, (m, mc, cc, parts) in acc.items():
    c = mc / m
    s = cc - m * np.outer(c, c)
    i = np.trace(s) * np.eye(3) - s
    res[n] = dict(kg=round(float(m), 5), c=[round(float(x), 6) for x in c], I=[float(f"{x:.4g}") for x in (i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2])])
    print("MASS", n, f"{m:.3f} kg", c.round(3), sorted(parts)[:-6:-1])
json.dump(res, open(out, "w"), indent=0)
