# cad/build_step.py -- owner: Member 4 (CAD and Integration Lead, "Glue")
"""Exports the SCARA arm as a STEP assembly (mm), from the same dimensions as the
Blender model (cad/dimensions.py <- config.py).

Blender cannot write STEP (it is a mesh tool; STEP stores exact solids), so this
uses cadquery, an open-source CAD kernel (OpenCascade, the same one FreeCAD uses).

Run from the repo root:
    pip install cadquery            # Python 3.9 - 3.12
    python cad/build_step.py [theta1_deg theta2_deg]

Output: cad/scara_arm.step (one solid per part, named, pose theta1 = theta2 = 0
unless angles are given). It opens in Fusion 360, FreeCAD, SolidWorks, Onshape.
"""
import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dimensions as D  # noqa: E402


def cyl(d, h, z0=0.0, x=0.0, y=0.0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(h)


def link(length, width, thick, hole_d):
    """Stadium plate from (0,0) to (length,0) with a pin hole at each end."""
    return (cq.Workplane("XY").center(length / 2, 0)
            .slot2D(length + width, width).extrude(thick)
            .faces(">Z").workplane()
            .pushPoints([(-length / 2, 0), (length / 2, 0)])
            .hole(hole_d))


def build(t1=0.0, t2=0.0):
    o = D.BASE_BOLT_OFFSET
    base = (cq.Workplane("XY").box(D.BASE_W, D.BASE_W, D.BASE_T, centered=(True, True, False))
            .faces(">Z").workplane()
            .pushPoints([(sx * o, sy * o) for sx in (-1, 1) for sy in (-1, 1)])
            .hole(D.BASE_BOLT_D))
    column = cyl(D.COLUMN_D, D.COLUMN_TOP - D.BASE_T, D.BASE_T)
    hub = cyl(D.HUB_D, D.HUB_T, D.COLUMN_TOP)

    link1 = link(D.L1, D.LINK1_W, D.LINK1_T, D.PIN_D)
    pin1 = cyl(D.PIN_D, D.PIN1_LEN, D.LINK1_T - D.PIN1_LEN).union(
        cyl(D.PIN_HEAD_D, D.PIN_HEAD_T, D.LINK1_T))

    link2 = link(D.L2, D.LINK2_W, D.LINK2_T, D.PIN_D)
    z_pin2 = -D.LINK1_T - 8
    pin2 = (cyl(D.PIN_D, D.PIN2_LEN, z_pin2)
            .union(cyl(D.PIN_HEAD_D, D.PIN_HEAD_T, z_pin2 + D.PIN2_LEN))
            .union(cyl(D.PIN_HEAD_D, D.PIN_HEAD_T, z_pin2 - D.PIN_HEAD_T)))

    quill = cyl(D.QUILL_D, D.QUILL_ABOVE + D.LINK2_T + D.QUILL_BELOW, -D.QUILL_BELOW)
    gx, gy, gz = D.GRIP_BODY
    body_z = -D.QUILL_BELOW - gz
    body = cq.Workplane("XY").workplane(offset=body_z).box(gx, gy, gz, centered=(True, True, False))
    jx, jy, jz = D.JAW
    jaw_y = D.JAW_GAP_OPEN / 2 + jy / 2
    jaw_l = cq.Workplane("XY").workplane(offset=body_z - jz).center(0, jaw_y).box(
        jx, jy, jz, centered=(True, True, False))
    jaw_r = cq.Workplane("XY").workplane(offset=body_z - jz).center(0, -jaw_y).box(
        jx, jy, jz, centered=(True, True, False))

    grey, blue, orange = cq.Color(0.27, 0.29, 0.31), cq.Color(0.16, 0.35, 0.78), cq.Color(0.9, 0.47, 0.12)
    steel, green, dark = cq.Color(0.78, 0.78, 0.8), cq.Color(0, 0.63, 0), cq.Color(0.18, 0.18, 0.2)

    # Nested assemblies = kinematic chain: rotating J1 / J2 moves everything after it
    tool = (cq.Assembly(name="Tool")
            .add(quill, name="Quill", color=steel)
            .add(body, name="Gripper_Body", color=dark)
            .add(jaw_l, name="Jaw_L", color=green)
            .add(jaw_r, name="Jaw_R", color=green))
    j2 = (cq.Assembly(name="J2", loc=cq.Location(cq.Vector(D.L1, 0, D.LINK1_T),
                                                 cq.Vector(0, 0, 1), math.degrees(t2)))
          .add(link2, name="Link_2", color=orange)
          .add(pin2, name="Pin_J2", color=steel)
          .add(tool, loc=cq.Location(cq.Vector(D.L2, 0, 0))))
    j1 = (cq.Assembly(name="J1", loc=cq.Location(cq.Vector(0, 0, D.J1_Z),
                                                 cq.Vector(0, 0, 1), math.degrees(t1)))
          .add(link1, name="Link_1", color=blue)
          .add(pin1, name="Pin_J1", color=steel)
          .add(j2))
    return (cq.Assembly(name="SCARA_Arm")
            .add(base, name="Base_Plate", color=grey)
            .add(column, name="Column", color=steel)
            .add(hub, name="Bearing_Hub", color=steel)
            .add(j1))


def main():
    t1 = math.radians(float(sys.argv[1])) if len(sys.argv) > 2 else 0.0
    t2 = math.radians(float(sys.argv[2])) if len(sys.argv) > 2 else 0.0
    asm = build(t1, t2)
    out = os.path.join(HERE, "scara_arm.step")
    asm.export(out)  # .step extension -> STEP AP214 with part names and colours

    # Measure: tool axis position from the exported assembly (should equal fk)
    bb = asm.toCompound().BoundingBox()
    print(f"wrote {out}")
    print(f"overall bounding box (mm): x {bb.xmin:.1f}..{bb.xmax:.1f}  "
          f"y {bb.ymin:.1f}..{bb.ymax:.1f}  z {bb.zmin:.1f}..{bb.zmax:.1f}")
    print(f"tool axis reach at t1=t2=0: expected {D.REACH_MAX:.1f} mm, "
          f"tip of link 2 at x = {bb.xmax - D.LINK2_W / 2:.1f} mm")


if __name__ == "__main__":
    main()
