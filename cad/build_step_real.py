"""STEP file of the mechanical parts, made with CadQuery from the same parts table as Blender.

    pip install cadquery
    python cad/build_step_real.py

Zero pose, hand open. Threads are plain rods. The skin, nails and cords are soft parts and are left out.
"""
import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import real_hand as R                 # noqa: E402
import real_parts as P                # noqa: E402

V = cq.Vector
RGB = {"Base_DarkGrey": (.2, .21, .23), "Cover_DarkGrey": (.25, .26, .29), "Steel": (.75, .77, .8), "Bearing_Steel": (.85, .86, .88), "Brass": (.8, .62, .25), "Alu": (.7, .72, .75), "Motor_Black": (.08, .08, .09),
       "Link1_Blue": (.1, .3, .75), "Link2_Orange": (.95, .45, .1), "Joint_Dark": (.12, .12, .13), "Red": (.75, .1, .1), "Bone": (.9, .86, .76), "PCB": (.05, .4, .2), "Screw_Black": (.1, .1, .1)}


def loc_on(o, axis):
    """Placement whose Z runs along axis, X chosen like Blender's shortest turn."""
    z = V(*axis).normalized()
    c = V(0, 0, 1).cross(z)
    if c.Length < 1e-9:
        return cq.Location(V(*o)) if z.z > 0 else cq.Location(V(*o), V(1, 0, 0), 180)
    return cq.Location(V(*o), c, math.degrees(math.atan2(c.Length, z.z)))


def prim(p):
    k = p[0]
    if k == "rod":
        a, b = V(*p[2]), V(*p[3])
        return cq.Solid.makeCylinder(p[1] / 2, (b - a).Length, a, b - a)
    if k == "rev":
        s = cq.Workplane("XZ").polyline([q for i, q in enumerate(p[1]) if i == 0 or q != p[1][i - 1]]).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()
        return s.moved(loc_on(p[2], p[3]))
    if k == "box":
        x0, x1, y0, y1, z0, z1, r = p[1:]
        b = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
        return (b.edges("|Z").fillet(r) if r else b).val()
    if k == "bar":
        (x0, y0), (x1, y1), w, z0, z1 = p[1:]
        L, a = math.hypot(x1 - x0, y1 - y0), math.degrees(math.atan2(y1 - y0, x1 - x0))
        return cq.Workplane("XY").center(L / 2, 0).slot2D(L + w, w).extrude(z1 - z0).rotate((0, 0, 0), (0, 0, 1), a).translate((x0, y0, z0)).val()
    if k == "sector":
        r0, r1, a0, a1, z0, z1, x, y = p[1:]
        q = lambda r, a: (x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a)))
        m = (a0 + a1) / 2
        return cq.Workplane("XY", origin=(0, 0, z0)).moveTo(*q(r1, a0)).threePointArc(q(r1, m), q(r1, a1)).lineTo(*q(r0, a1)).threePointArc(q(r0, m), q(r0, a0)).close().extrude(z1 - z0).val()
    raise ValueError(k)


def flat(shapes):
    for q in shapes:
        if q[0] == "xf":
            for w in q[3]:
                yield prim(w).moved(cq.Location(V(*q[1]), V(1, 0, 0), q[2]))
        else:
            yield prim(q)


def shape(p):
    a = list(flat(p["add"]))
    s = a[0].fuse(*a[1:]) if len(a) > 1 else a[0]
    c = list(flat(p["cut"]))
    return s.cut(*c) if c else s


def screw(s):
    d, L, k = s["d"], s["len"], s["kind"]
    if k == "grub":
        b = cq.Solid.makeCylinder(d / 2, L, V(0, 0, -L)).cut(cq.Solid.makeCylinder(d * .25, d * .5 + 1, V(0, 0, -d * .5)))
    else:
        hd, hh = P.HEAD[k](d)
        b = cq.Solid.makeCylinder(d / 2, L + .01, V(0, 0, -L)).fuse(cq.Solid.makeCylinder(hd / 2, hh)).cut(cq.Solid.makeCylinder(d * .3, hh, V(0, 0, hh * .42)))
    return b


def frames():
    """World placement of every joint, open hand."""
    out = {n: cq.Location(V(*P.FRAMES[n])) for n in ("Base", "J1_Shoulder", "J2_Elbow", "J3_Quill")}
    for n, (parent, o, rot) in R.frames().items():
        loc = out[parent] * cq.Location(V(*o))
        for ax, a in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)), rot):
            loc = loc * cq.Location(V(0, 0, 0), V(*ax), a)
        f, i = n.rsplit("_", 1) if "_" in n else (n, "")
        if n == "Thumb_Base":
            loc = loc * cq.Location(V(0, 0, 0), V(0, 0, 1), R.POSES["Thumb_turn"][0])
        elif i in "123" and i:
            loc = loc * cq.Location(V(0, 0, 0), V(0, 1, 0), -(R.POSES[f][int(i) - 1][0] - (R.THUMB["zero"] if n == "Thumb_1" else 0)))
        out[n] = loc
    return out


def build():
    t, F = R.add_to(P.table()), None
    F = frames()
    asm, groups, made = cq.Assembly(name="SCARA_Real_Hand"), {}, {}
    for n in F:
        groups[n] = cq.Assembly(name="Frame_" + n)
    for p in t.parts.values():
        s = shape(p)
        o = P.FRAMES[p["frame"]]
        m = p.get("move", (0, 0, 0))
        s = s.moved(cq.Location(V(*(b - a for a, b in zip(o, m)))))
        groups[p["frame"]].add(s, name=p["name"], color=cq.Color(*RGB[p["mat"]]))
    for q in t.screws:
        key = (q["kind"], q["d"], round(q["len"], 2))
        made.setdefault(key, screw(q))
        o = P.FRAMES[q["frame"]]
        groups[q["frame"]].add(made[key], name=q["name"], loc=loc_on(tuple(a - b for a, b in zip(q["at"], o)), q["out"]), color=cq.Color(*RGB["Screw_Black"]))
    for n, g in groups.items():
        if g.children:
            asm.add(g, name="Frame_" + n, loc=F[n])
    return asm, F, t


if __name__ == "__main__":
    asm, F, t = build()
    out = os.path.join(HERE, "scara_real_hand.step")
    asm.export(out)
    solids = cq.importers.importStep(out).solids().vals()
    print(len(solids), "solids from", len(t.parts) + len(t.screws), "parts, all valid:", all(s.isValid() for s in solids))
    at = {}
    for s in solids:
        b = s.BoundingBox()
        if b.zlen > 60 and abs(b.xlen - b.ylen) < 2 and b.xlen < 17:
            at[round(b.zlen, 1)] = (round(b.center.x, 4), round(b.center.y, 4))
    s, e, q = at[118.5], at[79.5], at[210.0]
    print(f"shoulder to elbow {math.dist(s, e):.4f}, elbow to tool axis {math.dist(e, q):.4f}")
    for n in ("Index_3", "Thumb_3", "Little_2"):
        print(n, [round(v, 3) for v in F[n].toTuple()[0]])
