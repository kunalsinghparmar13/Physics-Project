"""Reads the GrabCAD servo hand (STEP) and writes servo_hand_mesh.npz: one mesh per part plus every hinge axis.

    pip install cadquery
    python cad/extract_servo_hand.py "PROTO ASSEMBLY FINAL.stp"

Hand by Luca Delbarba, after the robotic hand concept by Nerman Turkic (GrabCAD). Shapes are not changed.
"""
import json
import os
import sys

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
doc = TDocStd_Document(TCollection_ExtendedString("x"))
rd = STEPCAFControl_Reader()
rd.SetNameMode(True)
rd.ReadFile(sys.argv[1])
rd.Transfer(doc)
T = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
FINGER = {"Finger Assembly 3:1": "Little", "Finger Assembly 3:2": "Ring", "Finger Assembly 3:4": "Middle", "Finger Assembly 3:9": "Index", "Finger Assembly 3:8": "Thumb"}
SERVO = {"SERVO:1": "Little", "SERVO:2": "Ring", "SERVO:4": "Middle", "SERVO:6": "Index", "SERVO:7": "Thumb"}
TOP = {"HAND BASE PROTO VER 2:1": "Hand_Base", "TOP COVER PROTO VER2:1": "Hand_Cover", "Part7-2:1": "Little_Horn", "Part7-2:2": "Ring_Horn", "Part7-2:4": "Middle_Horn", "Part7-2:6": "Index_Horn",
       "Part7-2:7": "Thumb_Horn", "Pinkie Rod:4": "Little_Rod", "Ring Rod:1": "Ring_Rod", "Pinkie Rod:5": "Middle_Rod", "Index Rod:1": "Index_Rod", "Part2:3": "Thumb_Rod", "pls help:1": "Thumb_Rocker", "Part1:2": "Thumb_Link"}
SCREW_B = {"1": "Little", "2": "Ring", "3": "Thumb", "4": "Index", "5": "Middle"}
PART = {"Finger tip": "Tip", "Connection Long test": "Long", "Connection Short": "Short", "Finger segment 1 TESTING FR": "Seg1", "Finger segment 2 TESTING FR": "Seg2"}
out, holes = {}, {}


def nm(l):
    a = TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"


def faces(s):
    e = TopExp_Explorer(s, TopAbs_FACE)
    while e.More():
        yield TopoDS.Face_s(e.Current())
        e.Next()


def mesh(s, tol):
    BRepMesh_IncrementalMesh(s, tol, False, 0.45, True)
    V, F, n = [], [], 0
    for f in faces(s):
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(f, loc)
        if t is None:
            continue
        tr = loc.Transformation()
        for i in range(1, t.NbNodes() + 1):
            p = t.Node(i).Transformed(tr)
            V.append((p.X(), p.Y(), p.Z()))
        for i in range(1, t.NbTriangles() + 1):
            a, b, c = t.Triangle(i).Get()
            F.append((a + n - 1, c + n - 1, b + n - 1) if f.Orientation() == TopAbs_REVERSED else (a + n - 1, b + n - 1, c + n - 1))
        n += t.NbNodes()
    return np.array(V), np.array(F, int)


def axes(s, lo=1.45, hi=1.7):
    res = []
    for f in faces(s):
        a = BRepAdaptor_Surface(f)
        if a.GetType() == GeomAbs_Cylinder and lo <= a.Cylinder().Radius() <= hi:
            ax = a.Cylinder().Axis()
            p, d = ax.Location(), ax.Direction()
            d = np.array([d.X(), d.Y(), d.Z()])
            p = np.array([p.X(), p.Y(), p.Z()]) + d * (a.FirstVParameter() + a.LastVParameter()) / 2
            res.append([round(a.Cylinder().Radius(), 3), *p.round(4), *(d * np.sign(d[2])).round(6), round(abs(a.LastUParameter() - a.FirstUParameter()), 2)])
    return res


def add(name, s, tol=.06):
    v, f = mesh(s, tol)
    if not len(v):
        return
    if name in out:
        v0, f0 = out[name]
        v, f = np.vstack([v0, v]), np.vstack([f0, f + len(v0)])
    out[name] = v, f
    holes.setdefault(name, []).extend(axes(s))


def go(l, loc, path):
    ref = l
    if T.IsReference_s(l):
        ref = TDF_Label()
        T.GetReferredShape_s(l, ref)
    here, n, q = loc.Multiplied(T.GetLocation_s(l)), nm(l), TDF_LabelSequence()
    if T.IsAssembly_s(ref):
        T.GetComponents_s(ref, q)
        for i in range(1, q.Length() + 1):
            go(q.Value(i), here, path + [n])
        return
    s = T.GetShape_s(ref).Moved(here)
    base, k = n.rsplit(":", 1)
    f = next((FINGER[p] for p in path if p in FINGER), None)
    sv = next((SERVO[p] for p in path if p in SERVO), None)
    if f:
        add(f"{f}_Screw_{k}" if base.startswith("AS 1427") else f"{f}_{PART[base]}", s)
    elif sv:
        if base == "gear5":
            add(sv + "_Servo_Gear", s)
        elif base in ("Part5", "middle cover", "part 3 bottom") or base.startswith("Part6"):
            add(sv + "_Servo_Case", s)                    # the gears, motor and board inside stay out: they are sealed in the case
    elif base.startswith("AS 1427"):
        add(SCREW_B[k] + "_Screw_6", s)
    else:
        add(TOP[n], s)


def weld(v, f):
    p = cKDTree(v).query_pairs(1e-3, output_type="ndarray")
    n, l = connected_components(coo_matrix((np.ones(len(p)), (p[:, 0], p[:, 1])), shape=(len(v),) * 2), directed=False)
    w = np.zeros((n, 3))
    w[l] = v
    f = l[f]
    return w, f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]


def close_ring(v, f):
    """The CAD file lacks one ring-shaped face in the hand base; bridge its two edge loops."""
    e = np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    have = {tuple(x) for x in e}
    nxt = {b: a for a, b in have if (b, a) not in have}         # new faces run the other way round
    loops = []
    while nxt:
        a = next(iter(nxt))
        lp = []
        while a in nxt:
            lp.append(a)
            a = nxt.pop(a)
        loops.append(lp)
    if not loops:
        return f
    a, b = loops
    b = b[::-1]
    k = min(range(len(b)), key=lambda i: np.linalg.norm(v[b[i]] - v[a[0]]))
    b = b[k:] + b[:k]
    new, i, j = [], 0, 0
    while i < len(a) or j < len(b):
        a0, a1, b0, b1 = a[i % len(a)], a[(i + 1) % len(a)], b[j % len(b)], b[(j + 1) % len(b)]
        if j == len(b) or (i < len(a) and np.linalg.norm(v[a1] - v[b0]) <= np.linalg.norm(v[b1] - v[a0])):
            new.append((a0, a1, b0))
            i += 1
        else:
            new.append((a0, b1, b0))
            j += 1
    print("closed one ring with", len(new), "triangles")
    return np.vstack([f, new])


q = TDF_LabelSequence()
T.GetFreeShapes(q)
go(q.Value(1), TopLoc_Location(), [])
for k, (v, f) in out.items():
    v, f = weld(v, f)
    out[k] = v, close_ring(v, f)
np.savez_compressed(os.path.join(HERE, "servo_hand_mesh.npz"), axes=json.dumps(holes), names=np.array(sorted(out)), **{k + "|v": v.astype(np.float32) for k, (v, f) in out.items()}, **{k + "|f": f.astype(np.int32) for k, (v, f) in out.items()})
print(len(out), "parts", sum(len(f) for v, f in out.values()), "triangles")
