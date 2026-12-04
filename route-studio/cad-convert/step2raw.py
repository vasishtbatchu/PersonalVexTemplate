# python step2raw.py <in.step> <outdir> <linearDeflectionInches> <angularDeflectionRad>
# Reads a STEP assembly with names/colours/locations (XCAF), meshes each part once with
# OpenCascade and writes pos.f32 / idx.u32 / meta.json (inches), one entry per part instance+colour.
import sys, os, json, time
import numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv
from OCP.TDF import TDF_Label, TDF_Tool
from OCP.TCollection import TCollection_AsciiString
from OCP.OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.gp import gp_Trsf
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static

inp, out, lin_in, ang = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
t0 = time.time()
Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
doc = TDocStd_Document(TCollection_ExtendedString("doc"))
r = STEPCAFControl_Reader(); r.SetColorMode(True); r.SetNameMode(True); r.SetLayerMode(False)
if r.ReadFile(inp) != IFSelect_RetDone: print("read failed"); sys.exit(1)
r.Transfer(doc)
print("transferred in %.0fs" % (time.time() - t0), flush=True)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

def name(l):
    a = TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else ""
def lcolor(l):
    c = Quantity_Color()
    for t in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv):
        if ct.GetColor_s(l, t, c): return (c.Red(), c.Green(), c.Blue())
    return None
def scolor(s):
    c = Quantity_Color()
    for t in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
        if ct.GetColor(s, t, c): return (c.Red(), c.Green(), c.Blue())
    return None

meshed = {}   # prototype label entry -> list of (color, verts(n,3) mm, tris(m,3))
def mesh_proto(label, inherit):
    es = TCollection_AsciiString(); TDF_Tool.Entry_s(label, es); key = es.ToCString()
    if key in meshed: return meshed[key]
    shape = st.GetShape_s(label)
    BRepMesh_IncrementalMesh(shape, lin_in * 25.4, False, ang, True)
    pc = lcolor(label) or inherit
    bycol = {}
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()); ex.Next()
        loc = TopLoc_Location(); tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None: continue
        col = scolor(f) or pc or (0.6, 0.62, 0.65)
        n = tri.NbNodes(); tr = loc.Transformation()
        v = np.empty((n, 3))
        for i in range(1, n + 1):
            p = tri.Node(i).Transformed(tr); v[i - 1] = (p.X(), p.Y(), p.Z())
        m = tri.NbTriangles(); t = np.empty((m, 3), dtype=np.int64)
        for i in range(1, m + 1):
            a, b, c = tri.Triangle(i).Get(); t[i - 1] = (a - 1, b - 1, c - 1)
        if f.Orientation() == TopAbs_REVERSED: t = t[:, [0, 2, 1]]
        k = tuple(round(x, 4) for x in col)
        bycol.setdefault(k, []).append((v, t))
    res = []
    for k, parts in bycol.items():
        off = 0; vs = []; ts = []
        for v, t in parts: vs.append(v); ts.append(t + off); off += len(v)
        res.append((k, np.vstack(vs), np.vstack(ts)))
    meshed[key] = res
    return res

def trsf_np(tr):
    m = np.array([[tr.Value(i, j) for j in range(1, 5)] for i in range(1, 4)])
    return m

os.makedirs(out, exist_ok=True)
fp = open(os.path.join(out, "pos.f32"), "wb"); fi = open(os.path.join(out, "idx.u32"), "wb")
meta = []; vOff = 0; iOff = 0; ntris = 0
def emit(label, tr, path, inherit, iname):
    global vOff, iOff, ntris
    M = trsf_np(tr)
    for col, v, t in mesh_proto(label, inherit):
        w = (v @ M[:, :3].T + M[:, 3]) / 25.4
        fp.write(w.astype(np.float32).tobytes()); fi.write(t.astype(np.uint32).tobytes())
        meta.append({"name": iname or name(label), "path": path, "color": list(col), "v": len(w), "i": t.size, "vOff": vOff, "iOff": iOff})
        vOff += len(w); iOff += t.size; ntris += len(t)

def walk(label, tr, path, inherit, iname=""):
    if st.IsReference_s(label):
        ref = TDF_Label(); st.GetReferredShape_s(label, ref)
        t2 = tr.Multiplied(st.GetLocation_s(label).Transformation())
        walk(ref, t2, path, lcolor(label) or lcolor(ref) or inherit, name(ref) or name(label)); return
    if st.IsAssembly_s(label):
        comps = TDF_LabelSequence(); st.GetComponents_s(label, comps)
        p = path + "/" + (name(label) or iname)
        for c in comps: walk(c, tr, p, lcolor(label) or inherit)
        return
    emit(label, tr, path, lcolor(label) or inherit, name(label) or iname)

free = TDF_LabelSequence(); st.GetFreeShapes(free)
for i, fl in enumerate(free, 1):
    walk(fl, gp_Trsf(), "", None)
    print("free shape", i, "done, triangles so far", ntris, "%.0fs" % (time.time() - t0), flush=True)
fp.close(); fi.close()
json.dump(meta, open(os.path.join(out, "meta.json"), "w"))
print("entries", len(meta), "unique parts", len(meshed), "triangles", ntris, "vertices", vOff, "total %.0fs" % (time.time() - t0), flush=True)
