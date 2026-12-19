"""Runs the FreeCAD macros end to end against a fake FreeCAD/Part (no FreeCAD needed), to catch Python errors and check the
files, links and properties they would make.  Real FreeCAD behaviour (App::Link resolution, saving) is NOT tested here.
python test_macros.py"""
import os, sys, tempfile, types
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


class Vec:
    def __init__(s, x=0, y=0, z=0): s.x, s.y, s.z = x, y, z
    def __add__(s, o): return Vec(s.x + o.x, s.y + o.y, s.z + o.z)
    def __sub__(s, o): return Vec(s.x - o.x, s.y - o.y, s.z - o.z)
    def __neg__(s): return Vec(-s.x, -s.y, -s.z)
    def __mul__(s, k): return Vec(s.x * k, s.y * k, s.z * k)


class Rot:
    def __init__(s, *a): s.a = a


class Plc:
    def __init__(s, v=None, r=None):
        if isinstance(v, Plc): v, r = v.Base, v.Rotation
        s.Base, s.Rotation = v or Vec(), r or Rot()
    def multiply(s, o): return s
    def inverse(s): return s


class Mat:
    def __init__(s): s.t = Vec()
    def move(s, v): s.t = s.t + v


class Shape:
    moved = None
    c = None                                    # where this shape's geometry is centred (set by the mock Part constructors)
    def __init__(s, c=None): s.c = c
    def translate(s, v): raise AssertionError("translate() only sets a location; the link would override it: use transformShape")
    def transformShape(s, m): raise AssertionError("transformShape() only sets a location too: build the part at the origin")
    def cut(s, o): return s
    def fuse(s, o): return s
    def common(s, o): return s
    def extrude(s, v): return s


class Obj:
    def __init__(s, doc, tid, name):
        s.__dict__.update(Document=doc, TypeId=tid, Name=name, Label=name, PropertiesList=[], Placement=Plc(), Group=[], Shape=None)
    def addProperty(s, t, n, g=""):
        s.PropertiesList.append(n); setattr(s, n, None); return s
    def addObject(s, o): s.Group.append(o)
    def setLink(s, t):
        if not s.Document.FileName:
            raise RuntimeError("Owner document not saved")      # what real FreeCAD does for a link to another file
        s.LinkedObject = t


class Doc:
    def __init__(s, name): s.Name, s.Objects, s.FileName = name, [], ""
    def addObject(s, tid, name):
        o = Obj(s, tid, name); s.Objects.append(o); return o
    def getObject(s, name): return next((o for o in s.Objects if o.Name == name), None)
    def removeObject(s, name): s.Objects = [o for o in s.Objects if o.Name != name]
    def recompute(s): pass
    def saveAs(s, path):
        s.FileName = path; open(path, "w").write(s.Name); App.saved[path] = s
    def save(s): assert s.FileName, "save() needs a file name"


App = types.ModuleType("FreeCAD")
App.saved, App._docs = {}, {}
App.Vector, App.Placement, App.Rotation, App.Matrix = Vec, Plc, Rot, Mat
App.Console = types.SimpleNamespace(PrintMessage=lambda m: None, PrintWarning=lambda m: None)
def _new(n): d = Doc(n); App._docs[n] = d; return d
App.newDocument = _new
App.listDocuments = lambda: dict(App._docs)
App.closeDocument = lambda n: App._docs.pop(n, None)
App.setActiveDocument = lambda n: None
def _open(p):
    d = next(d for d in App.saved.values() if d.FileName == p); App._docs[d.Name] = d; return d
App.openDocument = _open
Part = types.ModuleType("Part")
def _v(x): return np.array([x.x, x.y, x.z])
Part.makeBox = lambda sx, sy, sz, pos: Shape(_v(pos) + np.array([sx, sy, sz]) / 2)
Part.makeCylinder = lambda r, h, pos, d: Shape(_v(pos) + _v(d) * h / 2)
Part.makeSphere = lambda r, c: Shape(_v(c))
Part.makePolygon = lambda pts: Shape()
Part.Face = lambda w: Shape()
sys.modules.update(FreeCAD=App, Part=Part)

tmp = tempfile.mkdtemp()
os.environ["AGV_LOCAL_HEAD"] = os.path.dirname(os.path.dirname(HERE))
os.environ["AGV_BIN_HEAD"] = tmp
import train_spec as S


def run(name):
    g = {"__file__": os.path.join(HERE, name), "__name__": "__main__"}
    exec(compile(open(os.path.join(HERE, name), encoding="utf-8").read(), name, "exec"), g)


built = set()
for pid, _, _ in S.PARTS + [(a, b, c) for a, b, c in S.ASSEMBLIES]:         # the order make would use: parts.d puts members first
    for m in (S.sa_members(pid) if pid.startswith("SA") else []):
        assert m["id"] in built, "%s needs %s built first" % (pid, m["id"])
    os.environ["AGV_PART"] = pid
    run("freecad_build_part.fcmacro")
    built.add(pid)
os.environ.pop("AGV_PART")
files = sorted(os.listdir(os.path.join(tmp, os.path.relpath(HERE, os.environ["AGV_LOCAL_HEAD"]), "parts")))
assert len([f for f in files if f.startswith("P") and f.endswith(".FCStd")]) == len(S.PARTS), files
assert len([f for f in files if f.startswith("SA") and f.endswith(".FCStd")]) == len(S.ASSEMBLIES), files
for d in App.saved.values():                       # every part is built AT the origin: a link overrides the object's Placement
    if d.Name.startswith("P") and d.Name[1:].isdigit():
        sh = d.Objects[0].Shape
        if sh.c is not None and d.Name != "P27":      # the chain is a prism (polygons), centred on its own datum
            assert np.allclose(sh.c, 0), (d.Name, sh.c)
            checked = globals().get('checked', 0) + 1
sa6 = next(d for d in App.saved.values() if d.Name == "SA6")
links = [o for o in sa6.Objects if o.TypeId == "App::Link"]
assert len(links) == 5 and sorted(o.SAId for o in links) == ["SA2", "SA2", "SA4", "SA5", "SA5"]
run("freecad_build_train.fcmacro")
tr = next(d for d in App.saved.values() if d.Name == "train%d" % int(os.environ.get("AGV_TRAIN_N") or S.N_CHASSIS))
tl = [o for o in tr.Objects if o.TypeId == "App::Link"]
assert len(tl) == 5 * int(os.environ.get("AGV_TRAIN_N") or S.N_CHASSIS) and all(o.MjBody and o.SAId for o in tl)
run("freecad_build_train.fcmacro")      # rerun updates in place
assert globals().get("checked", 0) >= 20, "centre check ran on too few parts"
print("macros ok:", len(files), "files,", len(tl), "train links")
