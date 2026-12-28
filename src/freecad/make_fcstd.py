"""
Builds models/freecad/keyfob_jacket.FCStd: flat-pattern solid (with bend lines) plus the folded
jacket and the positioned keyfob as meshes for a visual fit check.
    /Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd src/freecad/make_fcstd.py
(run from the repo root, after src/jacket/make_jacket.py and src/blender/blender_fold.py)
"""
import json, os
import FreeCAD as App, Part, Mesh

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) \
    if "__file__" in globals() else os.getcwd()
BUILD = os.path.join(ROOT, "build")
STL_DIR = os.path.join(ROOT, "models", "stl")
FC_DIR = os.path.join(ROOT, "models", "freecad")
os.makedirs(FC_DIR, exist_ok=True)
g = json.load(open(os.path.join(BUILD, "flat_geometry.json")))
doc = App.newDocument("keyfob_jacket")
V = lambda p: App.Vector(p[0], p[1], 0)
wires = [Part.makePolygon([V(p) for p in pl] + ([V(pl[0])] if pl[0] != pl[-1] else [])) for pl in g["cut"]]
wires.sort(key=lambda w: -Part.Face(w).Area)
face = Part.Face(wires[0])
for w in wires[1:]:
    face = face.cut(Part.Face(w))
flat = doc.addObject("Part::Feature", "FlatPattern")
flat.Shape = face.extrude(App.Vector(0, 0, g["t"]))
flat.Placement.Base = App.Vector(0, 80, 0)
for name, key in (("BendLines_UP", "up"), ("BendLines_DOWN", "down")):
    o = doc.addObject("Part::Feature", name)
    o.Shape = Part.Compound([Part.makeLine(App.Vector(a[0], a[1], g["t"] + 0.01), App.Vector(b[0], b[1], g["t"] + 0.01))
                             for a, b in g[key]])
    o.Placement.Base = App.Vector(0, 80, 0)
for name, fn in (("JacketFolded", "jacket_folded.stl"), ("KeyfobInJacket", "fob_in_jacket.stl")):
    m = doc.addObject("Mesh::Feature", name)
    m.Mesh = Mesh.Mesh(os.path.join(STL_DIR, fn))
doc.recompute()
dst = os.path.join(FC_DIR, "keyfob_jacket.FCStd")
if os.path.exists(dst):
    os.remove(dst)          # saveAs over an existing file would leave a .FCBak backup
doc.saveAs(dst)
print("saved FCStd; flat solid volume %.1f mm3" % flat.Shape.Volume)
