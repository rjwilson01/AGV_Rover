"""FreeCAD geometry from train_spec primitives (shared by the build macros)."""
import FreeCAD as App
import Part

V = App.Vector
AX = {"x": V(1, 0, 0), "y": V(0, 1, 0), "z": V(0, 0, 1)}


def cyl(center, axis, dia, length):
    a = AX[axis]
    return Part.makeCylinder(dia / 2.0, length, V(*center) - a * (length / 2.0), a)


def make_shape(p):
    k = p["kind"]
    c = V(*p["center"])
    if k == "box":
        sx, sy, sz = p["size"]
        sh = Part.makeBox(sx, sy, sz, c - V(sx / 2, sy / 2, sz / 2))
    elif k == "cyl":
        sh = cyl(p["center"], p["axis"], p["dia"], p["length"])
    elif k == "tube":
        sh = cyl(p["center"], p["axis"], p["od"], p["length"]).cut(cyl(p["center"], p["axis"], p["id"], p["length"] + 2))
    elif k == "rim":        # barrel (outer dia, wall barrel_t) + centre web (web_t, width centred) with a hub bore
        a = p["axis"]
        barrel = cyl(p["center"], a, p["dia"], p["length"]).cut(cyl(p["center"], a, p["dia"] - 2 * p["barrel_t"], p["length"] + 2))
        web = cyl(p["center"], a, p["dia"] - 2 * p["barrel_t"] + 1, p["web_t"])
        sh = barrel.fuse(web).cut(cyl(p["center"], a, p["bore"], p["length"] + 2))
    elif k == "sphere":
        sh = Part.makeSphere(p["dia"] / 2.0, c)
    elif k == "cup":
        shell = Part.makeSphere(p["ro"], c).cut(Part.makeSphere(p["ri"], c))
        d = V(*p["keep"])
        big = 4 * p["ro"]
        half = Part.makeBox(big, big, big, c - V(big / 2, big / 2, big / 2) + d * (big / 2))   # half space on the kept side
        sh = shell.common(half)
    elif k == "prism":      # union of polygons in the X-Z plane (p["polys"] = [[(x, z), ...], ...]) extruded from y0 to y1
        sh = None
        for poly in p["polys"]:
            pts = [V(x, p["y0"], z) for (x, z) in poly]
            e = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, p["y1"] - p["y0"], 0))
            sh = e if sh is None else sh.fuse(e)
    else:
        raise ValueError(k)
    for (cc, ss) in p.get("cuts", []):      # rectangular cut-outs (slots, notches): (centre, size)
        sh = sh.cut(Part.makeBox(ss[0], ss[1], ss[2], V(*cc) - V(ss[0] / 2, ss[1] / 2, ss[2] / 2)))
    for (pt, d, dia, depth) in p.get("holes", []):
        dv = V(*d)
        sh = sh.cut(Part.makeCylinder(dia / 2.0, depth, V(*pt) - dv * 0.5, dv))   # start 0.5 mm outside the face
    return sh
