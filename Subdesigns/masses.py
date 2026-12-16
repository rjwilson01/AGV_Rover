"""Mass, centre of mass and inertia of each rigid body, from the BOM mass rules (bom.ITEMS[...]["mass"]) and the part
positions in train_spec.  Feeds MuJoCo <inertial> (gen_mjcf.py) so the sim uses the BOM masses, not density guesses.
All masses are placeholders until real figures replace them; items not drawn (batteries, motors, electronics ...) are not
included yet and are listed as such.   python masses.py  prints the table."""
import math, re
import numpy as np
import bom
import train_spec as S


def _area(poly):
    return abs(sum(x1 * z2 - x2 * z1 for (x1, z1), (x2, z2) in zip(poly, poly[1:] + poly[:1]))) / 2


def volume_mm3(p):
    k = p["kind"]
    if k == "box":
        a, b, c = p["size"]; return a * b * c
    if k == "cyl":
        return math.pi * (p["dia"] / 2) ** 2 * p["length"]
    if k == "tube":
        return math.pi * ((p["od"] / 2) ** 2 - (p["id"] / 2) ** 2) * p["length"]
    if k == "rim":      # barrel + web
        d, t, w, bore = p["dia"], p["barrel_t"], p["web_t"], p["bore"]
        return math.pi * ((d / 2) ** 2 - (d / 2 - t) ** 2) * p["length"] + math.pi * ((d / 2 - t) ** 2 - (bore / 2) ** 2) * w
    if k == "prism":
        return sum(_area(q) for q in p["polys"]) * (p["y1"] - p["y0"])
    if k == "sphere":
        return 4 / 3 * math.pi * (p["dia"] / 2) ** 3
    if k == "cup":   # half spherical shell
        return 2 / 3 * math.pi * (p["ro"] ** 3 - p["ri"] ** 3)
    raise ValueError(k)


def part_id(p):
    return S.part_id(p)


def part_mass_kg(p):
    rule = bom.ITEMS.get(part_id(p), {}).get("mass")
    if not rule:
        return 0.0
    if "kg" in rule:
        return rule["kg"]
    if "density" in rule:
        return rule["density"] * volume_mm3(p) * 1e-9
    if "kg_per_m" in rule:      # 4080 section: per metre of its longest side
        return rule["kg_per_m"] * max(p["size"]) / 1000.0
    return 0.0


def part_inertia_kgm2(p, m):
    """Diagonal inertia about the part's own centre, in the world-aligned axes (parts are axis aligned), SI units."""
    k = p["kind"]
    if k == "box":
        a, b, c = (x * 1e-3 for x in p["size"])
        return np.diag([m / 12 * (b * b + c * c), m / 12 * (a * a + c * c), m / 12 * (a * a + b * b)])
    if k in ("cyl", "tube", "rim"):
        L = p["length"] * 1e-3
        if k in ("cyl", "rim"):
            r2 = (p["dia"] / 2e3) ** 2; axial = 0.5 * m * r2; trans = m / 12 * (3 * r2 + L * L)
        else:
            ro2, ri2 = (p["od"] / 2e3) ** 2, (p["id"] / 2e3) ** 2
            axial = 0.5 * m * (ro2 + ri2); trans = m / 12 * (3 * (ro2 + ri2) + L * L)
        d = {"x": 0, "y": 1, "z": 2}[p["axis"]]
        I = np.full(3, trans); I[d] = axial
        return np.diag(I)
    if k == "sphere":
        return np.eye(3) * (0.4 * m * (p["dia"] / 2e3) ** 2)
    if k == "prism":    # chain: inertia of its bounding box
        xs = [x for q in p["polys"] for x, _ in q]; zs = [z for q in p["polys"] for _, z in q]
        a, b, c = (max(xs) - min(xs)) * 1e-3, (p["y1"] - p["y0"]) * 1e-3, (max(zs) - min(zs)) * 1e-3
        return np.diag([m / 12 * (b * b + c * c), m / 12 * (a * a + c * c), m / 12 * (a * a + b * b)])
    return np.zeros((3, 3))     # cup: treated as a point mass


def centre_mm(p):
    """Centre of mass of a part: its centre, except the chain (centroid of its polygons)."""
    if p["kind"] != "prism":
        return p["center"]
    A = [_area(q) for q in p["polys"]]
    cx = sum(a * sum(x for x, _ in q) / len(q) for a, q in zip(A, p["polys"])) / sum(A)
    cz = sum(a * sum(z for _, z in q) / len(q) for a, q in zip(A, p["polys"])) / sum(A)
    return (cx, p["center"][1], cz)


def body_table(n=S.N_CHASSIS):
    sp = S.build(n)
    out = {}
    for name in sp["order"]:
        bpos = np.array(sp["bodies"][name]["pos"]) * 1e-3
        ms, cs, Is = [], [], []
        for p in sp["parts"]:
            if p["body"] != name:
                continue
            m = part_mass_kg(p)
            if m <= 0:
                continue
            ms.append(m); cs.append(np.array(centre_mm(p)) * 1e-3 - bpos); Is.append(part_inertia_kgm2(p, m))
        M = sum(ms)
        com = sum(m * c for m, c in zip(ms, cs)) / M
        I = np.zeros((3, 3))
        for m, c, Ii in zip(ms, cs, Is):
            d = c - com
            I += Ii + m * (d.dot(d) * np.eye(3) - np.outer(d, d))
        out[name] = dict(mass=M, com=com, inertia=I, world_com_mm=(bpos + com) * 1e3)
    return out


def markdown(n=S.N_CHASSIS):
    t = body_table(n)
    L = ["## Mass and centre of mass by rigid body (PLACEHOLDER masses, drawn parts only)", "",
         "Masses come from the BOM rules (steel density for solid steel shapes, other items placeholders). Batteries, motors, electronics and other undrawn items are not included yet, so the real centre of mass will be different.", "",
         "| Body | Mass kg | CoM in the body frame (mm) | CoM in the build frame (mm) |", "|---|---|---|---|"]
    for k, v in t.items():
        L.append("| %s | %.2f | %.0f, %.0f, %.0f | %.0f, %.0f, %.0f |" % ((k, v["mass"]) + tuple(v["com"] * 1e3) + tuple(v["world_com_mm"])))
    L.append("| **total** | %.2f | | |" % sum(v["mass"] for v in t.values()))
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    print(markdown())
