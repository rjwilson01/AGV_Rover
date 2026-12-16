"""Generate the MuJoCo model of the test train from train_spec.py.
usage: python gen_mjcf.py [n_chassis] [--gravity] [-o mjmodel.xml]
Default is zero gravity and no ground, a motion test for the FreeCAD link."""
import sys
import xml.etree.ElementTree as ET
import train_spec as S
import masses

M = 1e-3
# FreeCAD holds every part; MuJoCo only needs the articulated bodies (one per rigid sub-assembly instance, see train_spec.build()
# "instances") with their mass from the BOM.  The few geoms kept are just enough to see and collide: the frame and the tyre.
COLLIDE = {"P4", "P11", "P12", "P6"}      # rails, cross member and tyre touch the floor
GEOMS = COLLIDE | {"P5"}                  # plus the rim, so the wheel's spin shows in the viewer


def fmt(v):
    return " ".join(f"{x * M:.6g}" for x in v)


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def geom_for(p, bpos, collide):
    c = sub(p["center"] if "center" in p else (0, 0, 0), bpos)
    k = p["kind"]
    attrs = {"name": p["name"]}
    if not collide:
        attrs.update(contype="0", conaffinity="0")
    if k == "box":
        attrs.update(type="box", pos=fmt(c), size=fmt([s / 2 for s in p["size"]]))
    elif k in ("cyl", "tube", "rim"):
        d = p["od"] if k == "tube" else p["dia"]
        h = p["length"] / 2
        ax = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[p["axis"]]
        a = [c[i] - ax[i] * h for i in range(3)]
        b = [c[i] + ax[i] * h for i in range(3)]
        attrs.update(type="cylinder", fromto=f"{fmt(a)} {fmt(b)}", size=f"{d / 2 * M:.6g}")
    elif k == "sphere":
        attrs.update(type="sphere", pos=fmt(c), size=f"{p['dia'] / 2 * M:.6g}")
    else:
        return None   # cups and the chain: drawing only
    return attrs


def main(n=S.N_CHASSIS, gravity=False):
    sp = S.build(n)
    B = sp["bodies"]
    mt = masses.body_table(n)
    kids = {}
    for name in sp["order"]:
        kids.setdefault(B[name]["parent"], []).append(name)
    root = ET.Element("mujoco", model=f"train{n}")
    ET.SubElement(root, "compiler", angle="degree", autolimits="true")
    ET.SubElement(root, "option", timestep="0.002", gravity="0 0 -9.81" if gravity else "0 0 0")
    wb = ET.SubElement(root, "worldbody")
    if gravity:
        ET.SubElement(wb, "geom", name="floor", type="plane", size="20 20 0.1")
    by_body = {}
    for p in sp["parts"]:
        by_body.setdefault(p["body"], []).append(p)

    def emit(parent_el, name, parent_pos):
        b = B[name]
        e = ET.SubElement(parent_el, "body", name=name, pos=fmt(sub(b["pos"], parent_pos)))
        if name in mt:      # explicit mass, centre of mass and inertia from the BOM rules; geoms then add nothing
            m = mt[name]
            I = m["inertia"]
            ET.SubElement(e, "inertial", pos=" ".join(f"{x:.6g}" for x in m["com"]), mass=f"{m['mass']:.6g}",
                          fullinertia=" ".join(f"{x:.6g}" for x in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])))
        j = b["joint"]
        if j == "free":
            ET.SubElement(e, "joint", name=f"{name}_free", type="free", damping=f"{S.FREE_DAMPING:g}")
        elif j == "ball":   # pivot at the ball in the middle of the drawbar, half a pitch ahead
            ET.SubElement(e, "joint", name=f"{name}_ball", type="ball", pos=fmt((-S.BALL_OFF, 0, 0)),
                          range=f"0 {S.BALL_RANGE_DEG:g}", damping=f"{S.BALL_DAMPING:g}")
        elif j == "wheel":
            ET.SubElement(e, "joint", name=f"{name}_spin", type="hinge", axis="0 1 0", damping=f"{S.WHEEL_DAMPING:g}", armature=f"{S.WHEEL_ARMATURE:g}")
        for p in by_body.get(name, []):
            collide = gravity and S.part_id(p) in COLLIDE
            g = geom_for(p, b["pos"], collide) if S.part_id(p) in GEOMS else None
            if g:
                ET.SubElement(e, "geom", **g)
        for ch in kids.get(name, []):
            emit(e, ch, b["pos"])
        return e

    for top in kids.get(None, []):
        emit(wb, top, [0, 0, 0])
    act = ET.SubElement(root, "actuator")
    for name in sp["order"]:
        if B[name]["joint"] == "wheel":
            ET.SubElement(act, "velocity", name=f"{name}_drive", joint=f"{name}_spin", kv=f"{S.WHEEL_KV:g}")
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


if __name__ == "__main__":
    argv = sys.argv[1:]
    out = None
    if "-o" in argv:
        k = argv.index("-o")
        out = argv[k + 1]
        del argv[k:k + 2]
    args = [a for a in argv if not a.startswith("--")]
    text = main(int(args[0]) if args else S.N_CHASSIS, "--gravity" in argv)
    if out:
        with open(out, "w", encoding="utf-8", newline="\n") as f:
            f.write(text + "\n")
    else:
        print(text)
