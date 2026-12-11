"""Single source of truth for the test train (sa4, sa1, sa4, sa1, sa4).

Used by gen_mjcf.py (MuJoCo model), freecad_build_train.fcmacro (FreeCAD geometry)
and test_spec.py.  Units here: millimetres, build pose = straight train, +X rearward,
Z up, ground at z=0.  Chassis 1 leads (forward is -X).

NAMING
  body (rigid, animated)  c1            chassis sa4 (p4, bearings p9, pillow blocks p10, rod p3_a, ball p1)
                          c1lw / c1rw   wheel assembly sa2 (wheel p5, tyre p6, sprocket p7, axle p8)
  sa1 h12 is not a body: the drawbar is rod+ball fixed to c1 and cup+rod fixed to c2, with the
  ball joint in the middle (MuJoCo ball joint between c1 and c2 at the ball centre)
  object (FreeCAD)        <assembly>_<part>[_index]  e.g. c2_p4, c2l_p10_1, c2lw_p6, h12_p3_a, h12_p2
  sa3 (axle assembly)     c1l / c1r  (side l = -Y, facing forward which is -X)
Every object carries the name of the body that moves it, so repeated parts are just
separate objects with unique names.
"""
import math

N_CHASSIS = 3
PITCH = 1080.0          # chassis centre spacing
CH_L, CH_W, CH_H = 600.0, 400.0, 70.0
CH_Z = 225.0            # chassis centre height (underside z=190)
AXLE_Z = 150.0          # wheel radius 150 (300 dia)
BALL_D = 30.0
CUP_T = 2.5             # "slightly more than 2 mm"
ROD_D = 5.0
BALL_OFF = PITCH / 2            # ball centre is half a pitch from each chassis centre
HOLE_D, HOLE_DEPTH = 4.2, 10.0   # M5 tap drill


def _side_y(s):
    return -1.0 if s == "l" else 1.0


def build(n=N_CHASSIS):
    bodies = {}   # name -> dict(pos=[x,y,z] mm, parent, joint)
    parts = []    # dict(name, body, kind, ... , holes)
    order = []

    def body(name, pos, parent, joint):
        bodies[name] = dict(pos=list(pos), parent=parent, joint=joint)
        order.append(name)

    def part(name, bodyname, kind, group, **kw):
        parts.append(dict(name=name, body=bodyname, kind=kind, group=group, **kw))

    for i in range(1, n + 1):
        cx = (i - 1) * PITCH
        c = f"c{i}"
        body(c, (cx, 0, CH_Z), None if i == 1 else f"c{i-1}", "free" if i == 1 else "ball")
        holes = []
        if i > 1:   # front (-X) end face, hole into chassis
            holes.append(((cx - CH_L / 2, 0, CH_Z), (1, 0, 0), HOLE_D, HOLE_DEPTH))
        if i < n:   # rear (+X) end face
            holes.append(((cx + CH_L / 2, 0, CH_Z), (-1, 0, 0), HOLE_D, HOLE_DEPTH))
        part(f"{c}_p4", c, "box", c, center=(cx, 0, CH_Z), size=(CH_L, CH_W, CH_H), holes=holes)
        for s in "lr":
            sy = _side_y(s)
            sa3 = f"{c}{s}"
            wb = f"{c}{s}w"
            wy = sy * 240.0
            body(wb, (cx, wy, AXLE_Z), c, "wheel")
            # sa3 fixed parts in the chassis body: bearings + pillow blocks
            for k, ay in enumerate((110.0, 170.0), 1):
                y = sy * ay
                part(f"{sa3}_p10_{k}", c, "box", sa3, center=(cx, y, AXLE_Z + 10), size=(60, 40, 60), holes=[])
                part(f"{sa3}_p9_{k}", c, "tube", sa3, center=(cx, y, AXLE_Z), axis="y", od=47, id=20, length=40, holes=[])
            # sa2 rotating parts in the wheel body
            part(f"{wb}_p8", wb, "cyl", wb, center=(cx, sy * 185.0, AXLE_Z), axis="y", dia=20, length=190, holes=[])
            part(f"{wb}_p7", wb, "cyl", wb, center=(cx, sy * 200.0, AXLE_Z), axis="y", dia=100, length=10, holes=[])
            part(f"{wb}_p5", wb, "cyl", wb, center=(cx, wy, AXLE_Z), axis="y", dia=270, length=60, holes=[])
            part(f"{wb}_p6", wb, "tube", wb, center=(cx, wy, AXLE_Z), axis="y", od=300, id=270, length=60, holes=[])
    for i in range(1, n):
        j = i + 1
        h = f"h{i}{j}"                       # sa1 (assembly name only, not a body)
        xa = (i - 1) * PITCH + CH_L / 2      # rear face of c_i
        xb = j * PITCH - PITCH - CH_L / 2    # front face of c_j
        bx = (xa + xb) / 2                   # the ball joint is in the middle of the drawbar
        r = BALL_D / 2
        part(f"{h}_p1", f"c{i}", "sphere", h, center=(bx, 0, CH_Z), dia=BALL_D,
             holes=[((bx, 0, CH_Z), (-1, 0, 0), HOLE_D, HOLE_DEPTH)])
        part(f"{h}_p2", f"c{j}", "cup", h, center=(bx, 0, CH_Z), ro=r + CUP_T, ri=r, keep=(1, 0, 0),
             holes=[((bx + r + CUP_T, 0, CH_Z), (-1, 0, 0), ROD_D, CUP_T + 3)])
        part(f"{h}_p3_a", f"c{i}", "cyl", h, center=((xa + bx - r) / 2, 0, CH_Z), axis="x", dia=ROD_D, length=bx - r - xa, holes=[])
        part(f"{h}_p3_b", f"c{j}", "cyl", h, center=((bx + r + CUP_T + xb) / 2, 0, CH_Z), axis="x", dia=ROD_D,
             length=xb - (bx + r + CUP_T), holes=[])
    return dict(bodies=bodies, order=order, parts=parts)


def body_world(spec, name):
    """Build-pose world position of a body frame, mm (orientation identity)."""
    return spec["bodies"][name]["pos"]


if __name__ == "__main__":
    s = build()
    print(len(s["bodies"]), "bodies,", len(s["parts"]), "parts")
