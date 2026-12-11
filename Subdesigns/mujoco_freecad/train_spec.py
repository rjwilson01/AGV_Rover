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
# wheel assembly (SA2) and axle assembly (SA3)
WHEEL_D, WHEEL_W = 270.0, 60.0          # P5 wheel (rim) dia, width
TYRE_OD = 300.0                         # P6 tyre outer dia (inner dia = WHEEL_D, same width)
WHEEL_R = TYRE_OD / 2                   # rolling radius
AXLE_Z = WHEEL_R                        # axle height = wheel radius
SPROCKET_D, SPROCKET_W = 100.0, 10.0    # P7
AXLE_D, AXLE_L = 25.0, 200.0            # P8 live axle: 25 mm keyed bright mild steel, cut ~200-250
BEARING_OD, BEARING_W = 52.0, 40.0      # P9 (bore = AXLE_D, placeholder body of a UCF205 unit)
PB_SIZE = (60.0, 40.0, 60.0)            # P10 pillow block x, y, z
PB_Z_OFF = 10.0                         # pillow block centre above the axle
WHEEL_Y = 240.0                         # wheel centre distance from the chassis centre line
AXLE_Y = 190.0                          # axle centre distance from the centre line
SPROCKET_Y = 200.0
PB_Y = (110.0, 170.0)                   # pillow block / bearing positions from the centre line
# MuJoCo-only settings
BALL_RANGE_DEG = 40.0
BALL_DAMPING = 0.5
FREE_DAMPING = 2.0
WHEEL_DAMPING, WHEEL_ARMATURE, WHEEL_KV = 0.05, 0.01, 2.0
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
            wy = sy * WHEEL_Y
            body(wb, (cx, wy, AXLE_Z), c, "wheel")
            # sa3 fixed parts in the chassis body: bearings + pillow blocks
            for k, ay in enumerate(PB_Y, 1):
                y = sy * ay
                part(f"{sa3}_p10_{k}", c, "box", sa3, center=(cx, y, AXLE_Z + PB_Z_OFF), size=PB_SIZE, holes=[])
                part(f"{sa3}_p9_{k}", c, "tube", sa3, center=(cx, y, AXLE_Z), axis="y", od=BEARING_OD, id=AXLE_D, length=BEARING_W, holes=[])
            # sa2 rotating parts in the wheel body
            part(f"{wb}_p8", wb, "cyl", wb, center=(cx, sy * AXLE_Y, AXLE_Z), axis="y", dia=AXLE_D, length=AXLE_L, holes=[])
            part(f"{wb}_p7", wb, "cyl", wb, center=(cx, sy * SPROCKET_Y, AXLE_Z), axis="y", dia=SPROCKET_D, length=SPROCKET_W, holes=[])
            part(f"{wb}_p5", wb, "cyl", wb, center=(cx, wy, AXLE_Z), axis="y", dia=WHEEL_D, length=WHEEL_W, holes=[])
            part(f"{wb}_p6", wb, "tube", wb, center=(cx, wy, AXLE_Z), axis="y", od=TYRE_OD, id=WHEEL_D, length=WHEEL_W, holes=[])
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


# ---- catalogue: part and sub-assembly definitions (instances taken from the middle chassis c2, hitch h12) ----
PARTS = [  # id, short name, description (as specified), instance in build()
    ("P1", "ball", "One ball joint, drawn as a sphere with a threaded hole.", "h12_p1"),
    ("P2", "cup", "Cup for the ball: a half sphere, slightly more than 2 mm thick, wrapped around the ball, with a threaded hole.", "h12_p2"),
    ("P3", "rod", "5 mm rod with threaded ends: the drawbar. (Threads are not drawn; the rod is plain.)", "h12_p3_a"),
    ("P4", "chassis", "Chassis: a rectangular prism with threaded holes as required.", "c2_p4"),
    ("P5", "wheel", "Wheel.", "c2lw_p5"),
    ("P6", "tyre", "Tyre.", "c2lw_p6"),
    ("P7", "sprocket", "Sprocket.", "c2lw_p7"),
    ("P8", "axle", "Live axle.", "c2lw_p8"),
    ("P9", "bearing", "Bearing.", "c2l_p9_1"),
    ("P10", "pillowblock", "Pillow block.", "c2l_p10_1"),
]
# id, short name, description, origin (instance or body whose position is the origin), members [(subgroup, [spec groups])]
ASSEMBLIES = [
    ("SA1", "drawbar", "SA1 = P3, P1, P2, P3. Rod and ball on one chassis, cup and rod on the next: the ball joint is in the middle of the drawbar.",
     "h12_p1", [("", ["h12"])]),
    ("SA2", "wheel_assembly", "SA2 = P5, P6, P7, P8. Wheel, tyre, sprocket and live axle; one rotating body.",
     "c2lw", [("", ["c2lw"])]),
    ("SA3", "axle_assembly", "SA3 = SA2, 2 x P9, 2 x P10. The wheel assembly with its two bearings and two pillow blocks.",
     "c2l_axle", [("", ["c2l"]), ("SA2", ["c2lw"])]),
    ("SA4", "chassis_assembly", "SA4 = P4, 2 x SA3. The chassis with a left and a right axle assembly.",
     "c2", [("", ["c2"]), ("SA3_l", ["c2l"]), ("SA2_l", ["c2lw"]), ("SA3_r", ["c2r"]), ("SA2_r", ["c2rw"])]),
]
TRAIN = f"Train (default, N_CHASSIS = {N_CHASSIS}): SA4, SA1, SA4, SA1, SA4 for 3; one more SA1, SA4 per extra chassis."


def origin_of(ref, spec):
    if ref == "c2l_axle":
        return [spec["bodies"]["c2"]["pos"][0], 0.0, AXLE_Z]
    for p in spec["parts"]:
        if p["name"] == ref:
            return list(p["center"])
    return list(spec["bodies"][ref]["pos"])


def parts_markdown():
    L = ["# Parts and sub-assemblies", "",
         "Test train for the MuJoCo to FreeCAD link. Strength of materials and assembly fits are ignored. P = part, SA = sub-assembly.", "",
         "## Parts", ""]
    for pid, nm, desc, _ in PARTS:
        L.append(f"- **{pid}** ({nm}): {desc}")
    L += ["", "## Sub-assemblies", ""]
    for sid, nm, desc, _, _ in ASSEMBLIES:
        L.append(f"- **{sid}** ({nm}): {desc}")
    L += ["", TRAIN, "",
          "## Placeholder sizes (mm), all editable in train_spec.py", "",
          f"- Chassis P4 {CH_L:g} x {CH_W:g} x {CH_H:g}; chassis spacing {PITCH:g}; M5 holes (tap drill {HOLE_D}) {HOLE_DEPTH:g} deep.",
          f"- Ball P1 {BALL_D:g} dia; cup P2 {CUP_T} thick; rod P3 {ROD_D:g} dia.",
          f"- Wheel P5 {WHEEL_D:g} dia x {WHEEL_W:g}; tyre P6 {TYRE_OD:g} OD x {WHEEL_D:g} ID x {WHEEL_W:g}; sprocket P7 {SPROCKET_D:g} dia x {SPROCKET_W:g}; axle P8 {AXLE_D:g} dia x {AXLE_L:g}; bearing P9 {BEARING_OD:g} OD x {AXLE_D:g} ID x {BEARING_W:g}; pillow block P10 {PB_SIZE[0]:g} x {PB_SIZE[1]:g} x {PB_SIZE[2]:g}.",
          f"- Chassis count in the test train: {N_CHASSIS}. Wheel rolling radius {WHEEL_R:g}.",
          "", "## Files", "",
          "One .FCStd per part and per sub-assembly (named like `P1_ball.FCStd`, `SA3_axle_assembly.FCStd`) is made by `freecad_build_parts.fcmacro`. Each file has its part at its own origin (assemblies at the origin given by the assembly's own datum: SA1 ball centre, SA2 wheel centre, SA3 axle at chassis centre line, SA4 chassis centre). Parts inside a sub-assembly are copies, not links.",
          ""]
    return "\n".join(L)


if __name__ == "__main__":
    s = build()
    print(len(s["bodies"]), "bodies,", len(s["parts"]), "parts")
