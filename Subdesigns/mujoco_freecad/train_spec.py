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


# ---------------------------------------------------------------------------------------------
# Sub-assemblies are functions.  Each returns its parts in its OWN local frame (origin noted on
# each one); a parent places an instance with place().  The train (build) and the SA files
# (sa_local) both call these, so each sub-assembly is defined once.
#   path   = labels of the sub-assemblies a part sits in (used for grouping)
#   prefix = instance name, e.g. "c2l"; part names are prefix + "_" + local name
# ---------------------------------------------------------------------------------------------
def _part(prefix, local, body, path, kind, **kw):
    return dict(name=f"{prefix}_{local}", body=body, kind=kind, group=prefix, path=tuple(path), holes=[], **kw)


def place(parts, off=(0.0, 0.0, 0.0), mirror_y=False, add_path=None):
    """Copy parts into a parent frame: optional mirror in y (local +y outboard becomes -y), then translate."""
    my = -1.0 if mirror_y else 1.0
    out = []
    for p in parts:
        q = dict(p)
        c = p["center"]
        q["center"] = (c[0] + off[0], my * c[1] + off[1], c[2] + off[2])
        q["holes"] = [((pt[0] + off[0], my * pt[1] + off[1], pt[2] + off[2]), (d[0], my * d[1], d[2]), dia, dep)
                      for (pt, d, dia, dep) in p["holes"]]
        if "keep" in p:
            k = p["keep"]
            q["keep"] = (k[0], my * k[1], k[2])
        if add_path:
            q["path"] = (add_path,) + tuple(p["path"])
        out.append(q)
    return out


def sa2(prefix, body, path=()):
    """SA2 wheel assembly: P5 wheel, P6 tyre, P7 sprocket, P8 axle.  Origin: wheel centre. Local +y is outboard."""
    ay, sy_ = AXLE_Y - WHEEL_Y, SPROCKET_Y - WHEEL_Y     # axle and sprocket centres relative to the wheel
    return [
        _part(prefix, "p8", body, path, "cyl", center=(0, ay, 0), axis="y", dia=AXLE_D, length=AXLE_L),
        _part(prefix, "p7", body, path, "cyl", center=(0, sy_, 0), axis="y", dia=SPROCKET_D, length=SPROCKET_W),
        _part(prefix, "p5", body, path, "cyl", center=(0, 0, 0), axis="y", dia=WHEEL_D, length=WHEEL_W),
        _part(prefix, "p6", body, path, "tube", center=(0, 0, 0), axis="y", od=TYRE_OD, id=WHEEL_D, length=WHEEL_W),
    ]


def sa3(prefix, body, path=()):
    """SA3 axle support (rigid, fixed to the chassis): 2 x P9 bearing + 2 x P10 pillow block, one side.
    Origin: axle height on the chassis centre line. Local +y is outboard."""
    parts = []
    for k, ay in enumerate(PB_Y, 1):
        parts.append(_part(prefix, f"p10_{k}", body, path, "box", center=(0, ay, PB_Z_OFF), size=PB_SIZE))
        parts.append(_part(prefix, f"p9_{k}", body, path, "tube", center=(0, ay, 0), axis="y", od=BEARING_OD,
                           id=AXLE_D, length=BEARING_W))
    return parts


def _half_gap():
    return (PITCH - CH_L) / 2                # chassis end face to the ball joint centre


def sa1r(prefix, body, path=()):
    """SA1R rear drawbar half (rigid, fixed to the chassis): P3 rod + P1 ball.  Origin: ball centre; the chassis is at -x."""
    r = BALL_D / 2
    ball = _part(prefix, "p1", body, path, "sphere", center=(0, 0, 0), dia=BALL_D)
    ball["holes"] = [((0, 0, 0), (-1, 0, 0), HOLE_D, HOLE_DEPTH)]
    L = _half_gap() - r
    rod = _part(prefix, "p3_r", body, path, "cyl", center=(-r - L / 2, 0, 0), axis="x", dia=ROD_D, length=L)
    return [ball, rod]


def sa1f(prefix, body, path=()):
    """SA1F front drawbar half (rigid, fixed to the chassis): P2 cup + P3 rod.  Origin: cup (ball) centre; the chassis is at +x."""
    r = BALL_D / 2
    x0 = r + CUP_T                           # cup apex
    cup = _part(prefix, "p2", body, path, "cup", center=(0, 0, 0), ro=r + CUP_T, ri=r, keep=(1, 0, 0))
    cup["holes"] = [((x0, 0, 0), (-1, 0, 0), ROD_D, CUP_T + 3)]
    L = _half_gap() - x0
    rod = _part(prefix, "p3_f", body, path, "cyl", center=(x0 + L / 2, 0, 0), axis="x", dia=ROD_D, length=L)
    return [cup, rod]


def sa4(prefix, path=()):
    """SA4 chassis body, type A (rigid): P4 + 2 x SA3 + SA1R + SA1F.  Origin: chassis centre.  MuJoCo body = `prefix`.
    Every chassis carries both drawbar halves (rod+ball at the rear, cup+rod at the front); the ball joint
    between two chassis is where the rear ball of one meets the front cup of the next."""
    p4 = _part(prefix, "p4", prefix, path, "box", center=(0, 0, 0), size=(CH_L, CH_W, CH_H))
    p4["holes"] = [((-CH_L / 2, 0, 0), (1, 0, 0), HOLE_D, HOLE_DEPTH), ((CH_L / 2, 0, 0), (-1, 0, 0), HOLE_D, HOLE_DEPTH)]
    parts = [p4]
    for s in "lr":
        parts += place(sa3(prefix + s, prefix, tuple(path) + ("SA3_" + s,)), (0, 0, AXLE_Z - CH_Z), mirror_y=(s == "l"))
    parts += place(sa1r(prefix, prefix, tuple(path) + ("SA1R",)), (PITCH / 2, 0, 0))
    parts += place(sa1f(prefix, prefix, tuple(path) + ("SA1F",)), (-PITCH / 2, 0, 0))
    return parts


def sa_local(sid):
    """Sub-assembly by id, in its own local frame (for the SA files)."""
    return {"SA1R": lambda: sa1r("r", "c"), "SA1F": lambda: sa1f("f", "c"), "SA2": lambda: sa2("w", "w"),
            "SA3": lambda: sa3("a", "c"), "SA4": lambda: sa4("c")}[sid]()


def build(n=N_CHASSIS):
    bodies = {}   # name -> dict(pos=[x,y,z] mm, parent, joint)
    parts = []    # dict(name, body, kind, ..., holes)
    order = []

    def body(name, pos, parent, joint):
        bodies[name] = dict(pos=list(pos), parent=parent, joint=joint)
        order.append(name)

    for i in range(1, n + 1):
        cx = (i - 1) * PITCH
        c = f"c{i}"
        body(c, (cx, 0, CH_Z), None if i == 1 else f"c{i-1}", "free" if i == 1 else "ball")
        parts += place(sa4(c), (cx, 0, CH_Z))
        for s_ in "lr":
            wb = f"{c}{s_}w"
            body(wb, (cx, _side_y(s_) * WHEEL_Y, AXLE_Z), c, "wheel")
            parts += place(sa2(wb, wb), (cx, _side_y(s_) * WHEEL_Y, AXLE_Z), mirror_y=(s_ == "l"))
    return dict(bodies=bodies, order=order, parts=parts)


def body_world(spec, name):
    """Build-pose world position of a body frame, mm (orientation identity)."""
    return spec["bodies"][name]["pos"]


# ---- catalogue: part and sub-assembly definitions (instances taken from the middle chassis c2, hitch h12) ----
PARTS = [  # id, short name, description (as specified), instance in build()
    ("P1", "ball", "One ball joint, drawn as a sphere with a threaded hole.", "c2_p1"),
    ("P2", "cup", "Cup for the ball: a half sphere, slightly more than 2 mm thick, wrapped around the ball, with a threaded hole.", "c2_p2"),
    ("P3", "rod", "5 mm rod with threaded ends: the drawbar. (Threads are not drawn; the rod is plain.)", "c2_p3_r"),
    ("P4", "chassis", "Chassis: a rectangular prism with threaded holes as required.", "c2_p4"),
    ("P5", "wheel", "Wheel.", "c2lw_p5"),
    ("P6", "tyre", "Tyre.", "c2lw_p6"),
    ("P7", "sprocket", "Sprocket.", "c2lw_p7"),
    ("P8", "axle", "Live axle.", "c2lw_p8"),
    ("P9", "bearing", "Bearing.", "c2l_p9_1"),
    ("P10", "pillowblock", "Pillow block.", "c2l_p10_1"),
]
# id, short name, description, origin (instance or body whose position is the origin), members [(subgroup, [spec groups])]
ASSEMBLIES = [  # id, short name, description (parts come from sa_local(id)).  Every one is a RIGID unit.
    ("SA1R", "drawbar_rear", "SA1R = P3, P1. Rear drawbar half: rod and ball, bolted to the chassis. With SA1F it makes the SA1 drawbar; the ball joint in the middle is the articulation between chassis."),
    ("SA1F", "drawbar_front", "SA1F = P2, P3. Front drawbar half: cup and rod, bolted to the chassis."),
    ("SA2", "wheel_assembly", "SA2 = P5, P6, P7, P8. Wheel, tyre, sprocket and live axle; one rotating rigid body."),
    ("SA3", "axle_support", "SA3 = 2 x P9, 2 x P10. One side's two bearings and two pillow blocks, fixed to the chassis."),
    ("SA4", "chassis_assembly", "SA4 = P4, 2 x SA3, SA1R, SA1F. The rigid chassis body (type A: drawbar halves bolted on)."),
]
TRAIN = f"Train (default, N_CHASSIS = {N_CHASSIS}): SA4 chassis x {N_CHASSIS} (each with SA1R, SA1F, 2 x SA3) and 2 x SA2 wheel per chassis. Articulation (MuJoCo joints) is between SA4 chassis (ball joint in the drawbar) and between SA4 and SA2 (wheel spin). The original SA1 drawbar is split into SA1R + SA1F so every unit is rigid."


def parts_markdown():
    L = ["# Parts and sub-assemblies", "",
         "Test train for the MuJoCo to FreeCAD link. Strength of materials and assembly fits are ignored. P = part, SA = sub-assembly.", "",
         "## Parts", ""]
    for pid, nm, desc, _ in PARTS:
        L.append(f"- **{pid}** ({nm}): {desc}")
    L += ["", "## Sub-assemblies", ""]
    for sid, nm, desc in ASSEMBLIES:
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
