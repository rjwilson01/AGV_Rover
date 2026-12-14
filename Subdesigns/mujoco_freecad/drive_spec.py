"""Drive layout: 4080 frame, sliding motor plates with jack screws, chain drive, axle assemblies.

Same part-dict format as train_spec.py (kinds box / cyl / tube, plus "prism"; boxes may carry "cuts"),
so fc_shapes.make_shape draws them.  Units mm.  Build pose: +X rearward, +Y = right (side r), Z up, ground z=0.
Every dimension below is a PLACEHOLDER to be replaced by the real part; datasheet-derived ones are marked.

LAYOUT (plan view, right = +Y).  Two independent drives, point-symmetric about the frame centre:
  right drive: plate on the +X half, motor shaft pointing +Y, drives the right wheel
  left drive : the same turned 180 degrees about Z (plate on the -X half, shaft pointing -Y)
  axle line  : X = 0, under the central 4080 cross member
  chain plane: X-Z plane at Y = SPR_Y, descending from the drive sprocket (on the plate) to the axle sprocket
  jack screw : on the cross member, pushing the plate away from the axle line (+X for the right drive);
               the chain pull (towards the axle) is taken by the screws in compression, the T-nut bolts only clamp.

OPEN POINTS THE MODEL MAKES VISIBLE (see README "Drive layout"):
  1. Outer bearing sits on a drop plate whose normal is the axle direction, so it must be a FLANGE unit, not a
     pillow block (a pillow block's axis is parallel to its base).  The inner bearing is a pillow block on a drop
     plate hung from the cross member (normal X), where a pillow block does fit.
  2. The EG34-G20 gearbox mounts by its OUTPUT flange (a face normal to the shaft), so a vertical upstand carries it.
  3. The gearbox output shaft is only 40 mm: the model uses a longer shaft p18 so the outboard bearing can sit beyond
     the sprocket.  That needs a coupled extension or a custom shaft.
"""
import math

# ---- frame: 4 edge rails (80 vertical) + 1 central cross member (80 horizontal) ----
RAIL_W, RAIL_H = 40.0, 80.0             # edge rails: 40 wide, 80 tall
CROSS_W, CROSS_H = 80.0, 40.0           # central member: 80 wide (X), 40 tall (Z)
FRAME_L, FRAME_W = 900.0, 480.0         # outer size, X by Y
FRAME_Z0 = 230.0                        # underside of the edge rails (chain clears the cross member by about 11 mm here)
FRAME_Z1 = FRAME_Z0 + RAIL_H            # 310 = top of rails and of the cross member (flush)

# ---- wheel and axle (wheel numbers as in train_spec) ----
WHEEL_D, WHEEL_W, TYRE_OD = 270.0, 60.0, 300.0
AXLE_Z = TYRE_OD / 2                    # 150
AXLE_D = 25.0
WHEEL_Y = 335.0                         # wheel centre (right side)
HUB_D, HUB_L = 60.0, 80.0
AXLE_Y0, AXLE_Y1 = 55.0, 375.0
SPR_Y = 135.0                           # drive and axle sprockets share this Y (chain plane)
# chain 08B-1 (ISO 606 simplex, as design.xml): pitch 12.7, roller 8.51, inner width 7.75, plate height about 12
CHAIN_P = 12.7
CHAIN_W = 7.75                          # drawn chain width (between the inner plates)
N_DRIVE, N_AXLE = 18, 36                # 2:1 chain ratio: 20:1 gearbox x 2 = 40:1 overall
D_DRIVE = CHAIN_P / math.sin(math.pi / N_DRIVE)     # pitch diameters: about 73.1 and 145.7
D_AXLE = CHAIN_P / math.sin(math.pi / N_AXLE)
OD_DRIVE = CHAIN_P * (0.6 + 1.0 / math.tan(math.pi / N_DRIVE))   # outside diameters: about 79.6 and 152.2 (drawn)
OD_AXLE = CHAIN_P * (0.6 + 1.0 / math.tan(math.pi / N_AXLE))
SPR_W = 7.2                             # tooth thickness
CHAIN_T = 12.0                          # drawn chain band thickness (radial = link plate height)

# ---- bearings and drop plates ----
DP_T = 10.0
OUT_DP_Y = (FRAME_W / 2, FRAME_W / 2 + DP_T)                      # outer drop plate on the outside face of the rail: 240..250
OUT_DP_X, OUT_DP_Z = 100.0, (110.0, 250.0)                         # width in X, z range
FLANGE = (95.0, 15.0, 95.0)             # flange unit plate x, y, z
FLANGE_BODY = (52.0, 25.0)              # insert OD, length (y)
IN_BRG_Y = 80.0                         # inner pillow block centre Y
PB = (65.0, 38.0, 60.0)                 # pillow block x (height, base at the drop plate), y, z
PB_H = 40.0                             # centre height (axis to base)
IN_DP = dict(x=(CROSS_W / 2, CROSS_W / 2 + DP_T), y=(50.0, 110.0), z=(110.0, FRAME_Z1 - 20.0))   # hung on the +x face of the member

# ---- drive plate ----
PLATE_T = 10.0
PLATE_X = (20.0, 440.0)                 # starts on the cross member, ends on the end rail
PLATE_Y = (-230.0, 230.0)
PLATE_Z0 = FRAME_Z1
PLATE_Z1 = PLATE_Z0 + PLATE_T
SLOT_W = 8.5                            # M8 clearance
SLOT_TRAVEL = 36.0                      # plate travel along X
BOLT_X = (100.0, 250.0, 400.0)
BOLT_Y = (-220.0, 220.0)                # centre of the long rails
# motor and gearbox (datasheets): JK86BLS125-X015 85.8 sq x 138.5; EG34-G20 90 sq x 132, shaft dia 20 x 40
MOTOR = (85.8, 138.5)
GBOX = (90.0, 132.0)
AXIS_Z = PLATE_Z1 + GBOX[0] / 2         # shaft height: gearbox sits on the plate
UPSTAND_Y = (100.0, 112.0)              # vertical plate carrying the gearbox output flange
SHAFT_D = 20.0
SHAFT_Y1 = 195.0
BRG_Y = 175.0                           # outboard bearing centre Y
BRG = dict(x=100.0, y=38.0, top=33.3)   # outboard pillow block: base length across the shaft, width along it, height above the axis (UCP204 style)
JACK_D = 10.0
XS = 350.0                              # drive sprocket X from the axle line (set by the plate position; 350 keeps the chain off the cross member)


def _part(prefix, local, body, path, kind, **kw):
    return dict(name=f"{prefix}_{local}", body=body, kind=kind, group=prefix, path=tuple(path), holes=[], **kw)


def chain_geometry(xs=XS):
    """External tangent runs between the axle sprocket (0, AXLE_Z) and the drive sprocket (xs, AXIS_Z), in the X-Z plane.
    Returns (runs, axle_circle, drive_circle); each run is ((x1,z1),(x2,z2)) from the axle to the drive sprocket."""
    c1, r1 = (0.0, AXLE_Z), D_AXLE / 2
    c2, r2 = (xs, AXIS_Z), D_DRIVE / 2
    dx, dz = c2[0] - c1[0], c2[1] - c1[1]
    D = math.hypot(dx, dz)
    phi = math.atan2(dz, dx)
    beta = math.acos((r2 - r1) / D)
    runs = []
    for s in (+1, -1):
        th = phi + s * beta
        n = (math.cos(th), math.sin(th))
        runs.append(((c1[0] - r1 * n[0], c1[1] - r1 * n[1]), (c2[0] - r2 * n[0], c2[1] - r2 * n[1])))
    return runs, (c1, r1), (c2, r2)


def chain_angle_deg(xs=XS):
    return math.degrees(math.atan2(AXIS_Z - AXLE_Z, xs))


def _band(run, t=CHAIN_T):
    (x1, z1), (x2, z2) = run
    L = math.hypot(x2 - x1, z2 - z1)
    nx, nz = -(z2 - z1) / L * t / 2, (x2 - x1) / L * t / 2          # half the band thickness, perpendicular to the run
    return [(x1 + nx, z1 + nz), (x2 + nx, z2 + nz), (x2 - nx, z2 - nz), (x1 - nx, z1 - nz)]


def frame(prefix="c1", path=("FRAME",)):
    """Four edge rails (80 vertical) and the central 4080 (80 horizontal) above the axle line."""
    L, W = FRAME_L, FRAME_W
    zc = FRAME_Z0 + RAIL_H / 2
    parts = []
    for k, sy in enumerate((-1.0, 1.0), 1):                          # long rails along X
        parts.append(_part(prefix, f"p11_{k}", prefix, path, "box", center=(0, sy * (W / 2 - RAIL_W / 2), zc), size=(L, RAIL_W, RAIL_H)))
    for k, sx in enumerate((-1.0, 1.0), 3):                          # end rails along Y, between the long rails
        parts.append(_part(prefix, f"p11_{k}", prefix, path, "box", center=(sx * (L / 2 - RAIL_W / 2), 0, zc), size=(RAIL_W, W - 2 * RAIL_W, RAIL_H)))
    parts.append(_part(prefix, "p12", prefix, path, "box", center=(0, 0, FRAME_Z1 - CROSS_H / 2), size=(CROSS_W, W - 2 * RAIL_W, CROSS_H)))
    return parts


def drive_plate(prefix="c1r", body="c1", path=("DRIVE_R",), xs=XS):
    """Right drive (+X half): plate with slots, motor, gearbox, upstand, sprocket, shaft, bearing, jack screw, pad, bracket, chain.
    The left drive is this turned 180 degrees about Z (see turned())."""
    ymid = (PLATE_Y[0] + PLATE_Y[1]) / 2
    runs, ax, dr = chain_geometry(xs)
    # chain slot: where the runs cross the plate; in X it spans both runs, in Y it is the chain width plus clearance
    def x_at(run, z):
        (x1, z1), (x2, z2) = run
        return x1 + (z - z1) * (x2 - x1) / (z2 - z1)
    xa = [x_at(r, z) for r in runs for z in (PLATE_Z0, PLATE_Z1)]
    slot_x0, slot_x1 = min(xa) - 12.0, max(xa) + 12.0
    slot_y0, slot_y1 = SPR_Y - 15.0, SPR_Y + 15.0
    cuts = [((slot_x0 + slot_x1) / 2, (slot_y0 + slot_y1) / 2, PLATE_Z0 + PLATE_T / 2),
            (slot_x1 - slot_x0, slot_y1 - slot_y0, PLATE_T + 2)]
    cut_list = [cuts]
    # slotted T-nut bolt holes (slots along X = the sliding direction)
    for bx in BOLT_X:
        for by in BOLT_Y:
            cut_list.append([(bx, by, PLATE_Z0 + PLATE_T / 2), (SLOT_TRAVEL + SLOT_W, SLOT_W, PLATE_T + 2)])
    # jack screw cut-out at the cross member edge, in line with the chain slot
    jx0, jx1 = PLATE_X[0] - 1.0, 80.0
    cut_list.append([((jx0 + jx1) / 2, SPR_Y, PLATE_Z0 + PLATE_T / 2), (jx1 - jx0, 40.0, PLATE_T + 2)])
    plate = _part(prefix, "p13", body, path, "box",
                  center=((PLATE_X[0] + PLATE_X[1]) / 2, ymid, PLATE_Z0 + PLATE_T / 2),
                  size=(PLATE_X[1] - PLATE_X[0], PLATE_Y[1] - PLATE_Y[0], PLATE_T))
    plate["cuts"] = [(c, s) for (c, s) in cut_list]
    parts = [plate]
    # gearbox on the plate, motor behind it; shaft points +Y
    gy1 = UPSTAND_Y[0]                                               # output flange face
    parts.append(_part(prefix, "p15", body, path, "box", center=(xs, gy1 - GBOX[1] / 2, AXIS_Z), size=(GBOX[0], GBOX[1], GBOX[0])))
    parts.append(_part(prefix, "p14", body, path, "box", center=(xs, gy1 - GBOX[1] - MOTOR[1] / 2, AXIS_Z), size=(MOTOR[0], MOTOR[1], MOTOR[0])))
    up = _part(prefix, "p16", body, path, "box", center=(xs, (UPSTAND_Y[0] + UPSTAND_Y[1]) / 2, PLATE_Z1 + 60.0),
               size=(130.0, UPSTAND_Y[1] - UPSTAND_Y[0], 120.0))
    up["holes"] = [((xs, UPSTAND_Y[0], AXIS_Z), (0, 1, 0), 26.0, UPSTAND_Y[1] - UPSTAND_Y[0] + 1.0)]   # shaft boss hole (flange bolts not drawn)
    parts.append(up)
    parts.append(_part(prefix, "p18", body, path, "cyl", center=(xs, (UPSTAND_Y[1] + SHAFT_Y1) / 2, AXIS_Z), axis="y", dia=SHAFT_D,
                       length=SHAFT_Y1 - UPSTAND_Y[1]))
    parts.append(_part(prefix, "p17", body, path, "cyl", center=(xs, SPR_Y, AXIS_Z), axis="y", dia=OD_DRIVE, length=SPR_W))
    h19 = AXIS_Z + BRG["top"] - PLATE_Z1                                                              # base on the plate (riser included)
    parts.append(_part(prefix, "p19", body, path, "box", center=(xs, BRG_Y, PLATE_Z1 + h19 / 2), size=(BRG["x"], BRG["y"], h19)))
    # jack screw: bracket on the cross member top, screw along +X to the pad on the plate
    bz = FRAME_Z1 + 30.0
    parts.append(_part(prefix, "p21", body, path, "box", center=(20.0, SPR_Y, FRAME_Z1 + 30.0), size=(40.0, 40.0, 60.0)))
    parts.append(_part(prefix, "p20", body, path, "cyl", center=(60.0, SPR_Y, bz + 10.0), axis="x", dia=JACK_D, length=40.0))
    parts.append(_part(prefix, "p22", body, path, "box", center=(90.0, SPR_Y, PLATE_Z1 + 25.0), size=(20.0, 40.0, 50.0)))
    # chain: two bands in the chain plane
    for k, run in enumerate(runs, 1):
        parts.append(_part(prefix, f"p28_{k}", body, path, "prism", poly=_band(run), y0=SPR_Y - CHAIN_W / 2, y1=SPR_Y + CHAIN_W / 2, center=(0, SPR_Y, 0)))
    return parts


def axle(prefix="c1rw", body="c1rw", path=("AXLE_R",)):
    """Right axle assembly: tyre, rim, hub, axle shaft, 36T sprocket, outer flange bearing + drop plate, inner pillow block + drop plate.
    The wheel parts sit in `body`; the drop plates and bearings are rigid with the frame (body c1)."""
    P = []
    P.append(_part(prefix, "p8", body, path, "cyl", center=(0, (AXLE_Y0 + AXLE_Y1) / 2, AXLE_Z), axis="y", dia=AXLE_D, length=AXLE_Y1 - AXLE_Y0))
    P.append(_part(prefix, "p7", body, path, "cyl", center=(0, SPR_Y, AXLE_Z), axis="y", dia=OD_AXLE, length=SPR_W))
    P.append(_part(prefix, "p5", body, path, "cyl", center=(0, WHEEL_Y, AXLE_Z), axis="y", dia=WHEEL_D, length=WHEEL_W))
    P.append(_part(prefix, "p6", body, path, "tube", center=(0, WHEEL_Y, AXLE_Z), axis="y", od=TYRE_OD, id=WHEEL_D, length=WHEEL_W))
    P.append(_part(prefix, "p27", body, path, "cyl", center=(0, WHEEL_Y, AXLE_Z), axis="y", dia=HUB_D, length=HUB_L))
    fb = "c1"
    zc = (OUT_DP_Z[0] + OUT_DP_Z[1]) / 2
    P.append(_part(prefix, "p23", fb, path, "box", center=(0, (OUT_DP_Y[0] + OUT_DP_Y[1]) / 2, zc), size=(OUT_DP_X, DP_T, OUT_DP_Z[1] - OUT_DP_Z[0])))
    P.append(_part(prefix, "p24_1", fb, path, "box", center=(0, OUT_DP_Y[1] + FLANGE[1] / 2, AXLE_Z), size=(FLANGE[0], FLANGE[1], FLANGE[2])))
    P.append(_part(prefix, "p24_2", fb, path, "cyl", center=(0, OUT_DP_Y[1] + FLANGE[1] + FLANGE_BODY[1] / 2, AXLE_Z), axis="y", dia=FLANGE_BODY[0], length=FLANGE_BODY[1]))
    ix0, ix1 = IN_DP["x"]
    iy0, iy1 = IN_DP["y"]
    iz0, iz1 = IN_DP["z"]
    P.append(_part(prefix, "p25", fb, path, "box", center=((ix0 + ix1) / 2, (iy0 + iy1) / 2, (iz0 + iz1) / 2), size=(DP_T, iy1 - iy0, iz1 - iz0)))
    P.append(_part(prefix, "p26", fb, path, "box", center=(ix0 - PB[0] / 2, IN_BRG_Y, AXLE_Z), size=(PB[0], PB[1], PB[2])))
    return P


def turned(parts, prefix_from, prefix_to):
    """Copy parts turned 180 degrees about Z (x -> -x, y -> -y): the left side from the right side."""
    out = []
    for p in parts:
        q = dict(p)
        q["name"] = p["name"].replace(prefix_from, prefix_to, 1)
        q["group"] = prefix_to
        c = p["center"]
        q["center"] = (-c[0], -c[1], c[2])
        if "cuts" in p:
            q["cuts"] = [((-cc[0], -cc[1], cc[2]), s) for (cc, s) in p["cuts"]]
        if p["kind"] == "prism":
            q["poly"] = [(-x, z) for (x, z) in p["poly"]]
            q["y0"], q["y1"] = -p["y1"], -p["y0"]
        out.append(q)
    return out


def build():
    """Frame c1 + right drive c1r + left drive c1l + right axle c1rw + left axle c1lw (names by side: l = -Y)."""
    parts = frame("c1")
    dr = drive_plate("c1r", "c1", ("DRIVE_R",))
    parts += dr + turned(dr, "c1r", "c1l")
    ar = axle("c1rw", "c1rw", ("AXLE_R",))
    parts += ar + turned(ar, "c1rw", "c1lw")
    for p in parts:
        if p["name"].startswith("c1l"):
            p["path"] = tuple(s.replace("_R", "_L") for s in p["path"])
    return parts


PARTS = [  # id, short name, description
    ("P11", "rail_4080_edge", "Edge rail, 4080 profile, 80 dimension vertical. Four make the outer frame."),
    ("P12", "cross_4080", "Central cross member, 4080 profile, 80 dimension horizontal, directly above the axle line. The jack screws mount on it."),
    ("P13", "motor_plate", "Motor plate, slides on the 4080 T-nuts. Slotted bolt holes, chain slot, jack screw cut-out."),
    ("P14", "motor", "Motor JK86BLS125-X015, 85.8 square x 138.5 body (drawn as a box; shaft inside the gearbox)."),
    ("P15", "gearbox", "Planetary gearbox EG34-G20, 90 square x 132, 20:1; mounts by its output flange."),
    ("P16", "gearbox_upstand", "Vertical plate (normal along the shaft) that carries the gearbox output flange; bolted to the motor plate."),
    ("P17", "drive_sprocket", "Drive sprocket 18T for 08B-1 chain (pitch dia 73.1, drawn at the 79.6 outside dia), on the output shaft inside the chain slot."),
    ("P18", "output_shaft", "Output shaft dia 20 from the gearbox flange to past the outboard bearing (the gearbox shaft is only 40 mm: extension needed)."),
    ("P19", "outboard_bearing", "Self-aligning outboard pillow block on the motor plate, beyond the sprocket."),
    ("P20", "jack_screw", "Jack screw M10 along X on the cross member bracket, pushing the plate pressure pad."),
    ("P21", "jack_bracket", "Bracket carrying the jack screw, bolted to the top of the cross member."),
    ("P22", "pressure_pad", "Pressure pad fixed to the plate; the jack screw end bears on it."),
    ("P23", "outer_drop_plate", "Drop plate on the outside face of the long rail, carries the outer flange bearing."),
    ("P24", "outer_flange_bearing", "Flange bearing unit (axis perpendicular to its mounting face) on the outer drop plate."),
    ("P25", "inner_drop_plate", "Drop plate hung from the +X (right) face of the cross member; the inner pillow block bolts to it."),
    ("P26", "inner_pillow_block", "Inner pillow block on the inner drop plate (axis parallel to its base, so it fits this plate)."),
    ("P27", "hub", "Wheel hub on the axle shaft."),
    ("P28", "chain", "Chain, drawn as two straight runs in the chain plane (not articulated, not animated)."),
]
