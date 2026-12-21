"""Single source of truth for the MuJoCo to FreeCAD test train (SA4 chassis, SA1 drawbar, SA4 ...).

Used by gen_mjcf.py (MuJoCo model), the freecad_*.fcmacro macros (FreeCAD files) and test_spec.py.
Units here: millimetres, build pose = straight train, +X rearward, Z up, ground at z=0.  Chassis 1 leads
(forward is -X).  PARTS.md (written by parts_markdown()) is the catalogue of parts and sub-assemblies.

NAMING
  body (rigid, animated)  c1            chassis SA4 and everything fixed to it (SA3 axle supports, SA5 motor mounts,
                                        SA1R / SA1F drawbar halves)
                          c1lw / c1rw   axle assembly SA2 (rim p5, tyre p6, hub p26, axle p8, sprocket p7)
  SA1R / SA1F are not bodies: the rear half (rod+ball) is fixed to c1 and the front half (cup+rod) to c2, with the
  ball joint in the middle (MuJoCo ball joint between c1 and c2 at the ball centre)
  object                  <instance>_<part>[_index]  e.g. c2_p4_1, c2l_p10, c2rm_p13, c2lw_p6, c2_p3_r
  instance prefixes       c1 chassis; c1l / c1r axle support (side l = -Y, facing forward which is -X);
                          c1lm / c1rm motor mount; c1lw / c1rw axle assembly
  The left side is the right side TURNED 180 degrees about Z (x -> -x, y -> -y), never mirrored.
Every part carries the name of the body that moves it, so repeated parts are just separate objects with unique names.

Every sub-assembly is defined once, as a function returning its own parts in its own local frame plus a list of the
sub-assemblies it contains (SUBS).  expand() builds the flat part list (MuJoCo, BOM, masses) from these, and the FreeCAD
macros build one file per part and one per sub-assembly that links the files it contains (App::Link), from the same data.
"""
import math
import os
import re
from collections import Counter

N_CHASSIS = 3

# ---- chassis frame (SA4): 4080 aluminium sections ----
RAIL_W, RAIL_H = 40.0, 80.0            # edge rails, 80 dimension vertical
CROSS_W, CROSS_H = 80.0, 40.0          # central cross member, 80 dimension horizontal, above the axles
CH_L, CH_W = 900.0, 650.0              # outer size of the frame along x and y
CH_H = RAIL_H
FRAME_Z0 = 250.0                       # underside of the frame (puts the axle 140 mm below the chassis centre)
FRAME_Z1 = FRAME_Z0 + RAIL_H           # top of the rails and of the cross member (flush)
CH_Z = FRAME_Z0 + RAIL_H / 2.0         # chassis body origin: centre of the frame
CABLE_POST = 40.0                      # P27/P28 cable post section (square)
CABLE_EDGE_GAP = 30.0                  # the cable anchor is this far in from the chassis side edge   (config cable_edge_gap_m)
CABLE_UP_ABOVE_TOP = 250.0             # upper post: anchor this far above the top of the frame        (config cable_up_above_top_m)
CABLE_LOW_REL_AXLE = 0.0               # lower post: anchor this far above the axle height (0 = level)  (config cable_low_rel_axle_m)
# ---- drawbar (SA1R, SA1F) ----
BALL_D = 30.0
CUP_T = 2.5                            # "slightly more than 2 mm"
ROD_D, ROD_L = 5.0, 75.0               # one rod length for both halves (P3)
REAR_OFF = CH_L / 2 + ROD_L + BALL_D / 2        # chassis centre to its rear ball centre
BALL_OFF = REAR_OFF + CUP_T                     # next chassis centre to the same point (its front cup centre)
PITCH = REAR_OFF + BALL_OFF            # chassis centre spacing
HOLE_D, HOLE_DEPTH = 4.2, 10.0         # M5 tap drill
# ---- axle assembly (SA2) ----
WHEEL_D, WHEEL_W = 270.0, 127.0        # P5 rim outer dia, width (tyre 13x5.00-6: 127 mm section)
TYRE_OD = 300.0                        # P6 tyre outer dia (inner dia = WHEEL_D, same width). 13x5.00-6: rolling circumference 942 mm -> rolling radius 150 mm
WHEEL_R = TYRE_OD / 2                  # rolling radius
AXLE_Z = WHEEL_R                       # axle height = wheel radius
WHEEL_GAP = 40.0                       # clear gap between the frame's outer face and the tyre's inner face
WHEEL_Y = CH_W / 2 + WHEEL_W / 2 + WHEEL_GAP    # wheel centre distance from the chassis centre line
HUB_D, HUB_L = 60.0, 80.0              # P26 hub (bore = axle)
RIM_BARREL_T, RIM_WEB_T = 6.0, 10.0
AXLE_D = 25.0                          # P8 live axle: 25 mm keyed bright mild steel
AXLE_Y0, AXLE_Y1 = 55.0, WHEEL_Y + 40.0           # the axle ends 40 mm beyond the wheel centre
AXLE_L, AXLE_Y = AXLE_Y1 - AXLE_Y0, (AXLE_Y0 + AXLE_Y1) / 2
SPR_Y = 135.0                          # chain plane: drive and axle sprockets share this y
# chain 08B-1 (ISO 606 simplex, as design.xml): pitch 12.7, inner width 7.75, link plate height about 12
CHAIN_P, CHAIN_W, CHAIN_T = 12.7, 7.75, 12.0
N_DRIVE, N_AXLE = 18, 36               # 2:1; with the 20:1 gearbox 40:1 overall
D_DRIVE = CHAIN_P / math.sin(math.pi / N_DRIVE)                  # pitch diameters, about 73.1 and 145.7
D_AXLE = CHAIN_P / math.sin(math.pi / N_AXLE)
OD_DRIVE = CHAIN_P * (0.6 + 1.0 / math.tan(math.pi / N_DRIVE))   # outside diameters (drawn), about 79.6 and 152.8
OD_AXLE = CHAIN_P * (0.6 + 1.0 / math.tan(math.pi / N_AXLE))
SPR_W = 7.2                            # tooth thickness
# ---- axle support (SA3), one side ----
BEARING_OD, BEARING_W = 52.0, 40.0     # P9 bearing insert (bore = AXLE_D)
DP_T = 10.0                            # drop plate thickness
DP_BOT, DP_TOP = 110.0, FRAME_Z1 - 5.0 # drop plate z range (reaches 5 mm short of the top of the frame)
OUT_DP_W = 100.0                       # outer drop plate width along x
FLANGE = (95.0, 15.0, 95.0)            # P24 flange housing x, y, z
PB = (70.0, 40.0, 60.0)                # P10 pillow block x, y, z (base on the inner drop plate)
IN_BRG_Y = 80.0                        # inner bearing centre y
IN_DP_Y = (50.0, 110.0)                # inner drop plate extent in y
# ---- motor mount (SA5), right hand; origin = chassis centre ----
PLATE_T = 10.0
PLATE_X, PLATE_Y = (20.0, 440.0), (-230.0, 230.0)
PLATE_Z0 = FRAME_Z1                    # the plate rests on the frame
PLATE_Z1 = PLATE_Z0 + PLATE_T
SLOT_W, SLOT_TRAVEL = 8.5, 36.0        # M8 clearance; plate travel along x on the T-nuts
BOLT_X, BOLT_Y = (100.0, 250.0, 400.0), (-220.0, 220.0)
MOTOR = (85.8, 138.5)                  # JK86BLS125-X015: 85.8 square x 138.5 long
GBOX = (90.0, 132.0)                   # EG34-G20: 90 square x 132 long
AXIS_Z = PLATE_Z1 + GBOX[0] / 2        # output shaft height: gearbox sits on the plate
UPSTAND_Y = (100.0, 112.0)             # vertical plate (normal along y) that carries the gearbox output flange
SHAFT_D, SHAFT_Y1 = 20.0, 195.0        # P18 output shaft (an extension: the gearbox shaft is only 40 mm)
BRG_Y = 175.0
BRG = dict(x=100.0, y=38.0, top=33.3)  # P19 outboard pillow block: base length across the shaft, width, height above the axis
JACK_D = 10.0
XS = 350.0                             # drive sprocket x from the axle line (set by the plate position)
# ---- MuJoCo-only settings ----
BALL_RANGE_DEG = 40.0
BALL_DAMPING = 0.5
FREE_DAMPING = 2.0
WHEEL_DAMPING, WHEEL_ARMATURE, WHEEL_KV = 0.05, 0.01, 2.0


def _side_y(s):
    return -1.0 if s == "l" else 1.0


def zl(z):
    """World z (ground = 0) to chassis-local z."""
    return z - CH_Z


# ---------------------------------------------------------------------------------------------
# Sub-assembly definitions.  OWN[sid](prefix, body) returns that sub-assembly's own parts in its own local frame;
# SUBS[sid] lists the sub-assemblies it contains as (sid, label, offset, turn).  A part's name is prefix + "_" + local
# name; the part id is the "p<n>" in the local name.  turn=True turns the instance 180 degrees about Z.
# ---------------------------------------------------------------------------------------------
def _part(prefix, local, body, kind, **kw):
    return dict(name=f"{prefix}_{local}" if prefix else local, body=body, kind=kind, holes=[], cuts=[], turn=False, **kw)


def place(parts, off=(0.0, 0.0, 0.0), turn=False):
    """Copy parts into a parent frame: optional turn of 180 degrees about Z (x -> -x, y -> -y), then translate by off."""
    s = -1.0 if turn else 1.0
    out = []
    for p in parts:
        q = dict(p)
        c = p["center"]
        q["center"] = (s * c[0] + off[0], s * c[1] + off[1], c[2] + off[2])
        q["holes"] = [((s * pt[0] + off[0], s * pt[1] + off[1], pt[2] + off[2]), (s * d[0], s * d[1], d[2]), dia, dep)
                      for (pt, d, dia, dep) in p["holes"]]
        q["cuts"] = [((s * cc[0] + off[0], s * cc[1] + off[1], cc[2] + off[2]), sz) for (cc, sz) in p["cuts"]]
        if "keep" in p:
            k = p["keep"]
            q["keep"] = (s * k[0], s * k[1], k[2])
        if "polys" in p:
            q["polys"] = [[(s * x + off[0], z + off[2]) for (x, z) in poly] for poly in p["polys"]]
            y0, y1 = (-p["y1"], -p["y0"]) if turn else (p["y0"], p["y1"])
            q["y0"], q["y1"] = y0 + off[1], y1 + off[1]
        q["turn"] = bool(p.get("turn", False)) != bool(turn)
        out.append(q)
    return out


def sa1r(prefix, body):
    """SA1R rear drawbar half (rigid, fixed to the chassis): P3 rod + P1 ball.  Origin: ball centre; the chassis is at -x."""
    r = BALL_D / 2
    ball = _part(prefix, "p1", body, "sphere", center=(0, 0, 0), dia=BALL_D)
    ball["holes"] = [((0, 0, 0), (-1, 0, 0), HOLE_D, HOLE_DEPTH)]
    rod = _part(prefix, "p3_r", body, "cyl", center=(-r - ROD_L / 2, 0, 0), axis="x", dia=ROD_D, length=ROD_L)
    return [ball, rod]


def sa1f(prefix, body):
    """SA1F front drawbar half (rigid, fixed to the chassis): P2 cup + P3 rod.  Origin: cup (ball) centre; the chassis is at +x."""
    r = BALL_D / 2
    x0 = r + CUP_T                           # cup apex
    cup = _part(prefix, "p2", body, "cup", center=(0, 0, 0), ro=r + CUP_T, ri=r, keep=(1, 0, 0))
    cup["holes"] = [((x0, 0, 0), (-1, 0, 0), ROD_D, CUP_T + 3)]
    rod = _part(prefix, "p3_f", body, "cyl", center=(x0 + ROD_L / 2, 0, 0), axis="x", dia=ROD_D, length=ROD_L)
    return [cup, rod]


def sa2(prefix, body):
    """SA2 axle assembly (one rotating rigid body): P5 rim, P6 tyre, P26 hub, P8 axle, P7 axle sprocket.
    Origin: wheel centre.  Local +y is outboard; the left one is this turned 180 degrees about Z."""
    ay, sy = AXLE_Y - WHEEL_Y, SPR_Y - WHEEL_Y           # axle and sprocket centres relative to the wheel
    return [
        _part(prefix, "p5", body, "rim", center=(0, 0, 0), axis="y", dia=WHEEL_D, length=WHEEL_W,
              barrel_t=RIM_BARREL_T, web_t=RIM_WEB_T, bore=HUB_D),
        _part(prefix, "p6", body, "tube", center=(0, 0, 0), axis="y", od=TYRE_OD, id=WHEEL_D, length=WHEEL_W),
        _part(prefix, "p26", body, "tube", center=(0, 0, 0), axis="y", od=HUB_D, id=AXLE_D, length=HUB_L),
        _part(prefix, "p8", body, "cyl", center=(0, ay, 0), axis="y", dia=AXLE_D, length=AXLE_L),
        _part(prefix, "p7", body, "cyl", center=(0, sy, 0), axis="y", dia=OD_AXLE, length=SPR_W),
    ]


def sa3(prefix, body):
    """SA3 axle support, one side (rigid, fixed to the chassis): outer drop plate P23 on the outside face of the rail with a
    flange bearing (P24 housing + P9 insert), inner drop plate P25 hung on the +x face of the central 4080 with a pillow block
    (P10 housing + P9 insert).  The outer plate normal is the axle direction, so its bearing must be a flange unit; the inner
    plate normal is x, where a pillow block fits.  Origin: axle height on the chassis centre line.  Local +y is outboard."""
    zlo, zhi = DP_BOT - AXLE_Z, DP_TOP - AXLE_Z
    zc, h = (zlo + zhi) / 2, zhi - zlo
    yo = CH_W / 2                                        # outer face of the long rail
    p23 = _part(prefix, "p23", body, "box", center=(0, yo + DP_T / 2, zc), size=(OUT_DP_W, DP_T, h))
    p23["holes"] = [((0, yo, 0), (0, 1, 0), 40.0, DP_T + 1.0)]
    p24 = _part(prefix, "p24", body, "box", center=(0, yo + DP_T + FLANGE[1] / 2, 0), size=FLANGE)
    p24["holes"] = [((0, yo + DP_T, 0), (0, 1, 0), BEARING_OD, FLANGE[1] + 1.0)]
    b1 = _part(prefix, "p9_1", body, "tube", center=(0, yo + DP_T + BEARING_W / 2, 0), axis="y", od=BEARING_OD, id=AXLE_D, length=BEARING_W)
    ix0, ix1 = CROSS_W / 2, CROSS_W / 2 + DP_T
    p25 = _part(prefix, "p25", body, "box", center=((ix0 + ix1) / 2, (IN_DP_Y[0] + IN_DP_Y[1]) / 2, zc), size=(DP_T, IN_DP_Y[1] - IN_DP_Y[0], h))
    p10 = _part(prefix, "p10", body, "box", center=(ix0 - PB[0] / 2, IN_BRG_Y, 0), size=PB)
    p10["holes"] = [((0, IN_BRG_Y - PB[1] / 2, 0), (0, 1, 0), BEARING_OD, PB[1] + 1.0)]
    b2 = _part(prefix, "p9_2", body, "tube", center=(0, IN_BRG_Y, 0), axis="y", od=BEARING_OD, id=AXLE_D, length=BEARING_W)
    return [p23, p24, b1, p25, p10, b2]


def sa4(prefix, body):
    """SA4 chassis frame (rigid): 2 x P4 long rail, 2 x P11 end rail, P12 central cross member, 4080 sections.  The edge rails
    have the 80 dimension vertical, the cross member has it horizontal and sits directly above the axles.  Origin: frame
    centre.  The sub-assemblies it carries (2 x SA3, SA1R, SA1F) are in SUBS."""
    parts = []
    for k, sy in enumerate((-1.0, 1.0), 1):
        parts.append(_part(prefix, f"p4_{k}", body, "box", center=(0, sy * (CH_W / 2 - RAIL_W / 2), 0), size=(CH_L, RAIL_W, RAIL_H)))
    for k, sx in enumerate((-1.0, 1.0), 1):
        cx = sx * (CH_L / 2 - RAIL_W / 2)
        r = _part(prefix, f"p11_{k}", body, "box", center=(cx, 0, 0), size=(RAIL_W, CH_W - 2 * RAIL_W, RAIL_H))
        # drawbar rod holes on both outer and inner faces so the two end rails are the same part
        r["holes"] = [((cx + RAIL_W / 2, 0, 0), (-1, 0, 0), HOLE_D, HOLE_DEPTH), ((cx - RAIL_W / 2, 0, 0), (1, 0, 0), HOLE_D, HOLE_DEPTH)]
        parts.append(r)
    parts.append(_part(prefix, "p12", body, "box", center=(0, 0, zl(FRAME_Z1 - CROSS_H / 2)), size=(CROSS_W, CH_W - 2 * RAIL_W, CROSS_H)))
    # cable posts at the four corners (config: cable_edge_gap_m, cable_up_above_top_m, cable_low_rel_axle_m). The cable anchor is the
    # tip of the post, CABLE_EDGE_GAP in from the side edge, on the end face of the frame.
    ay, ax = CH_W / 2 - CABLE_EDGE_GAP, CH_L / 2 - CABLE_POST / 2
    up_top = RAIL_H / 2 + CABLE_UP_ABOVE_TOP                    # anchor height above the chassis centre
    low_bot = -(FRAME_Z0 + RAIL_H / 2 - AXLE_Z) + CABLE_LOW_REL_AXLE   # anchor height below it (axle is 140 below the centre)
    k = 0
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            k += 1
            parts.append(_part(prefix, f"p28_{k}", body, "box", center=(sx * ax, sy * ay, (RAIL_H / 2 + up_top) / 2),
                               size=(CABLE_POST, CABLE_POST, up_top - RAIL_H / 2)))
            parts.append(_part(prefix, f"p29_{k}", body, "box", center=(sx * ax, sy * ay, (-RAIL_H / 2 + low_bot) / 2),
                               size=(CABLE_POST, CABLE_POST, RAIL_H / 2 - low_bot)))
    return parts


def chain_geometry(xs=XS):
    """External tangent runs between the axle sprocket (0, AXLE_Z) and the drive sprocket (xs, AXIS_Z) in the X-Z plane
    (world z).  Returns (runs, axle circle, drive circle); each run is ((x1, z1), (x2, z2)) from the axle to the drive sprocket."""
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


def chain_length_links(xs=XS):
    """Chain length in pitches for the centre distance at drive sprocket position xs (before rounding up to an even count)."""
    c = math.hypot(xs, AXIS_Z - AXLE_Z)
    return 2 * c / CHAIN_P + (N_DRIVE + N_AXLE) / 2 + ((N_AXLE - N_DRIVE) / (2 * math.pi)) ** 2 * CHAIN_P / c


def _band(run, t=CHAIN_T):
    (x1, z1), (x2, z2) = run
    L = math.hypot(x2 - x1, z2 - z1)
    nx, nz = -(z2 - z1) / L * t / 2, (x2 - x1) / L * t / 2          # half the band thickness, perpendicular to the run
    return [(x1 + nx, z1 + nz), (x2 + nx, z2 + nz), (x2 - nx, z2 - nz), (x1 - nx, z1 - nz)]


def sa5(prefix, body):
    """SA5 motor mount, right hand (rigid with the chassis; the left is this turned 180 degrees about Z): motor plate P13 that
    slides on T-nuts into the 4080 frame, motor P14, gearbox P15 on an upstand P16, shaft P18 with drive sprocket P17 inside
    the plate's chain slot and an outboard bearing P19 beyond it, jack screw P20 on a bracket P21 on the central 4080 pushing
    a pressure pad P22 on the plate, and the chain P27 drawn as two straight runs.  Origin: chassis centre (same as SA4).
    The shaft, sprocket and chain are not animated."""
    runs, _, _ = chain_geometry(XS)

    def x_at(run, z):
        (x1, z1), (x2, z2) = run
        return x1 + (z - z1) * (x2 - x1) / (z2 - z1)
    xa = [x_at(r, z) for r in runs for z in (PLATE_Z0, PLATE_Z1)]
    sx0, sx1 = min(xa) - 12.0, max(xa) + 12.0                       # chain slot: both runs cross the plate
    sy0, sy1 = SPR_Y - 15.0, SPR_Y + 15.0
    pz = zl(PLATE_Z0 + PLATE_T / 2)
    plate = _part(prefix, "p13", body, "box", center=((PLATE_X[0] + PLATE_X[1]) / 2, (PLATE_Y[0] + PLATE_Y[1]) / 2, pz),
                  size=(PLATE_X[1] - PLATE_X[0], PLATE_Y[1] - PLATE_Y[0], PLATE_T))
    cuts = [(((sx0 + sx1) / 2, (sy0 + sy1) / 2, pz), (sx1 - sx0, sy1 - sy0, PLATE_T + 2))]
    for bx in BOLT_X:                                                # slotted T-nut holes, slots along the travel (x)
        for by in BOLT_Y:
            cuts.append(((bx, by, pz), (SLOT_TRAVEL + SLOT_W, SLOT_W, PLATE_T + 2)))
    jx0, jx1 = PLATE_X[0] - 1.0, 80.0                                # notch for the jack screw bracket, in line with the chain slot
    cuts.append((((jx0 + jx1) / 2, SPR_Y, pz), (jx1 - jx0, 40.0, PLATE_T + 2)))
    plate["cuts"] = cuts
    az = zl(AXIS_Z)
    gy1 = UPSTAND_Y[0]                                               # gearbox output flange face
    motor = _part(prefix, "p14", body, "box", center=(XS, gy1 - GBOX[1] - MOTOR[1] / 2, az), size=(MOTOR[0], MOTOR[1], MOTOR[0]))
    gbox = _part(prefix, "p15", body, "box", center=(XS, gy1 - GBOX[1] / 2, az), size=(GBOX[0], GBOX[1], GBOX[0]))
    up = _part(prefix, "p16", body, "box", center=(XS, (UPSTAND_Y[0] + UPSTAND_Y[1]) / 2, zl(PLATE_Z1 + 60.0)),
               size=(130.0, UPSTAND_Y[1] - UPSTAND_Y[0], 120.0))
    up["holes"] = [((XS, UPSTAND_Y[0], az), (0, 1, 0), 26.0, UPSTAND_Y[1] - UPSTAND_Y[0] + 1.0)]   # shaft boss hole; flange bolts not drawn
    shaft = _part(prefix, "p18", body, "cyl", center=(XS, (UPSTAND_Y[1] + SHAFT_Y1) / 2, az), axis="y", dia=SHAFT_D, length=SHAFT_Y1 - UPSTAND_Y[1])
    spr = _part(prefix, "p17", body, "cyl", center=(XS, SPR_Y, az), axis="y", dia=OD_DRIVE, length=SPR_W)
    h19 = AXIS_Z + BRG["top"] - PLATE_Z1                             # block base on the plate, up to the top of the bearing
    brg = _part(prefix, "p19", body, "box", center=(XS, BRG_Y, zl(PLATE_Z1 + h19 / 2)), size=(BRG["x"], BRG["y"], h19))
    bracket = _part(prefix, "p21", body, "box", center=(20.0, SPR_Y, zl(FRAME_Z1 + 30.0)), size=(40.0, 40.0, 60.0))
    jack = _part(prefix, "p20", body, "cyl", center=(60.0, SPR_Y, zl(FRAME_Z1 + 40.0)), axis="x", dia=JACK_D, length=40.0)
    pad = _part(prefix, "p22", body, "box", center=(90.0, SPR_Y, zl(PLATE_Z1 + 25.0)), size=(20.0, 40.0, 50.0))
    polys = [[(x, z - CH_Z) for (x, z) in _band(r)] for r in runs]
    chain = _part(prefix, "p27", body, "prism", center=(0, SPR_Y, 0), polys=polys, y0=SPR_Y - CHAIN_W / 2, y1=SPR_Y + CHAIN_W / 2)
    return [plate, motor, gbox, up, shaft, spr, brg, jack, bracket, pad, chain]


OWN = {"SA1R": sa1r, "SA1F": sa1f, "SA2": sa2, "SA3": sa3, "SA4": sa4, "SA5": sa5, "SA6": lambda prefix, body: []}
SUBS = {   # sid -> [(contained sid, label, offset in the parent frame, turned 180 degrees about Z)]
    "SA4": [("SA3", "l", (0, 0, AXLE_Z - CH_Z), True), ("SA3", "r", (0, 0, AXLE_Z - CH_Z), False),
            ("SA1R", "", (REAR_OFF, 0, 0), False), ("SA1F", "", (-BALL_OFF, 0, 0), False)],
    "SA6": [("SA4", "", (0, 0, 0), False), ("SA5", "rm", (0, 0, 0), False), ("SA5", "lm", (0, 0, 0), True),
            ("SA2", "rw", (0, WHEEL_Y, AXLE_Z - CH_Z), False), ("SA2", "lw", (0, -WHEEL_Y, AXLE_Z - CH_Z), True)],
}
OWN_BODY = {"SA2"}      # a sub-assembly that is a MuJoCo body of its own (it spins); the others move with the parent's body


def expand(sid, prefix, body):
    """Flat parts of a sub-assembly (own parts and everything it contains), in the sub-assembly's own frame."""
    parts = OWN[sid](prefix, body)
    for cid, label, off, turn in SUBS.get(sid, []):
        cp = prefix + label
        parts += place(expand(cid, cp, cp if cid in OWN_BODY else body), off, turn)
    return parts


def part_id(p):
    m = re.search(r"_p(\d+)", "_" + p["name"])
    return "P" + m.group(1) if m else ""


def sa_members(sid):
    """What a sub-assembly file contains, for the FreeCAD macros: its own parts and its sub-assemblies, each as
    dict(kind 'part' | 'sa', id, label, pos (mm, in the sub-assembly's frame), turn)."""
    out = []
    for p in OWN[sid]("", ""):
        out.append(dict(kind="part", id=part_id(p), label=p["name"], pos=p["center"], turn=False))
    for cid, label, off, turn in SUBS.get(sid, []):
        out.append(dict(kind="sa", id=cid, label=cid + ("_" + label if label else ""), pos=off, turn=turn))
    return out


def sa_part_ids(sid):
    """Part ids (with repeats) in a sub-assembly, including everything it contains."""
    return [part_id(p) for p in expand(sid, "c1", "c1")]


def sa_part_ids_local(sid, own_body=False):
    """Part ids of one linked sub-assembly instance as the MuJoCo body sees them: for a sub-assembly that is not its own body
    (SA4, SA5) this leaves out the contained sub-assemblies that are their own body (the SA2 axle assemblies)."""
    return [part_id(p) for p in expand(sid, "x", "x" if own_body else "b") if own_body or p["body"] == "b"]


def part_instance(pid):
    """One instance of a part (the first one that is not turned) in the flat powered chassis: the part's own shape."""
    cand = [p for p in expand("SA6", "c1", "c1") if part_id(p) == pid]
    return next((p for p in cand if not p["turn"]), cand[0])


def build(n=N_CHASSIS):
    bodies = {}      # name -> dict(pos=[x,y,z] mm, parent, joint)
    parts = []       # flat part list: dict(name, body, kind, ..., holes, cuts)
    order = []
    instances = []   # top-level rigid sub-assemblies for the FreeCAD train: dict(name, sid, body, pos, turn)

    def body(name, pos, parent, joint):
        bodies[name] = dict(pos=list(pos), parent=parent, joint=joint)
        order.append(name)

    for i in range(1, n + 1):
        cx = (i - 1) * PITCH
        c = f"c{i}"
        body(c, (cx, 0, CH_Z), None if i == 1 else f"c{i-1}", "free" if i == 1 else "ball")
        parts += place(expand("SA4", c, c), (cx, 0, CH_Z))
        instances.append(dict(name=c, sid="SA4", body=c, pos=(cx, 0, CH_Z), turn=False))
        for s_ in "lr":
            turn = s_ == "l"
            m = f"{c}{s_}m"
            parts += place(expand("SA5", m, c), (cx, 0, CH_Z), turn)
            instances.append(dict(name=m, sid="SA5", body=c, pos=(cx, 0, CH_Z), turn=turn))
            wb, wpos = f"{c}{s_}w", (cx, _side_y(s_) * WHEEL_Y, AXLE_Z)
            body(wb, wpos, c, "wheel")
            parts += place(expand("SA2", wb, wb), wpos, turn)
            instances.append(dict(name=wb, sid="SA2", body=wb, pos=wpos, turn=turn))
    return dict(bodies=bodies, order=order, parts=parts, instances=instances)


def body_world(spec, name):
    """Build-pose world position of a body frame, mm (orientation identity)."""
    return spec["bodies"][name]["pos"]


# ---- catalogue: part and sub-assembly definitions ----
PARTS = [  # id, short name, description
    ("P1", "ball", "One ball joint, drawn as a sphere with a threaded hole."),
    ("P2", "cup", "Cup for the ball: a half sphere, slightly more than 2 mm thick, wrapped around the ball, with a threaded hole."),
    ("P3", "rod", "5 mm rod with threaded ends, 75 mm long: the drawbar. Used for both drawbar halves. (Threads are not drawn; the rod is plain.)"),
    ("P4", "rail_long", "Long chassis rail: 4080 section, 900 mm, 80 dimension vertical. Two per chassis."),
    ("P5", "rim", "Wheel rim: 270 mm barrel with a web and a centre bore for the hub."),
    ("P6", "tyre", "Tyre: 300 mm outside, 270 mm inside, 60 wide."),
    ("P7", "axle_sprocket", "Axle sprocket, 36 teeth, 08B-1 chain (drawn at its outside diameter)."),
    ("P8", "axle", "Live axle, 25 mm keyed bright mild steel."),
    ("P9", "bearing", "Bearing insert, 25 mm bore. With P24 it is the outer flange bearing, with P10 the inner pillow block."),
    ("P10", "pillowblock", "Pillow block housing for the inner axle bearing, base on the inner drop plate (axis parallel to its base)."),
    ("P11", "rail_end", "End chassis rail: 4080 section, 400 mm, 80 dimension vertical, drawbar rod hole in both faces. Two per chassis."),
    ("P12", "cross_member", "Central cross member: 4080 section, 400 mm, 80 dimension horizontal, directly above the axles."),
    ("P13", "motor_plate", "Motor plate, slides on T-nuts into the 4080 frame: slotted bolt holes, chain slot, cut-out for the jack screw bracket."),
    ("P14", "motor", "Motor JK86BLS125-X015, 85.8 square x 138.5 long (drawn as a box)."),
    ("P15", "gearbox", "Planetary gearbox EG34-G20, 20:1, 90 square x 132 long (drawn as a box); mounts by its output flange."),
    ("P16", "gearbox_upstand", "Vertical plate that carries the gearbox output flange, bolted to the motor plate."),
    ("P17", "drive_sprocket", "Drive sprocket, 18 teeth, 08B-1 chain, on the output shaft inside the plate's chain slot (drawn at its outside diameter)."),
    ("P18", "output_shaft", "Output shaft, 20 mm, from the gearbox upstand to past the outboard bearing (the gearbox shaft is only 40 mm, so an extension or custom shaft is needed)."),
    ("P19", "outboard_bearing", "Self-aligning outboard pillow block on the motor plate, beyond the drive sprocket."),
    ("P20", "jack_screw", "M10 jack screw along x: carried by P21 on the central 4080, pushes the pressure pad on the motor plate."),
    ("P21", "jack_bracket", "Bracket carrying the jack screw, bolted to the top of the central 4080 through the plate's cut-out."),
    ("P22", "pressure_pad", "Pressure pad fixed to the motor plate, in line with the chain slot; the jack screw bears on it."),
    ("P23", "outer_drop_plate", "Outer drop plate, bolted to the outside face of the long rail; carries the outer flange bearing."),
    ("P24", "flange_housing", "Flange housing for the outer axle bearing (4-bolt flange, axis perpendicular to its mounting face)."),
    ("P25", "inner_drop_plate", "Inner drop plate, hung on the +x face of the central 4080; carries the inner pillow block."),
    ("P26", "hub", "Wheel hub, keyed to the axle."),
    ("P27", "chain", "Chain 08B-1, drawn as two straight runs in the chain plane (not articulated, not animated)."),
    ("P28", "cable_post_up", "Upper cable post: 40 square, stands on the top of the long rail at a chassis corner, 30 mm in from the side edge; the cable anchor is its tip, 250 mm above the frame top. Four per chassis."),
    ("P29", "cable_post_low", "Lower cable post (descender): 40 square, hangs from the underside of the long rail at a chassis corner; the cable anchor is its tip, level with the axle. Keep its tip well above the ground on slopes. Four per chassis."),
]
ASSEMBLIES = [  # id, short name, description.  Parts are in OWN / SUBS.  Every one except SA6 is a RIGID unit.
    ("SA1R", "drawbar_rear", "Rear drawbar half: rod and ball, bolted to the chassis. With SA1F it makes the SA1 drawbar; the ball joint in the middle is the articulation between chassis."),
    ("SA1F", "drawbar_front", "Front drawbar half: cup and rod, bolted to the chassis."),
    ("SA2", "axle_assembly", "Rim, tyre, hub, axle and axle sprocket; one rotating rigid body. Included twice per chassis (the left is the right turned 180 degrees about Z)."),
    ("SA3", "axle_support", "One side's axle bearings on their drop plates: outer flange bearing on a drop plate on the outside of the rail, inner pillow block on a drop plate hung from the central 4080. Fixed to the chassis; included twice (the left is the right turned)."),
    ("SA4", "chassis_assembly", "The rigid chassis body: 4080 frame (edge rails 80 vertical, central cross member 80 horizontal above the axles) carrying two axle supports and the two drawbar halves."),
    ("SA5", "motor_mount", "Motor plate on T-nuts with jack screw tensioning, motor, gearbox, shaft, drive sprocket, outboard bearing and chain. Fixed to the chassis; included twice (the left is the right turned). The shaft, sprocket and chain are not animated."),
    ("SA6", "powered_chassis", "Top assembly of one powered chassis: SA4 chassis, two SA2 axle assemblies and two SA5 motor mounts. Not rigid (the axles spin); the train links the rigid units directly so each can move."),
]
TRAIN = (f"Train (default, N_CHASSIS = {N_CHASSIS}): per chassis one SA4, two SA5 and two SA2 (that is SA6 repeated {N_CHASSIS} times), joined by the "
         "ball joints in the drawbars. Articulation (MuJoCo joints) is between chassis (ball joint in the drawbar) and between chassis and axle (wheel spin). "
         "The original SA1 drawbar is split into SA1R + SA1F so every unit is rigid.")


def composition(sid):
    c, order = Counter(), []
    for m in sa_members(sid):
        if m["id"] not in c:
            order.append(m["id"])
        c[m["id"]] += 1
    return ", ".join(f"{c[k]} x {k}" if c[k] > 1 else k for k in order)


def parts_markdown():
    L = ["# Parts and sub-assemblies", "",
         "Test train for the MuJoCo to FreeCAD link. Strength of materials and assembly fits are ignored. P = part, SA = sub-assembly.", "",
         "These files were the `mujoco_freecad` folder and now sit directly in `Subdesigns/`, so the notes that folder carried are here and in README.md. "
         "`train_spec.py` is the single source of every dimension; `gen_mjcf.py` makes the standalone MuJoCo model (used by the tests); the "
         "`freecad_*.fcmacro` macros build the FreeCAD files and receive the animation; `bom.py`, `masses.py` and `test_spec.py` are pure Python (no FreeCAD or MuJoCo needed).", "",
         "## Parts", ""]
    for pid, nm, desc in PARTS:
        L.append(f"- **{pid}** ({nm}): {desc}")
    L += ["", "## Sub-assemblies", ""]
    for sid, nm, desc in ASSEMBLIES:
        L.append(f"- **{sid}** ({nm}): {sid} = {composition(sid)}. {desc}")
    L += ["", TRAIN, "",
          "## Placeholder sizes (mm), all editable in train_spec.py", "",
          f"- Chassis frame {CH_L:g} x {CH_W:g} x {CH_H:g} of 4080 sections (rails {RAIL_W:g} x {RAIL_H:g}, cross member {CROSS_W:g} x {CROSS_H:g}); frame underside z {FRAME_Z0:g}; chassis spacing {PITCH:g}; M5 holes (tap drill {HOLE_D}) {HOLE_DEPTH:g} deep.",
          f"- Ball P1 {BALL_D:g} dia; cup P2 {CUP_T} thick; rod P3 {ROD_D:g} dia x {ROD_L:g}.",
          f"- Rim P5 {WHEEL_D:g} dia x {WHEEL_W:g}; tyre P6 {TYRE_OD:g} OD x {WHEEL_D:g} ID x {WHEEL_W:g}; hub P26 {HUB_D:g} OD x {HUB_L:g}; axle P8 {AXLE_D:g} dia x {AXLE_L:g}; sprockets 08B-1 {N_DRIVE}T (pitch dia {D_DRIVE:.1f}) and {N_AXLE}T ({D_AXLE:.1f}), chain plane at y = {SPR_Y:g}.",
          f"- Bearing insert P9 {BEARING_OD:g} OD x {AXLE_D:g} ID x {BEARING_W:g}; pillow block P10 {PB[0]:g} x {PB[1]:g} x {PB[2]:g}; flange housing P24 {FLANGE[0]:g} x {FLANGE[1]:g} x {FLANGE[2]:g}; drop plates {DP_T:g} thick.",
          f"- Motor plate {PLATE_X[1]-PLATE_X[0]:g} x {PLATE_Y[1]-PLATE_Y[0]:g} x {PLATE_T:g} with {SLOT_TRAVEL:g} mm of travel; drive sprocket {XS:g} from the axle line, chain angle {chain_angle_deg():.0f} degrees, about {chain_length_links():.0f} pitches of chain (use an even number of links).",
          f"- Chassis count in the test train: {N_CHASSIS}. Wheel rolling radius {WHEEL_R:g}.",
          "", "## Files", "",
          "One .FCStd per part and per sub-assembly (named like `P1_ball.FCStd`, `SA3_axle_support.FCStd`) is made by `freecad_build_part.fcmacro` into the `parts` folder of the OneDrive mirror of this folder (see agv_paths.py). "
          "A part file holds the part at its own origin (its centre). A sub-assembly file holds an `App::Part` with `App::Link` objects to the part files and to the sub-assembly files it contains, so each part and each sub-assembly is drawn once and included wherever it is used "
          "(SA3, SA2 and SA5 twice, the left turned 180 degrees about Z). Every sub-assembly has its own datum: SA1R ball centre, SA1F cup centre, SA2 wheel centre, SA3 axle height on the chassis centre line, SA4, SA5 and SA6 the chassis centre.",
          ""]
    return "\n".join(L)


if __name__ == "__main__":
    import sys
    if "--n" in sys.argv:                      # the Makefile asks for the chassis count of the test train
        print(N_CHASSIS); sys.exit(0)
    if "--readme" in sys.argv:                 # the parts folder README (the Makefile's "all parts built" marker)
        open(sys.argv[sys.argv.index("--readme") + 1], "w", encoding="utf-8", newline="\n").write(parts_markdown()); sys.exit(0)
    if "--parts" in sys.argv:
        open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "PARTS.md"), "w", encoding="utf-8", newline="\n").write(parts_markdown())
    s = build()
    print(len(s["bodies"]), "bodies,", len(s["parts"]), "parts,", len(s["instances"]), "instances")
