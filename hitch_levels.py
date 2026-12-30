"""The A5 hitch in control levels (no Tk, no MuJoCo: headless-testable). Two chassis ends, one rigid drawbar, a pitch brace at each end.

    L3  the pitch of each chassis (nose up +)
    L2  the pitch of the drawbar relative to each chassis: q1 (rear of chassis 1), q2 (front of chassis 2). The same sign as the model's
        hinges pitch_rear_1 / pitch_front_2, so  chassis1 = drawbar + q1  and  chassis2 = drawbar - q2
    L1  brace stroke, mm. The brace is ABOVE the drawbar: from a point H over the drawbar pivot (fixed to the chassis) to a point D along
        the drawbar, so its length is L = sqrt(D^2 + H^2 - 2 D H sin q). Stroke = L - L(level): raising the drawbar (+q) SHORTENS it.
Yaw at both ends and roll at the centre joint are inputs: they are measured and fed in.

Two ways from L3 down to L2:
    "share"  only the angle BETWEEN the chassis is asked for, split equally between the two braces (user's rule, 2026-12-30). The drawbar
             then settles where the geometry puts it, so on flat ground the chassis come out symmetric (+5, 0 asked gives about +2.8, -2.9).
    "hold"   each chassis pitch is met: the drawbar pitch is worked out from the pivot heights (and the ground rise, see `rise_m`).
In both, a brace at its limit passes the rest to the other one, so the angle between the chassis is kept as long as possible.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

MODES = ("share", "hold")


@dataclass(frozen=True)
class Geom:
    pivot_m: float          # drawbar pivot from the chassis centre, along the chassis
    axle_drop_m: float      # axle below the chassis centre
    bar_m: float            # pivot to pivot
    brace_d_m: float        # brace attachment along the drawbar, from the pivot
    brace_h_m: float        # brace attachment on the chassis, above the pivot
    limit_deg: float

    @staticmethod
    def from_cfg(cfg) -> "Geom":
        from bar_geometry import pivot_x_m
        p = pivot_x_m(cfg)
        return Geom(p, -cfg.wheel_z_offset_m, cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1] - 2.0 * p, cfg.brace_d_m,
                    cfg.brace_h_m, cfg.brace_pitch_range_deg)


def pivot_height_m(g: Geom, pitch_deg: float, end: int) -> float:
    """Height above its own axle of the drawbar pivot: end 1 = rear of chassis 1, end 2 = front of chassis 2."""
    t = math.radians(pitch_deg)
    x = -g.pivot_m if end == 1 else g.pivot_m
    return x * math.sin(t) + g.axle_drop_m * math.cos(t)


def bar_pitch_deg(g: Geom, th1: float, th2: float, rise_m: float = 0.0) -> float:
    """Drawbar pitch (up toward chassis 1 +) when the chassis are at th1, th2 and chassis 1's ground is rise_m above chassis 2's."""
    dz = pivot_height_m(g, th1, 1) - pivot_height_m(g, th2, 2) + rise_m
    return math.degrees(math.asin(max(-1.0, min(1.0, dz / g.bar_m))))


def rise_from_measured(g: Geom, th1: float, th2: float, bar_deg: float) -> float:
    """Ground rise between the axles that explains a measured drawbar pitch."""
    return g.bar_m * math.sin(math.radians(bar_deg)) - (pivot_height_m(g, th1, 1) - pivot_height_m(g, th2, 2))


def total_brace_deg(th1: float, th2: float, yaw1: float = 0.0, yaw2: float = 0.0, roll: float = 0.0) -> float:
    """q1 + q2 that puts chassis 2 at pitch th2 when chassis 1 is at th1, with the measured end yaws and centre roll. The chain is
    R2 = R1 Rz(yaw1) Ry(q1 + q2) Rx(roll) Rz(yaw2). Straight and level this is th1 - th2."""
    t1, t2, y1, y2, r = (math.radians(v) for v in (th1, th2, yaw1, yaw2, roll))
    s1, c1, s2, c2 = math.sin(y1), math.cos(y1), math.sin(y2), math.cos(y2)
    a = math.sin(t1) * c1 * c2 + math.cos(t1) * s2 * math.sin(r)        # coefficient of cos Q
    b = math.sin(t1) * c1 * s2 * math.sin(r) - math.cos(t1) * c2        # coefficient of sin Q
    k = -math.sin(t1) * s1 * s2 * math.cos(r)
    m = math.hypot(a, b)
    if m < 1e-9:
        return 0.0
    phi, d = math.atan2(b, a), math.acos(max(-1.0, min(1.0, (math.sin(t2) - k) / m)))
    wrap = lambda v: math.atan2(math.sin(v), math.cos(v))
    return math.degrees(min((wrap(phi + d), wrap(phi - d)), key=abs))


def end1_brace_deg(th1: float, bar_deg: float, yaw1: float = 0.0) -> float:
    """q1 that gives the drawbar the pitch bar_deg from chassis 1 at th1 with end yaw yaw1."""
    t, b = math.radians(th1), math.radians(bar_deg)
    x, z = math.sin(t) * math.cos(math.radians(yaw1)), math.cos(t)
    m = math.hypot(x, z)
    return math.degrees(math.atan2(x, z) - math.asin(max(-1.0, min(1.0, math.sin(b) / m))))


def share(q1: float, q2: float, limit: float) -> tuple[float, float]:
    """Clip both braces to +-limit; what one cannot give goes to the other, so q1 + q2 survives while either has travel left."""
    clip = lambda v: max(-limit, min(limit, v))
    a, b = clip(q1), clip(q2)
    return clip(a + (q2 - b)), clip(b + (q1 - a))


def solve(g: Geom, th1: float, th2: float, mode: str = "share", yaw1: float = 0.0, yaw2: float = 0.0, roll: float = 0.0,
          rise_m: float = 0.0) -> tuple[float, float]:
    """L3 -> L2: (q1, q2) in deg."""
    total = total_brace_deg(th1, th2, yaw1, yaw2, roll)
    if mode == "hold":
        q1 = end1_brace_deg(th1, bar_pitch_deg(g, th1, th2, rise_m), yaw1)
        return share(q1, total - q1, g.limit_deg)
    return share(0.5 * total, 0.5 * total, g.limit_deg)


def settle(g: Geom, q1: float, q2: float, rise_m: float = 0.0) -> tuple[float, float, float]:
    """L2 -> where the pair should come to rest (straight, level across): (chassis 1 pitch, chassis 2 pitch, drawbar pitch)."""
    bar = 0.0
    for _ in range(30):
        bar = bar_pitch_deg(g, bar + q1, bar - q2, rise_m)
    return bar + q1, bar - q2, bar


def length_m(d: float, h: float, q_deg: float) -> float:
    """Brace length at drawbar pitch q (relative to the chassis)."""
    return math.sqrt(d * d + h * h - 2.0 * d * h * math.sin(math.radians(q_deg)))


def stroke_from_pitch_mm(d: float, h: float, q_deg: float) -> float:
    return 1000.0 * (length_m(d, h, q_deg) - length_m(d, h, 0.0))


def pitch_from_stroke_deg(d: float, h: float, mm: float) -> float:
    ln = length_m(d, h, 0.0) + mm / 1000.0
    return math.degrees(math.asin(max(-1.0, min(1.0, (d * d + h * h - ln * ln) / (2.0 * d * h)))))


def stroke_mm(g: Geom, q_deg: float) -> float:
    return stroke_from_pitch_mm(g.brace_d_m, g.brace_h_m, q_deg)


def angle_deg(g: Geom, mm: float) -> float:
    return pitch_from_stroke_deg(g.brace_d_m, g.brace_h_m, mm)


def actuator_options(g: Geom, torque_nm: float = 100.0) -> dict:
    """The three ways to drive the brace, over +-limit, holding torque_nm at the drawbar pivot at level:
    L = the brace is a linear actuator; H = fixed brace, its chassis end slides up a post; D = fixed brace, its drawbar end slides.
    travel (mm), force along the actuator (N), side load its guide must take (N)."""
    d, h, lim = g.brace_d_m, g.brace_h_m, math.radians(g.limit_deg)
    l0 = length_m(d, h, 0.0)
    value = {"L": lambda q: math.sqrt(d * d + h * h - 2.0 * d * h * math.sin(q)),
             "H": lambda q: d * math.sin(q) + math.sqrt(l0 * l0 - (d * math.cos(q)) ** 2),
             "D": lambda q: h * math.sin(q) + math.sqrt(l0 * l0 - (h * math.cos(q)) ** 2)}
    side = {"L": 0.0, "H": torque_nm / h, "D": torque_nm / d}
    out = {}
    for k, fn in value.items():
        rate = (fn(1e-5) - fn(-1e-5)) / 2e-5                              # m per rad at level
        xs = [fn(-lim + 2.0 * lim * i / 40.0) for i in range(41)]
        out[k] = {"travel_mm": 1000.0 * (max(xs) - min(xs)), "force_n": torque_nm / abs(rate), "side_n": side[k]}
    return out
