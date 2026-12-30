"""The A5 hitch in control levels (no Tk, no MuJoCo: headless-testable). Two chassis ends, one rigid drawbar, a pitch brace at each end.

    L3  the pitch of each chassis (nose up +)
    L2  the pitch of the drawbar relative to each chassis: q1 (rear of chassis 1), q2 (front of chassis 2). The same sign as the model's
        hinges pitch_rear_1 / pitch_front_2, so  chassis1 = drawbar + q1  and  chassis2 = drawbar - q2
    L1  brace stroke, mm = lever * sin(q)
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
    lever_m: float
    limit_deg: float

    @staticmethod
    def from_cfg(cfg) -> "Geom":
        from bar_geometry import pivot_x_m
        p = pivot_x_m(cfg)
        return Geom(p, -cfg.wheel_z_offset_m, cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1] - 2.0 * p, cfg.brace_lever_m,
                    cfg.brace_pitch_range_deg)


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


def stroke_mm(g: Geom, q_deg: float) -> float:
    return g.lever_m * 1000.0 * math.sin(math.radians(q_deg))


def angle_deg(g: Geom, mm: float) -> float:
    return math.degrees(math.asin(max(-1.0, min(1.0, mm / (g.lever_m * 1000.0)))))
