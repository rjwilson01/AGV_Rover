"""How far can the hitch yaw before something collides, against the yaw the self-check turn needs.   python hitch_limits.py [A2 A4 ...]   (no MuJoCo)

The needed yaw is the self-check's own number (selfcheck.py, whole-chain turn): curvature KAPPA = 0.15 with the LONGEST bars,
    total tube yaw = atan(rear_max * KAPPA) + atan(front_max * KAPPA)     (split equally between the two tubes, as the self-check does).
The limit is found on the same pose family: both tubes yawed by half the total, the coupling yaw pin straight, chassis in plan view
(the planner's chassis keep-out clearance). The first collision is the first of
    - the two chassis outlines coming within the keep-out clearance,
    - a bar sweeping through the neighbouring chassis outline.
The tube yaw range ([bars] rear/front_yaw_range_deg) is reported next to it. It is reported for the longest bars (the self-check case) and the
shortest (the sharpest the train can bend). Not checked: tubes, couplings and cables themselves, or non-adjacent chassis."""
import math
import sys

import numpy as np

from bar_geometry import pivot_x_m
from planner import ThreePartHitch, _segment_hits_box, chassis_overlap

SELFCHECK_KAPPA = 0.15      # selfcheck.py: kappa in (+0.15, -0.15)


def yaw_needed_rad(cfg, kappa: float = SELFCHECK_KAPPA) -> float:
    """The total tube yaw the self-check turn commands (magnitude), longest bars."""
    return abs(math.atan(cfg.rear_bar_range_m[1] * kappa) + math.atan(cfg.front_bar_range_m[1] * kappa))


def collision_limit_rad(cfg, bar_rear_m: float, bar_front_m: float, step_deg: float = 0.1):
    """(total tube yaw at the first collision in rad, what hits) or (None, "none up to 180 deg"). Bar lengths are centre-to-yaw-pin, as in the config.
    Chain pose: both tubes at half the total, coupling yaw pin straight, so the follower heading relative to the lead equals the total."""
    p = pivot_x_m(cfg)
    a, b = bar_rear_m - p, bar_front_m - p
    hl_, hw_, clr = cfg.chassis_half_len_m, cfg.chassis_half_width_m, ThreePartHitch.clearance_m
    hl, hw = hl_ + clr, hw_ + clr
    for k in range(1, int(180.0 / step_deg)):
        psi = math.radians(k * step_deg)
        pr = psi / 2.0
        yx, yy = -p - a * math.cos(pr), a * math.sin(pr)                  # coupling yaw pin
        fx, fy = yx - b * math.cos(pr), yy + b * math.sin(pr)            # follower front tube pivot
        phi = -psi                                                       # follower heading in the lead frame
        ox, oy = fx - p * math.cos(phi), fy - p * math.sin(phi)          # follower centre
        if bool(chassis_overlap(ox, oy, phi, hl_, hw_, clr)):
            return psi, "chassis outlines meet"
        if bool(_segment_hits_box(-p, 0.0, yx, yy, ox, oy, phi, hl, hw)):
            return psi, "rear bar through the follower chassis"
        if bool(_segment_hits_box(yx, yy, fx, fy, 0.0, 0.0, 0.0, hl, hw)):
            return psi, "front bar through the lead chassis"
    return None, "none up to 180 deg"


def tube_limit_rad(cfg) -> float:
    """Total tube yaw at which a tube reaches its range limit (the smallest of the four, both tubes yawing together)."""
    return 2.0 * math.radians(min(abs(v) for v in (*cfg.rear_bar_yaw_range_deg, *cfg.front_bar_yaw_range_deg)))


def min_radius_m(cfg, bar_rear_m: float, bar_front_m: float, total_yaw_rad: float | None = None) -> float:
    """Tightest circle (radius of the lead axle) the tube stops allow for these bars, from the self-check's own relation
    total yaw = atan(rear * kappa) + atan(front * kappa): solve for kappa at the available total yaw (default: the tube stops, or the first
    collision if that comes sooner)."""
    yaw = tube_limit_rad(cfg) if total_yaw_rad is None else total_yaw_rad
    lo, hi = 0.0, 50.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if math.atan(bar_rear_m * mid) + math.atan(bar_front_m * mid) < yaw:
            lo = mid
        else:
            hi = mid
    return 1.0 / hi


def report(cfg) -> dict:
    need, tube = yaw_needed_rad(cfg), tube_limit_rad(cfg)
    r_lo, r_hi = cfg.rear_bar_range_m
    f_lo, f_hi = cfg.front_bar_range_m
    c_long, why_long = collision_limit_rad(cfg, r_hi, f_hi)
    c_short, why_short = collision_limit_rad(cfg, r_lo, f_lo)
    avail = lambda c: tube_limit_rad(cfg) if c is None else min(tube_limit_rad(cfg), c)
    rad_long = min_radius_m(cfg, r_hi, f_hi, avail(c_long))
    rad_short = min_radius_m(cfg, r_lo, f_lo, avail(c_short))
    deg = lambda v: None if v is None else math.degrees(v)
    return {"need_deg": deg(need), "tube_deg": deg(tube), "collision_longest_deg": deg(c_long), "why_longest": why_long,
            "collision_shortest_deg": deg(c_short), "why_shortest": why_short, "rear_range": cfg.rear_bar_range_m,
            "front_range": cfg.front_bar_range_m, "min_radius_longest_m": rad_long, "min_radius_shortest_m": rad_short, "ok": (c_long is None or c_long > need) and tube > need}


def main(names) -> None:
    import config
    for n in names or ("A2", "A4"):
        cfg = config.load_config(n)
        r = report(cfg)
        f = lambda v: "none" if v is None else f"{v:.1f} deg"
        print(f"{n}: bars {r['rear_range'][0]:.2f}..{r['rear_range'][1]:.2f} m (centre to yaw pin), pivot at {pivot_x_m(cfg):.2f} m")
        print(f"    self-check turn (kappa {SELFCHECK_KAPPA}, longest bars) needs {r['need_deg']:.1f} deg total tube yaw")
        print(f"    longest bars : first collision at {f(r['collision_longest_deg'])} ({r['why_longest']})")
        print(f"    shortest bars: first collision at {f(r['collision_shortest_deg'])} ({r['why_shortest']})")
        print(f"    tightest circle the hitch allows: {r['min_radius_longest_m']:.2f} m with the longest bars, {r['min_radius_shortest_m']:.2f} m with the shortest "
              f"(lead steering limit: max_curvature {cfg.max_curvature} = {1.0 / cfg.max_curvature:.2f} m)")
        print(f"    tube yaw range allows {r['tube_deg']:.1f} deg total   ->  {'OK' if r['ok'] else 'NOT ENOUGH'}")


if __name__ == "__main__":
    main(sys.argv[1:])
