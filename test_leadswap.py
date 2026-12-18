"""Checks for leadswap.py that need neither MuJoCo nor Tk:   python test_leadswap.py   (also works under pytest).

The main test integrates the train kinematically (every trailer a no-slip two-wheel vehicle, drawbars of fixed length) under the REAL
controller, once pulled from trailer 1 and once pulled from the caboose through the mirror, and checks that each hitch point stays
joined. A wrong sign, a wrong rear/front swap or a wrong left/right swap tears a hitch apart within a few seconds.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from BaseSnakeController import create_controller
from config import load_config
from leadswap import (mirror_cfg, mirror_ir, mirror_pose, unmirror_bar_lengths, unmirror_bar_yaws, unmirror_joint_yaws,
                      unmirror_states, unmirror_wheels)

REAR_M, FRONT_M = 1.3, 0.9          # different, so mixing the two ends up shows at once


def _cfg(preset: str = "A2"):
    c = load_config(preset)
    return replace(c, rear_bar_range_m=(REAR_M, REAR_M), front_bar_range_m=(FRONT_M, FRONT_M), wheel_use_tube_geometry=False,
                   wheel_speed_from_ir=True, planner_enabled=False, control_levels=False)


def _wrap(a: float) -> float:
    return float(np.arctan2(np.sin(a), np.cos(a)))


def simulate(swapped: bool, seconds: float = 30.0, dt: float = 0.005, v_cmd: float = 0.8, kappa_amp: float = 0.25,
             preset: str = "A2"):
    """Kinematic train. Returns (max hitch-point gap in m over the run, final poses)."""
    cfg = _cfg(preset)
    n = cfg.num_trailers
    gap0 = REAR_M + FRONT_M
    pos = np.array([[-i * gap0, 0.0] for i in range(n)])          # trailer 1 in front, all pointing +x
    th = np.zeros(n)
    ctl = create_controller(mirror_cfg(cfg) if swapped else cfg)
    ctl.drive = lambda t: (v_cmd, kappa_amp * np.sin(2 * np.pi * t / 10.0))
    r, track = cfg.wheel_radius_m, cfg.track_width_m
    worst = 0.0
    t = 0.0
    for _ in range(int(seconds / dt)):
        ir = [(_wrap(th[h + 1] - th[h]), 0.0, 0.0) for h in range(n - 1)]
        if swapped:
            p, hd = mirror_pose(pos[-1], th[-1])
            wheels, _, _ = ctl.step(p, hd, ir_readings=mirror_ir(ir))
            ctl.sim_time = t
            wheels = unmirror_wheels(wheels)
        else:
            wheels, _, _ = ctl.step(pos[0], th[0], ir_readings=ir)
            ctl.sim_time = t
        for i in range(n):
            wl, wr = wheels[2 * i], wheels[2 * i + 1]
            v, w = r * (wl + wr) / 2.0, r * (wr - wl) / track
            mid = th[i] + 0.5 * w * dt
            pos[i] += v * dt * np.array([np.cos(mid), np.sin(mid)])
            th[i] += w * dt
        t += dt
        for h in range(n - 1):
            rear_pt = pos[h] - REAR_M * np.array([np.cos(th[h]), np.sin(th[h])])
            front_pt = pos[h + 1] + FRONT_M * np.array([np.cos(th[h + 1]), np.sin(th[h + 1])])
            worst = max(worst, float(np.linalg.norm(rear_pt - front_pt)))
    return worst, pos, th


def test_hitches_stay_joined_pulled_from_trailer_1():
    worst, pos, _ = simulate(False)
    assert worst < 0.01, f"forward pull tears a hitch: {worst * 1000:.1f} mm"
    assert pos[0][0] > 15.0                                       # it really drove (0.8 m/s for 30 s)


def test_hitches_stay_joined_pulled_from_the_caboose():
    worst, pos, _ = simulate(True)
    assert worst < 0.01, f"caboose lead tears a hitch: {worst * 1000:.1f} mm"
    assert pos[-1][0] < -15.0 - 2 * (REAR_M + FRONT_M)            # the caboose leads, towards -x


def test_mirror_cfg_is_its_own_inverse():
    c = load_config("A2")
    m = mirror_cfg(mirror_cfg(c))
    for f in ("rear_bar_range_m", "front_bar_range_m", "yaw_angle_range_deg", "rear_bar_yaw_range_deg", "front_bar_yaw_range_deg"):
        assert tuple(getattr(m, f)) == tuple(getattr(c, f)), f


def test_mirror_cfg_flips_the_asymmetric_yaw_range():
    c = load_config("A2")                                          # [-40, 50] deg
    m = mirror_cfg(c)
    assert tuple(m.yaw_angle_range_deg) == (-50.0, 40.0)


def test_outputs_round_trip_and_straight_drive():
    cfg = _cfg()
    n = cfg.num_trailers
    ctl = create_controller(mirror_cfg(cfg))
    ctl.drive = lambda t: (0.5, 0.0)
    wheels, jy, bl = ctl.step(np.zeros(2), 0.0, ir_readings=mirror_ir([(0.0, 0.0, 0.0)] * (n - 1)))
    phys = unmirror_wheels(wheels)
    assert len(phys) == 2 * n
    assert all(abs(w + 0.5 / cfg.wheel_radius_m) < 1e-9 for w in phys), phys        # all wheels backwards at 0.5 m/s
    assert unmirror_joint_yaws(unmirror_joint_yaws(jy)) == [float(y) for y in jy]
    assert unmirror_bar_lengths(unmirror_bar_lengths(bl)) == [(float(a), float(b)) for a, b in bl]
    assert unmirror_bar_yaws(unmirror_bar_yaws([(1.0, 2.0), (3.0, 4.0)])) == [(1.0, 2.0), (3.0, 4.0)]
    assert unmirror_states([(1.0, 2.0), (3.0, 4.0)]) == [(-3.0, 4.0), (-1.0, 2.0)]


def test_left_turn_from_the_caboose_is_counter_clockwise():
    cfg = _cfg()
    ctl = create_controller(mirror_cfg(cfg))
    ctl.drive = lambda t: (0.5, 0.2)                                # own left turn while the caboose drives its own forward
    wheels, _, _ = ctl.step(np.zeros(2), 0.0, ir_readings=mirror_ir([(0.0, 0.0, 0.0)] * (cfg.num_trailers - 1)))
    phys = unmirror_wheels(wheels)
    wl, wr = phys[-2], phys[-1]                                     # the caboose is the last physical trailer
    w = cfg.wheel_radius_m * (wr - wl) / cfg.track_width_m
    assert w > 0.0, "counter-clockwise (left) yaw rate expected"


if __name__ == "__main__":
    import sys
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except AssertionError as exc:
                failed += 1
                print(f"FAIL {name}: {exc}")
    sys.exit(1 if failed else 0)
