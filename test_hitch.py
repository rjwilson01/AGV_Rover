"""The A5 hitch levels and the graphical window's drag handling (no Tk, no MuJoCo)."""
import dataclasses
import math

import numpy as np

import config
import hitch_levels as hl
import hitchview as HV
import snake_levels as lv
from directstate import DirectState

CFG = config.load_config("A5")
G = hl.Geom.from_cfg(CFG)


class _Canvas:
    def __getattr__(self, name):
        return lambda *a, **k: None


def _R(axis, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
                     "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])


def test_total_brace_matches_the_joint_chain_with_yaw_and_roll():
    for th1, q, y1, y2, roll in ((0, 5, 0, 0, 0), (4, 7, 20, -15, 8), (-6, -9, -30, -10, -12)):
        r2 = _R("y", -th1) @ _R("z", y1) @ _R("y", q) @ _R("x", roll) @ _R("z", y2)
        th2 = math.degrees(math.asin(r2[2, 0]))
        assert abs(hl.total_brace_deg(th1, th2, y1, y2, roll) - q) < 1e-6


def test_share_is_equal_until_a_limit_then_the_other_takes_the_rest():
    assert hl.share(5.0, 5.0, 20.0) == (5.0, 5.0)
    assert hl.share(26.0, 4.0, 20.0) == (20.0, 10.0)
    assert hl.share(-4.0, -26.0, 20.0) == (-10.0, -20.0)
    assert hl.share(30.0, 30.0, 20.0) == (20.0, 20.0)
    assert np.allclose(hl.solve(G, 5.0, 0.0, "share"), (2.5, 2.5))


def test_hold_meets_both_chassis_pitches():
    for th1, th2 in ((5, 0), (0, 5), (-4, -6), (8, -3)):
        a, b, _ = hl.settle(G, *hl.solve(G, th1, th2, "hold"))
        assert abs(a - th1) < 1e-6 and abs(b - th2) < 1e-6


def test_l3_drives_the_shared_brace_fields_and_lets_go_when_they_are_changed_elsewhere():
    ds = DirectState(CFG)
    p = ds.panels[0]
    p.start_l3(6.0, -2.0)
    p.solve_l3(CFG)
    assert p.hitch_on and not p.brace_combined and p.brace_degs(CFG) == (p.brace_deg, p.brace_front_deg)
    assert np.allclose(p.brace_degs(CFG), (4.0, 4.0))
    assert p.hitch_level == 2                                   # what the Actuators window shows
    p.brace_deg = 1.0                                           # its slider moved
    p.solve_l3(CFG)
    assert not p.l3_on and p.brace_deg == 1.0
    p.start_l3(1.0, 0.0)
    p.set_hitch_level(0)
    assert not p.l3_on
    ds.reset()
    assert ds.panels[0].two_braces and not ds.panels[0].bars_driven


def test_brace_above_the_drawbar():
    d, h = G.brace_d_m, G.brace_h_m
    for q in (-15.0, 0.0, 9.0):
        want = math.hypot(d * math.cos(math.radians(q)), h - d * math.sin(math.radians(q)))
        assert abs(hl.length_m(d, h, q) - want) < 1e-12 and abs(hl.angle_deg(G, hl.stroke_mm(G, q)) - q) < 1e-9
    assert hl.stroke_mm(G, 5.0) < 0.0 < hl.stroke_mm(G, -5.0)
    for end in (1, 2):                                          # the drawing is the same triangle as the numbers
        top, on_bar = HV.brace_points(G, end, 6.0, -4.0)
        assert abs(math.dist(top, on_bar) - hl.length_m(d, h, -4.0)) < 1e-9 and top[1] > on_bar[1]


def test_dragging_each_handle_takes_its_level():
    ds = DirectState(CFG)
    p = ds.panels[0]
    for level in ("L3", "L2", "L1"):
        for end in (1, 2):
            p.set_hitch_level(0)
            x, y = HV.handles(G, p)[(level, end)]
            assert HV.hit(G, p, x, y) == (level, end)
            HV.drag(G, p, (level, end), {"y": y, "mm": 0.0}, x, y + (20 if level == "L1" else -20))
            p.solve_l3(CFG)
            assert HV.level_name(p) == level
            q = HV.command(G, p)
            assert abs(q[end - 1]) > 0.5, (level, end, q)
            HV.draw(_Canvas(), G, p)
    # nose up on chassis 1 = chassis 1's brace positive; nose (front) up on chassis 2 = its brace negative
    for end, sign in ((1, 1), (2, -1)):
        p.set_hitch_level(0)
        p.l3_mode = "hold"
        x, y = HV.handles(G, p)[("L3", end)]
        HV.drag(G, p, ("L3", end), {}, x, y - 20 if end == 1 else y + 20)
        p.solve_l3(CFG)
        assert sign * HV.command(G, p)[end - 1] > 0


def test_rigid_drawbar_is_straight_and_the_right_length():
    k = 0.25
    pose = lambda a: lv.level2_poses(lambda d: k, [a])[0]
    poses, arcs = lv.rigid_poses(pose, 3, 0.4, 2.4)
    bars = lv.rigid_bars(poses, 0.4, 1.6, 1.6)
    for j, (_, _, yr, yf, psi) in enumerate(bars):
        (xa, ya, ta), (xb, yb, tb) = poses[j], poses[j + 1]
        a = np.array([xa - 0.4 * math.cos(ta), ya - 0.4 * math.sin(ta)])
        b = np.array([xb + 0.4 * math.cos(tb), yb + 0.4 * math.sin(tb)])
        assert abs(np.linalg.norm(a - b) - 2.4) < 1e-6
        assert abs(math.remainder(psi - (yr - yf), math.tau)) < 1e-9        # hinge angles (rear yr, front -yf) add up to the hitch yaw: nothing bends between


def test_drawbar_is_drawn_at_its_measured_slope():
    g = hl.Geom.from_cfg(config.load_config("A5"))
    m = dict(pitch1=-66.3, pitch2=-39.8, q1=-16.9, q2=-9.7)       # seen on the rig with one plate raised
    v = HV.measured_view(g, m)
    a, b = HV.px(*HV.pivot(g, 1, m["pitch1"], v), v), HV.px(*HV.pivot(g, 2, m["pitch2"], v), v)
    slope = math.degrees(math.atan2(b[1] - a[1], a[0] - b[0]))     # screen y is down; chassis 1 is on the right
    assert abs(slope - HV.measured_bar_deg(m)) < 0.1, slope
    assert abs(math.hypot(a[0] - b[0], a[1] - b[1]) / v[0] - g.bar_m) < 0.01


def test_a_chassis_between_two_hitches_has_one_asked_pitch():
    cfg = dataclasses.replace(config.load_config("A5"), num_trailers=4)
    a, b, c = [p for p in DirectState(cfg).panels if p.has_hitch]
    g = hl.Geom.from_cfg(cfg)
    a.start_l3(1.0, -8.0)
    b.start_l3(5.0, 6.0)
    assert (b.l3_pitch1, b.l3_pitch2) == (-8.0, 6.0)                 # chassis 2 was already asked for
    c.start_l3(0.0, 0.0)
    HV.set_value(g, b, ("L3", 2), -19.0)                             # chassis 3, typed in hitch 2-3
    assert c.l3_pitch1 == -19.0 and b.l3_pitch2 == -19.0
    HV.set_value(g, c, ("L3", 1), 4.0)                               # and in hitch 3-4
    assert b.l3_pitch2 == 4.0 and HV.chassis(c, 1) == 3 and HV.chassis(c, 2) == 4


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
