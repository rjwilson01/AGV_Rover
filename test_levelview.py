"""Levels window geometry, drawing and dragging, headless:   python test_levelview.py   (no Tk, no MuJoCo)."""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

import levelview as LV
from BaseSnakeController import create_controller
from config import load_config


class Rec:
    """Stand-in canvas: records the calls."""
    def __init__(self):
        self.calls = []
    def __getattr__(self, name):
        if name.startswith("create_") or name == "delete":
            return lambda *a, **k: self.calls.append((name, a, k)) or len(self.calls)
        raise AttributeError(name)


def _lev(manual=False, measured=True):
    cfg = replace(load_config("A2"), control_levels=True, planner_enabled=False)
    ctl = create_controller(cfg)
    ctl.drive = lambda t: (0.8, 0.2)
    for i in range(200):
        ctl.sim_time = i * 0.02
        ctl.step(np.array([0.8 * i * 0.02, 0.0]), 0.0)
    if measured:
        gap = cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]
        ctl.measured_world = [(-i * gap, 0.0, 0.0) for i in range(cfg.num_trailers)]
    if manual:
        ctl.levels_manual_poses = [(0.0, 0.0, 0.0)] + [(-3.0 * i, 0.5, 0.1) for i in range(1, cfg.num_trailers)]
    ctl.step(np.array([3.2, 0.0]), 0.0)
    return cfg, ctl.last_levels


def test_view_round_trip_and_fit():
    v = LV.View(800, 400)
    assert np.allclose(v.to_m(*v.to_px(1.7, -0.4)), (1.7, -0.4))
    pts = [(-7.0, -1.0), (0.5, 3.0)]
    v.fit(pts)
    for p in pts:
        x, y = v.to_px(*p)
        assert 0 < x < v.w and 0 < y < v.h
    s = v.s
    v.zoom(2.0)
    assert abs(v.s - 2 * s) < 1e-9 and np.allclose(v.to_px(*v.to_m(400, 200)), (400, 200))


def test_hit_test_skips_the_lead_and_prefers_the_nearest_handle():
    v = LV.View()
    poses = [(0.0, 0.0, 0.0), (-3.0, 0.0, 0.0), (-6.0, 0.0, 0.0)]
    assert LV.hit_test(v, poses, 0.45, *v.to_px(0.0, 0.0)) is None
    assert LV.hit_test(v, poses, 0.45, *v.to_px(-3.0, 0.0)) == (1, "pos")
    hx, hy = LV.heading_handle(poses[2], 0.45)
    assert LV.hit_test(v, poses, 0.45, *v.to_px(hx, hy)) == (2, "hdg")
    assert LV.hit_test(v, poses, 0.45, *v.to_px(-4.5, 2.0)) is None


def test_drag_moves_or_turns_one_chassis_only():
    poses = [(0.0, 0.0, 0.0), (-3.0, 0.0, 0.0), (-6.0, 0.0, 0.0)]
    a = LV.drag_pose(poses, 1, "pos", -2.5, 0.7)
    assert a[1] == (-2.5, 0.7, 0.0) and a[0] == poses[0] and a[2] == poses[2]
    b = LV.drag_pose(poses, 2, "hdg", -6.0, 1.0)
    assert abs(b[2][2] - math.pi / 2) < 1e-12 and b[2][:2] == (-6.0, 0.0)


def test_rigid_drawbar_has_no_joint_drawn_at_its_middle():
    cfg, lev = _lev()
    def ovals(extra):
        c = Rec(); LV.draw(c, LV.View(), dict(lev, **extra), cfg.chassis_half_len_m, cfg.chassis_half_width_m,
                           ball_measured=[(-1.5, 0.2)] * (cfg.num_trailers - 1))
        return [k for k, _, _ in c.calls].count("create_oval")
    assert ovals({"rigid_reach": None}) - ovals({"rigid_reach": 2.4}) == 2 * (cfg.num_trailers - 1)   # the dot and the measured ring


def test_draw_automatic_and_manual_and_waiting():
    cfg, lev = _lev()
    c = Rec(); LV.draw(c, LV.View(), lev, cfg.chassis_half_len_m, cfg.chassis_half_width_m)
    n_auto = len(c.calls)
    kinds = [k for k, _, _ in c.calls]
    assert kinds.count("create_polygon") == 2 * cfg.num_trailers        # desired + measured box per chassis
    assert any("k +" in str(a) + str(k) for _, a, k in c.calls), "each chassis labelled with its curvature (level 1)"
    cfg, lev = _lev(manual=True)
    c = Rec(); LV.draw(c, LV.View(), lev, cfg.chassis_half_len_m, cfg.chassis_half_width_m, ball_measured=[(-1.5, 0.2)] * (cfg.num_trailers - 1))
    assert lev["manual"] and [k for k, _, _ in c.calls].count("create_polygon") == 3 * cfg.num_trailers   # + the controller's own as ghosts
    c = Rec(); LV.draw(c, LV.View(), None, 0.45, 0.25)
    assert any("waiting" in str(a) + str(k) for _, a, k in c.calls)


def test_text_shows_every_level():
    cfg, lev = _lev()
    t = LV.levels_text(lev)
    for word in ("k ", "meas", "err long", "v ", "hitch 1", "tubes"):
        assert word in t, word
    assert "no layered-control data" in LV.levels_text(None)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("PASS", name)
