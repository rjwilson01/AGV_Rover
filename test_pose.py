"""The Pose window's levels driven through the simulation, without Tk (poseview.py)."""
import dataclasses
import math

import mujoco

import config
import hitch_levels as hl
import poseview as PV
from sandbox import Sandbox
from viewmodel import apply_view_options
from xml_builder import generate_mujoco_xml


def make(**over):
    cfg = dataclasses.replace(config.load_config("A5"), **over)
    model = mujoco.MjModel.from_xml_string(apply_view_options(generate_mujoco_xml(cfg), "free", False))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    sb = Sandbox(cfg, model, data)
    sb.base = "free"
    return sb


def run(sb, seconds, until=lambda: False):
    for k in range(int(seconds / (5 * sb.model.opt.timestep))):
        sb.step()
        for _ in range(5):
            mujoco.mj_step(sb.model, sb.data)
        if until():
            return True
    return False


def test_turn_geometry():
    psi = PV.turn_yaw_deg(0.4, 2.4, 1 / 6.0)
    r = math.hypot(6.0, 0.4)
    assert abs(psi - math.degrees(math.atan(0.4 / 6.0) + math.asin(1.2 / r))) < 1e-9
    assert PV.turn_yaw_deg(0.4, 2.4, -1 / 6.0) == -psi and PV.turn_yaw_deg(0.4, 2.4, 0.0) == 0.0


def test_wheel_speeds_reach_the_wheels():
    sb = make()
    run(sb, 0.2)
    PV.set_value(sb, ("L1", 1, "l"), 0.2)
    PV.set_value(sb, ("L1", 1, "r"), 0.4)
    run(sb, 2.0)
    p = sb.ctl.direct.panels[0]
    assert PV.level_name(sb.ctl.direct) == "L1" and p.wheel_speeds_mps(1.0) == (0.2, 0.4)
    assert p.wheel_now[1] > p.wheel_now[0] > 0.05, p.wheel_now


def test_yaw_angles_are_reached_and_the_difference_stops():
    sb = make()
    run(sb, 0.2)
    PV.set_value(sb, ("L2", 1, ""), 12.0)
    PV.set_value(sb, ("L2", 2, ""), -12.0)
    run(sb, 20.0)
    for p, want in zip(sb.ctl.direct.panels, (12.0, -12.0)):
        assert abs(p.yaw_now - want) < 1.5, (p.index, p.yaw_now)
        assert abs(p.yaw_diff) < 0.02, p.yaw_diff


def test_radius_is_driven_by_both_chassis():
    sb = make()
    run(sb, 0.2)
    PV.set_kappa(sb, 1 / 6.0)
    PV.set_value(sb, ("speed", 0, ""), 0.4)
    run(sb, 30.0)
    g = hl.Geom.from_cfg(sb.cfg)
    psi = PV.turn_yaw_deg(g.pivot_m, g.bar_m, 1 / 6.0)
    for p, want in zip(sb.ctl.direct.panels, (psi, -psi)):
        assert abs(p.yaw_now - want) < 2.0, (p.index, p.yaw_now, want)
    for i in range(1, 3):                                          # radius each chassis really drives: speed / yaw rate
        a = PV.poses(sb)[i - 1]
        run(sb, 2.0)
        b = PV.poses(sb)[i - 1]
        turned = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
        radius = math.dist(a[:2], b[:2]) / turned
        assert abs(radius - 6.0) < 0.6, (i, radius)
    assert PV.level_name(sb.ctl.direct) == "L3"
    sb.ctl.direct.panels[0].yaw_target = 0.0                       # changed elsewhere (Actuators window)
    run(sb, 0.2)
    assert PV.level_name(sb.ctl.direct) == "L2"


def test_lead_follows_a_clicked_path():
    sb = make()
    run(sb, 0.2)
    PV.take(sb, "L4")
    x, y, _ = PV.poses(sb)[0]
    pts = [(x, y), (x + 4.0, y), (x + 12.0, y + 2.0), (x + 16.0, y + 2.0)]
    d = sb.ctl.direct.pose
    d.path, d.follow = list(pts), True
    fine, off = PV.split(pts[0], pts[1:]), [0.0, 0.0]

    def done():
        for i, p in enumerate(PV.poses(sb)):
            if p[0] > x:
                off[i] = max(off[i], min(math.dist(p[:2], q) for q in fine))
        return not d.follow
    assert run(sb, 120.0, until=done), "never arrived"
    assert off[0] < 0.5 and off[1] < 0.7, f"off the path by {off[0]:.2f} / {off[1]:.2f} m"
    assert math.dist(PV.poses(sb)[0][:2], pts[-1]) < 0.5 and sb.ctl.joy == [0.0, 0.0]


def test_four_chassis_fit_the_window():
    sb = make(num_trailers=4)
    run(sb, 0.2)
    PV.take(sb, "L2")
    hs = PV.handles(sb, PV.View(sb))
    assert sum(1 for k in hs if k[0] == "L2") == 4
    assert all(0 < x < PV.W and 0 < y < PV.H for x, y in hs.values()), hs


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name, flush=True)
