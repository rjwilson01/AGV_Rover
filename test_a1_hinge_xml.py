"""A1 hitch = yaw hinge at c1rdby + rigid bar + roll hinge at c2fdbo (no ball joint, no pitch). XML only, no MuJoCo.   python test_a1_hinge_xml.py"""
from __future__ import annotations

from dataclasses import replace
import xml.etree.ElementTree as ET

import config
from xml_builder import generate_mujoco_xml


def _root(cfg):
    return ET.fromstring(generate_mujoco_xml(cfg))


def test_a1_has_yaw_and_roll_hinges_and_no_ball():
    cfg = config.load_config("A1")
    root = _root(cfg)
    joints = {j.get("name"): j for j in root.iter("joint")}
    for n in range(1, cfg.num_trailers):
        assert joints[f"yaw_hitch_{n}"].get("axis") == "0 0 1"
        assert joints[f"roll_hitch_{n}"].get("axis") == "1 0 0"
        assert f"ball_joint_{n}" not in joints
    assert not any(j.get("type") == "ball" for j in joints.values())


def test_hitch_point_is_where_it_was():
    """Rear bar tip = rear_bar_m behind the leader's centre, whichever joint carries it."""
    cfg = config.load_config("A1")
    root = _root(cfg)
    cx, r = cfg.chassis_half_len_m, cfg.rear_bar_range_m[1]
    bars = {b.get("name"): b for b in root.iter("body")}
    assert abs(float(bars["t1_rear_bar"].get("pos").split()[0]) + cx) < 1e-9
    assert abs(float(bars["t2_front_socket"].get("pos").split()[0]) + (r - cx)) < 1e-9


def test_a1_cables_are_inert_and_a2_cables_are_not():
    a1 = _root(config.load_config("A1"))
    for sp in a1.iter("spatial"):
        assert sp.get("damping") == "0" and sp.get("rgba") == "0 0 0 0"
    assert all(p.get("forcerange") == "0 0" for p in a1.iter("position") if p.get("name", "").startswith("cap_"))
    a2 = _root(config.load_config("A2"))
    assert all(sp.get("rgba") is None for sp in a2.iter("spatial"))


def test_ball_option_still_builds():
    cfg = replace(config.load_config("A1"), hitch_joint="ball")
    joints = {j.get("name") for j in _root(cfg).iter("joint")}
    assert "ball_joint_1" in joints and "yaw_hitch_1" not in joints


if __name__ == "__main__":
    test_a1_has_yaw_and_roll_hinges_and_no_ball(); test_hitch_point_is_where_it_was(); test_a1_cables_are_inert_and_a2_cables_are_not(); test_ball_option_still_builds(); print("PASS")
