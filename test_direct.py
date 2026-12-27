"""Direct actuator control: mappings and what gets written (fake sandbox, no MuJoCo)."""
import types

import numpy as np

import config
from directstate import CABLE_MODES, DirectState, WHEEL_TORQUE_MAX_NM


class _Act:
    def __init__(self):
        self.ctrl = 0.0


class _Data:
    def __init__(self):
        self.acts = {}

    def actuator(self, name):
        return self.acts.setdefault(name, _Act())


def _sb(cfg, names):
    return types.SimpleNamespace(cfg=cfg, data=_Data(), actuators=set(names))


def test_mappings():
    ds = DirectState(config.load_config("A2"))
    p = ds.panels[0]
    p.cables_combined = True
    p.cable_mode, p.combo_mm = CABLE_MODES[0], [10.0, -20.0, 5.0]       # top 10, bottom -20, yaw 5
    d = p.cable_delta_m()
    assert np.isclose(d["tl"], 0.015) and np.isclose(d["tr"], 0.005) and np.isclose(d["bl"], -0.015) and np.isclose(d["br"], -0.025)
    p.set_cable_mode(CABLE_MODES[1])
    p.combo_mm = [10.0, -20.0, 5.0]                                      # port 10, stbd -20, pitch 5
    d = p.cable_delta_m()
    assert np.isclose(d["tl"], 0.015) and np.isclose(d["bl"], 0.005) and np.isclose(d["tr"], -0.015) and np.isclose(d["br"], -0.025)
    p.combo_mm = [0.0, 0.0, 7.0]                                         # pure pitch: the midpoint of each pair stays at zero
    d = p.cable_delta_m()
    assert np.isclose(d["tl"] + d["bl"], 0.0) and np.isclose(d["tr"] + d["br"], 0.0) and d["tl"] > 0 > d["bl"]
    p.wheels_combined, p.joy = True, [0.0, 1.0]
    assert p.wheel_speeds_mps(1.0) == (1.0, 1.0)
    p.joy = [1.0, 0.0]
    left, right = p.wheel_speeds_mps(1.0)
    assert left > 0 > right                                              # turn right: the left wheel runs faster
    assert ds.panels[-1].has_hitch is False


def test_apply_writes_only_direct_panels():
    for chassis in ("A2", "A3"):
        cfg = config.load_config(chassis)
        ds = DirectState(cfg)
        names = [f"m_t{i}_{s}" for i in range(1, cfg.num_trailers + 1) for s in "lr"]
        for j in range(1, cfg.num_trailers):
            names += [f"act_yaw_rear_{j}", f"act_yaw_front_{j + 1}", f"act_slide_rear_{j}", f"act_slide_front_{j + 1}", f"act_pitch_rear_{j}"]
            names += [f"cap_t{j}_t{j + 1}_{c}" for c in ("tl", "tr", "bl", "br")]
        sb = _sb(cfg, names)
        ds.apply(sb, 1.0)
        assert not sb.data.acts                                          # nothing direct: nothing written
        p = ds.panels[0]
        p.wheels_on, p.hitch_on, p.yaw_total, p.brace_deg = True, True, 20.0, 5.0
        p.wheels_combined, p.joy = True, [0.0, 0.5]
        ds.apply(sb, 1.0)
        assert np.isclose(sb.data.acts["m_t1_l"].ctrl, 0.5 / cfg.wheel_radius_m)
        assert "m_t2_l" not in sb.data.acts
        assert np.isclose(sb.data.acts["act_yaw_rear_1"].ctrl, np.deg2rad(10.0))
        assert ("cap_t1_t2_tl" in sb.data.acts) == (chassis == "A2")     # A3 has no cables
        assert ("act_pitch_rear_1" in sb.data.acts) == (chassis == "A3")
        ds.reset()
        assert not ds.any_on()




def test_window_builds_and_toggles():
    from unittest.mock import MagicMock
    from actuatorwin import ActuatorWindow
    for chassis in ("A1", "A2", "A3"):
        cfg = config.load_config(chassis)
        ctl = types.SimpleNamespace(direct=DirectState(cfg))
        w = ActuatorWindow(MagicMock(), ctl, None, MagicMock())
        for p in ctl.direct.panels:                    # rebuild each column with every combine state
            for attr in ("wheels_combined", "len_combined", "yaw_combined", "cables_combined"):
                setattr(p, attr, False)
            w._fill(p)
            p.set_cable_mode(CABLE_MODES[1])
            w._fill(p)
        w.set_visible(False)
        w._all_off()


def test_remote_setter_clips_and_maps():
    cfg = config.load_config("A2")
    ds = DirectState(cfg)
    ds.set_remote(1, {"wheels_on": True, "joy": [5, -9], "len_frac_rear": 2, "yaw_total_frac": -3, "cable_mode": 1,
                      "combo_mm": [999, 0, -999], "wheel_l": 9, "bogus": 1})
    p = ds.panels[0]
    assert p.wheels_on and p.joy == [1.0, -1.0] and p.wheel_l == 1.5
    assert np.isclose(p.len_rear, cfg.rear_bar_range_m[1])
    rl, fl = cfg.rear_bar_yaw_range_deg[0], cfg.front_bar_yaw_range_deg[0]
    assert np.isclose(p.yaw_total, rl + fl)                  # -1 of the travel, whatever the config range is
    assert p.cable_mode == CABLE_MODES[1] and p.combo_mm == [150.0, 0.0, -150.0]
    ds.set_remote(99, {"wheels_on": True})                   # out of range: ignored
    ds.set_remote(1, "junk")
    assert not ds.panels[1].wheels_on


def test_bridge_keeps_direct():
    import json, socket
    from remote_bridge import TabletRemoteBridge
    br = TabletRemoteBridge(port=0)
    port = br.sock.getsockname()[1]
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(json.dumps({"left": {"x": 0, "y": 0}, "direct": {"1": {"wheels_on": True}}}).encode(), ("127.0.0.1", port))
    import time
    time.sleep(0.05)
    br.poll()
    assert br.direct == {"1": {"wheels_on": True}}
    br.close()


def test_wheel_torque_mode():
    import config
    from types import SimpleNamespace as NS
    cfg = config.load_config("A2")
    ds = DirectState(cfg)
    p = ds.panels[0]
    p.wheels_combined = False
    p.torque_l, p.torque_r = 10.0, -10.0
    assert p.wheel_torques_nm() == (10.0, -10.0)
    p.wheels_combined = True
    p.joy[:] = [0.0, 1.0]
    assert p.wheel_torques_nm() == (WHEEL_TORQUE_MAX_NM, WHEEL_TORQUE_MAX_NM)


def test_a5_model_text():
    import re, config, xml_builder
    cfg = config.load_config("A5")
    x = xml_builder._generate_mujoco_xml(cfg)
    assert cfg.rear_bar_range_m == cfg.front_bar_range_m and cfg.rear_bar_range_m[0] == cfg.rear_bar_range_m[1]
    assert "slide_rear_" not in x and "slide_front_" not in x          # fixed length
    for n in ("pitch_rear_1", "pitch_front_2", "roll_front_2", "yaw_rear_1", "yaw_front_2", "act_pitch_rear_1", "act_pitch_front_2"):
        assert f'name="{n}"' in x, n
    assert cfg.bar_yaw_kp == 0.0 and cfg.bar_yaw_kv == 0.0              # yaw is measured, not driven
    ds = DirectState(cfg)
    assert ds.panels[0].has_brace and ds.panels[0].two_braces and not ds.panels[0].bars_driven
    ds.set_remote(1, {"hitch_on": True, "brace_frac": 0.5})
    assert ds.panels[0].brace_combined and abs(ds.panels[0].brace_deg - 0.5 * cfg.brace_pitch_range_deg) < 1e-9
    p = ds.panels[0]
    p.brace_mm = 20.0                                                    # length mode: stroke through the lever arm
    r, f = p.brace_degs(cfg)
    assert abs(r - np.degrees(np.arcsin(0.02 / cfg.brace_lever_m))) < 1e-9 and f == r
    ds.set_remote(1, {"brace_combined": False, "brace_front_frac": -1.0})
    assert not ds.panels[0].brace_combined and abs(ds.panels[0].brace_front_deg + cfg.brace_pitch_range_deg) < 1e-9


if __name__ == "__main__":
    test_mappings()
    test_apply_writes_only_direct_panels()
    test_window_builds_and_toggles()
    test_remote_setter_clips_and_maps()
    test_bridge_keeps_direct()
    test_wheel_torque_mode()
    test_a5_model_text()
    print("ok")
