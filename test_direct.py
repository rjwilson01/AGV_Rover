"""Direct actuator control: mappings and what gets written (fake sandbox, no MuJoCo)."""
import types

import numpy as np

import config
from directstate import CABLE_MODES, DirectState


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


if __name__ == "__main__":
    test_mappings()
    test_apply_writes_only_direct_panels()
    test_window_builds_and_toggles()
    print("ok")
