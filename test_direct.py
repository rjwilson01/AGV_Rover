"""Direct actuator control: mappings and what gets written (fake sandbox, no MuJoCo)."""
import types

import numpy as np

import config
from directstate import CABLE_MODES, DirectState, WHEEL_MODES, WHEEL_TORQUE_MAX_NM


class _Act:
    """An actuator that only counts as present in Data.acts once its ctrl is WRITTEN (reads, like the algo snapshot's, leave no trace)."""
    def __init__(self, data, name):
        self._d, self._n = data, name
        self.force = 0.0

    @property
    def ctrl(self):
        return self._d.acts.get(self._n, types.SimpleNamespace(ctrl=0.0)).ctrl

    @ctrl.setter
    def ctrl(self, v):
        self._d.acts[self._n] = types.SimpleNamespace(ctrl=v)


class _Data:
    def __init__(self):
        self.acts = {}

    def actuator(self, name):
        return _Act(self, name)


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
    from sensorstate import SensorState
    for chassis in ("A1", "A2", "A3", "A4", "A5"):
        cfg = config.load_config(chassis)
        ctl = types.SimpleNamespace(direct=DirectState(cfg), sensors=SensorState(cfg), flags={"wheel_law": True, "bar_len_law": True})
        w = ActuatorWindow(MagicMock(), ctl, None, MagicMock())
        for p in ctl.direct.panels:                    # rebuild each column at every level of both parts
            for lev in (0, 3, 2, 1):
                p.set_wheel_level(lev)
                p.set_hitch_level(lev)
                w._fill(p)
            p.set_cable_mode(CABLE_MODES[1])
            w._fill(p)
        w.refresh()
        w._live_tune("level_wheels") if hasattr(ctl, "params") else None
        w.set_visible(False)
        w._all_off()


def test_sensor_switches():
    from sensorstate import SensorState
    cfg = config.load_config("A2")
    s = SensorState(cfg)
    assert "imu_enabled" in s.cfg_overrides() and s.cfg_overrides()["ir_noise_std_deg"] == 0.0
    s.sw["ir"].noise = True
    assert s.cfg_overrides()["ir_noise_std_deg"] > 0.0
    s.sw["gnss"].noise = False
    assert s.cfg_overrides()["gnss_pos_noise_m"] == 0.0
    s.sw["imu"].exist = False
    assert s.imu_pitch(0.1, 0.2) == (0.0, 0.0) and s.cfg_overrides()["imu_enabled"] is False
    s.sw["enc"].exist = False
    assert s.encoder(0.3) == 0.0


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


def test_levels_algo_snapshot_and_copy():
    cfg = config.load_config("A2")
    ds = DirectState(cfg)
    names = [f"m_t{i}_{s}" for i in range(1, cfg.num_trailers + 1) for s in "lr"] + ["act_yaw_rear_1", "act_yaw_front_2", "act_slide_rear_1", "act_slide_front_2"]
    names += [f"cap_t1_t2_{c}" for c in ("tl", "tr", "bl", "br")]
    sb = _sb(cfg, names)
    sb.data.actuator("m_t1_l").ctrl = 2.0 / cfg.wheel_radius_m          # the law asks 2.0 and 1.0 m/s
    sb.data.actuator("m_t1_r").ctrl = 1.0 / cfg.wheel_radius_m
    sb.data.actuator("act_yaw_rear_1").ctrl = np.radians(10.0)
    sb.data.actuator("act_yaw_front_2").ctrl = np.radians(6.0)
    ds.apply(sb, 2.0)
    p = ds.panels[0]
    assert np.isclose(p.algo["wheel_l_mps"], 2.0) and np.isclose(p.algo["wheel_r_mps"], 1.0)
    assert np.isclose(p.algo["yaw_rear_deg"], 10.0) and np.isclose(p.algo["yaw_front_deg"], 6.0)
    assert p.wheel_level == 0 and p.hitch_level == 0
    x, y = p.algo_joy(2.0)
    assert np.isclose(y, 0.75) and np.isclose(x, 0.5)                    # the stick that reproduces 2.0 / 1.0
    ds.copy_algo(1, "wheels", 3, 2.0)
    assert p.wheel_level == 3 and np.allclose(p.wheel_speeds_mps(2.0), (2.0, 1.0))
    ds.copy_algo(1, "wheels", 2, 2.0)
    assert p.wheel_level == 2 and (p.wheel_l, p.wheel_r) == (p.algo["wheel_l_mps"], p.algo["wheel_r_mps"])
    ds.copy_algo(1, "hitch", 2, 2.0)
    assert p.hitch_level == 2 and np.allclose(p.tube_yaws_deg(), (10.0, 6.0))
    ds.copy_algo(1, "hitch", 3, 2.0)
    assert p.hitch_level == 3 and np.isclose(p.yaw_total, 16.0)
    p.set_hitch_level(1)
    assert p.hitch_level == 1 and not p.cables_combined
    p.set_wheel_level(1)
    assert p.wheel_level == 1 and p.wheel_mode == WHEEL_MODES[0]
    p.set_wheel_level(0)
    assert not p.wheels_on


def test_brace_dynamics():
    from actuatordyn import BraceDynamics
    from sensorstate import SensorState
    cfg = config.load_config("A5")
    sn = SensorState(cfg)
    d = BraceDynamics(cfg, sn)
    t, dt, deg = 0.0, 0.01, 0.0
    for _ in range(20):                                    # settled level, then the target steps to 10 deg
        d.advance("b", 0.0, t, dt); t += dt
    for _ in range(int(0.04 / dt)):                       # inside the dead time nothing moves
        deg = d.advance("b", 10.0, t, dt); t += dt
    assert abs(deg) < 1e-6
    for _ in range(100):                                   # 1 s after the dead time: the screw is rate limited
        deg = d.advance("b", 10.0, t, dt); t += dt
    s = d.state["b"]
    assert s["target_mm"] < 0.0 and 0.0 < -s["actual_mm"] < -s["target_mm"] and -s["actual_mm"] <= cfg.brace_stroke_rate_mm_s * 1.1     # + pitch shortens the brace
    for _ in range(3000):
        deg = d.advance("b", 10.0, t, dt); t += dt
    assert abs(deg - 10.0) < 1e-3                          # arrives
    sn.sw["brace"].exist = False                           # ideal: instant
    assert abs(d.advance("b", -5.0, t, dt) + 5.0) < 1e-9
    sn.sw["brace"].exist, sn.sw["brace"].noise = True, True
    d2 = BraceDynamics(cfg, sn)
    outs = [d2.advance("c", 4.0, i * dt, dt) for i in range(3000)]
    assert np.std(outs[-200:]) > 0.0                        # jitter shows


def test_slide_dynamics():
    import types
    from actuatordyn import SlideDynamics
    from sensorstate import SensorState
    cfg = config.load_config("A2")
    sn = SensorState(cfg)
    sd = SlideDynamics(cfg, sn)
    sb = types.SimpleNamespace(cfg=cfg, data=types.SimpleNamespace(time=0.0, acts={}, actuator=None), actuators={"act_slide_rear_1"})
    store = {"act_slide_rear_1": types.SimpleNamespace(ctrl=0.0)}
    sb.data.actuator = lambda n: store[n]
    for i in range(300):
        sb.data.time = i * 0.01
        store["act_slide_rear_1"].ctrl = 0.0 if i < 20 else 0.10          # retract 100 mm at step 20
        sd.step(sb)
    st = sd.state["act_slide_rear_1"]
    assert st["target_mm"] == 100.0 and 0.0 < st["actual_mm"] <= cfg.slide_stroke_rate_mm_s * 2.8 + 1e-6      # about 2.8 s of travel so far
    for i in range(300, 900):
        sb.data.time = i * 0.01
        store["act_slide_rear_1"].ctrl = 0.10
        sd.step(sb)
    assert abs(sd.state["act_slide_rear_1"]["actual_mm"] - 100.0) < 1e-6


def test_tune_keys_exist():
    """Every tune word in the Actuators window picks out at least one real config key (guards against a rename leaving a dead button)."""
    import glob, tomllib
    from actuatorwin import TUNE
    keys = set()

    def flat(d, p=""):
        for k, v in d.items():
            flat(v, p + k + ".") if isinstance(v, dict) else keys.add(p + k)
    for f in ["configs/common.toml"] + glob.glob("configs/A*.toml") + glob.glob("configs/chassis/*.toml"):
        flat(tomllib.load(open(f, "rb")))
    for name, words in TUNE.items():
        for w in words:
            assert any(w in k for k in keys), (name, w)


def test_every_tune_has_a_description():
    from algodocs import DOCS, PATH_PARTS, TUNE, TUNE_LIVE
    for name in list(TUNE) + list(TUNE_LIVE):
        title, text, eq = DOCS[name]
        assert title and text and eq, name
    assert all(n in TUNE for _, n in PATH_PARTS)


def test_bug_report_collects_state(tmp_path=None):
    import tempfile, bugreport, issuestore, config
    from manual import ManualControls
    cfg = config.load_config("A5")
    ctl = ManualControls(cfg)
    text = bugreport.collect("the L1 tick flips L2\nsecond line", ctl)
    assert text.startswith("# Bug: the L1 tick flips L2") and "Algorithm switches" in text and "Control levels" in text and "pose_corr" in text
    with tempfile.TemporaryDirectory() as d:
        p = bugreport.write("x", ctl, directory=d)
        meta, text_x = issuestore.read(p)
        assert meta["title"] == "x" and meta["status"] == "open" and meta["priority"] == "medium" and text_x.startswith("# Bug: x")
        q = bugreport.save_with_files("# Bug: y\n", [("a.png", b"\x89PNG"), ("log.txt", b"hi")], directory=d)
        body = q.read_text(encoding="utf-8")
        assert "![a.png](" in body and "[log.txt](" in body and len(list(__import__("pathlib").Path(d).glob(q.stem + "_*"))) == 2
        assert f"({q.name})" in (__import__("pathlib").Path(d) / "README.md").read_text(encoding="utf-8")


def test_issue_store():
    import tempfile, issuestore
    from pathlib import Path
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        base = dict.fromkeys(issuestore.FIELDS, "")
        for i, status in (("3", "closed"), ("2", "open"), ("1", "in-progress")):
            issuestore.save(d / f"{i}.md", dict(base, id=i, type="feat", title=f'a: "b" | {i}', status=status, priority="low"), "text\n\n---\nrule")
        assert [m["id"] for _, m in issuestore.list_issues(d)] == ["1", "2", "3"]
        meta, body = issuestore.read(d / "2.md")
        assert meta["title"] == 'a: "b" | 2' and body.strip() == "text\n\n---\nrule"
        assert "\\| 2" in (d / "README.md").read_text(encoding="utf-8")
        try:
            issuestore.save(d / "2.md", dict(meta, status="done"), body)
            raise AssertionError("bad status accepted")
        except ValueError:
            pass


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
    p.brace_mm = 20.0                                                    # length mode: the brace (above the bar) 20 mm longer
    r, f = p.brace_degs(cfg)
    d, h = cfg.brace_d_m, cfg.brace_h_m
    want = np.degrees(np.arcsin((d * d + h * h - (np.hypot(d, h) + 0.02) ** 2) / (2 * d * h)))
    assert r < 0 and abs(r - want) < 1e-9 and f == r                      # longer brace above = drawbar pitched down
    ds.set_remote(1, {"brace_combined": False, "brace_front_frac": -1.0})
    assert not ds.panels[0].brace_combined and abs(ds.panels[0].brace_front_deg + cfg.brace_pitch_range_deg) < 1e-9


if __name__ == "__main__":
    test_mappings()
    test_apply_writes_only_direct_panels()
    test_window_builds_and_toggles()
    test_remote_setter_clips_and_maps()
    test_bridge_keeps_direct()
    test_levels_algo_snapshot_and_copy()
    test_sensor_switches()
    test_tune_keys_exist()
    test_every_tune_has_a_description()
    test_bug_report_collects_state()
    test_issue_store()
    test_brace_dynamics()
    test_slide_dynamics()
    test_wheel_torque_mode()
    test_a5_model_text()
    print("ok")
