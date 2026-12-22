"""Smoke test of Sandbox.step (joystick steering, lead swap) against a stand-in for MuJoCo:   python test_sandbox_smoke.py

There is no physics here: the model is a set of names, the data a set of numbers. It only proves the wiring (joystick -> lead command
-> controller -> actuator names and signs, and the swap), not the dynamics. The dynamics need a run in real MuJoCo.
"""
from __future__ import annotations

import sys
import types

import numpy as np


class _Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Act:
    def __init__(self):
        self._ctrl = np.float64(0.0)
        self.force = np.float64(0.0)

    @property
    def ctrl(self):
        return self._ctrl

    @ctrl.setter
    def ctrl(self, v):
        self._ctrl = np.float64(v)


class FakeData:
    def __init__(self, n):
        self.time = 1.0
        self.n = n
        self._act, self._joint = {}, {}
        self.shift = {}                                              # test rig: push chassis i away from where it starts
        self.mocap_pos = np.zeros((8, 3))
        self.mocap_quat = np.tile(np.array([1.0, 0.0, 0.0, 0.0]), (8, 1))
        self.xfrc_applied = np.zeros((40, 6))
        self.xmat = np.tile(np.eye(3).ravel(), (40, 1))              # per-body orientation, as in MuJoCo

    def body(self, name):
        i = int(name.split("_")[1]) if name.startswith("trailer_") else 1
        pos = np.array([-1.7 * (i - 1), 0.0, 0.3]) + self.shift.get(i, 0.0)
        return _Obj(xquat=np.array([1.0, 0.0, 0.0, 0.0]), xmat=np.eye(3).ravel(), xpos=pos, xipos=pos + np.array([0.0, 0.0, -0.02]))

    def actuator(self, name):
        return self._act.setdefault(name, _Act())

    def joint(self, name):
        return self._joint.setdefault(name, _Obj(qpos=np.array([0.0])))

    def tendon(self, name):
        return _Obj(length=np.float64(1.0))


def _fake_model(cfg):
    n = cfg.num_trailers
    acts = [f"m_t{i}_{s}" for i in range(1, n + 1) for s in ("l", "r")]
    joints = []
    for j in range(1, n):
        acts += [f"act_slide_rear_{j}", f"act_slide_front_{j + 1}", f"act_yaw_rear_{j}", f"act_yaw_front_{j + 1}"]
        acts += [f"cap_t{j}_t{j + 1}_{c}" for c in ("tl", "tr", "bl", "br")]
        joints += [f"slide_rear_{j}", f"slide_front_{j + 1}", f"yaw_rear_{j}", f"yaw_front_{j + 1}"]
    def body(name):                                                   # only the rig asks for bodies by name
        k = int(name.split("_")[1])
        return _Obj(id=10 + k, mocapid=[k - 1]) if name.startswith("plate_") else _Obj(id=k, mocapid=[-1])
    return _Obj(nu=len(acts), njnt=len(joints), actuator=lambda i: _Obj(name=acts[i]), joint=lambda i: _Obj(name=joints[i]), body=body)


_RESETS: list = []


def _sandbox(preset="A2", **over):
    sys.modules.setdefault("mujoco", types.SimpleNamespace(mj_kinematics=lambda m, d: None, mj_forward=lambda m, d: None,
                                                           mj_resetData=lambda m, d: _RESETS.append(1),
                                                           mj_objectVelocity=lambda m, d, kind, i, res, flg: res.__setitem__(slice(None), 0.0),
                                                           mjtObj=types.SimpleNamespace(mjOBJ_BODY=1)))
    from config import load_config
    from sandbox import Sandbox
    cfg = load_config(preset)
    if over:
        from dataclasses import replace
        cfg = replace(cfg, **over)
    sb = Sandbox(cfg, _fake_model(cfg), FakeData(cfg.num_trailers))
    sb.ctl.pause_on_compression = False
    return sb, cfg


def _wheels(sb, cfg):
    return [float(sb.data.actuator(f"m_t{i}_{s}").ctrl) for i in range(1, cfg.num_trailers + 1) for s in ("l", "r")]


def test_joystick_forward_drives_every_wheel_forward():
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.set_joystick(0.0, 1.0)
    sb.step()
    w = _wheels(sb, cfg)
    assert all(x > 0.0 for x in w), w
    assert abs(w[0] - cfg.v_center_mps / cfg.wheel_radius_m) < 1e-6              # full stick = joystick full-scale speed (default v_center)


def test_setpoints_are_ignored_in_joystick_mode_and_stick_at_centre_stops():
    sb, cfg = _sandbox()
    sb.ctl.params[0].value = 1.0                                                  # lead_speed set-point
    sb.ctl.set_steer_mode("joystick")
    sb.step()
    assert all(abs(x) < 1e-9 for x in _wheels(sb, cfg))


def test_stick_left_is_a_left_turn_right_wheel_faster():
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.set_joystick(-1.0, 1.0)
    sb.step()
    w = _wheels(sb, cfg)
    assert w[1] > w[0], w[:2]


def test_followers_read_the_leads_trail_when_driven_by_the_stick():
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.set_joystick(-1.0, 1.0)
    sb.step()
    assert sb.controller.follow_override is None
    sb.ctl.set_steer_mode("setpoints")
    sb.step()
    assert sb.controller.follow_override == 0.0                                   # set-point mode: the follower set-point rules


def test_reset_all_puts_the_train_back_and_starts_the_controller_afresh():
    import manual as M
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.set_joystick(0.0, 1.0)
    sb.step()
    old, n0 = sb.controller, len(_RESETS)
    sb.ctl.level_manual, sb.ctl.level_poses = True, [(0.0, 0.0, 0.0)] * cfg.num_trailers
    sb.ctl.key(M.KEY_R)
    assert sb.ctl.reset_run_requested and not sb.ctl.level_manual
    sb.step()
    assert sb.controller is not old and len(_RESETS) == n0 + 1 and not sb.ctl.reset_run_requested
    sb.reset_controller()                                                         # 'Clear trail': a new controller, no physics reset
    assert len(_RESETS) == n0 + 1


def test_speed_settings_come_from_the_config_and_survive_a_reload():
    import manual as M
    sb, cfg = _sandbox()
    assert sb.ctl.steps_per_frame == cfg.view_steps_per_frame and sb.ctl.ui_hz == cfg.view_ui_hz
    sb.ctl.steps_per_frame, sb.ctl.ui_hz = 7, 40.0
    new = M.ManualControls(cfg)
    new.copy_state_from(sb.ctl)
    assert (new.steps_per_frame, new.ui_hz) == (7, 40.0)


def test_rig_plates_follow_their_setpoints_and_the_tether_acts_at_the_chassis_centre():
    sb, cfg = _sandbox(view_plates=True)
    assert sb.rig and not sb.ctl.flags["wheel_law"] and not sb.ctl.flags["bar_len_law"] and not sb.ctl.flags["bar_yaw_law"]
    sb.ctl.params[[p.key for p in sb.ctl.params].index("plate_rate")].value = 1000.0
    for key, v in (("plate2_roll", 10.0), ("plate2_pitch", 6.0)):
        next(p for p in sb.ctl.params if p.key == key).value = v
    sb.step()                                                                              # the first step only records where each chassis is
    d = sb.data
    d.time += 0.1
    sb.step()
    assert np.allclose(d.mocap_pos[0], [0.0, 0.0, cfg.view_plate_height_m]) and np.allclose(d.mocap_pos[1], [-1.7, 0.0, cfg.view_plate_height_m])
    assert np.allclose(d.mocap_quat[0], [1, 0, 0, 0])                                      # plate 1 stays level
    q = d.mocap_quat[1]
    assert q[1] > 0.0 and q[2] < 0.0, q                                                    # roll + about x; pitch + (rises toward the front) = rotation about -y
    assert np.allclose(d.xfrc_applied[1:3, :], 0.0), "no force while every chassis is at its anchor"
    d.shift[2] = np.array([0.1, 0.0, 0.0])                                                 # chassis 2 pushed 0.1 m ahead
    d.time += 0.1
    sb.step()
    f = d.xfrc_applied[2]
    assert abs(f[0] + cfg.view_tether_k * 0.1) < 1e-6 and abs(f[1]) < 1e-9 and abs(f[2]) < 1e-9, f
    assert abs(f[4] - (-10.0)) < 1e-6, f                                                  # F at the chassis centre, CoM 0.02 m below it: torque = arm x F


def test_rig_plate_height_reaches_a_continuous_slope_at_the_height_rate():
    sb, cfg = _sandbox(view_plates=True)
    h = next(p for p in sb.ctl.params if p.key == "plate1_height")
    assert h.hi >= 1.4, "the slider must reach spacing x tan(20 deg)"
    h.value = 1.4
    sb.ctl.params[[p.key for p in sb.ctl.params].index("plate_height_rate")].value = 0.5
    sb.step()
    for _ in range(10):
        sb.data.time += 0.1
        sb.step()                                                                          # 10 x 0.1 s at 0.5 m/s = 0.5 m more
    z = sb.data.mocap_pos[0][2]
    assert abs(z - (cfg.view_plate_height_m + 0.5)) < 1e-6, z


def test_run_windows_read_the_same_forces_as_the_sandbox():
    """testwindows.TestWindows feeds the Forces and Levels windows from a scripted run's model/data/controller (here with a mock Tk)."""
    from unittest.mock import MagicMock
    sb, cfg = _sandbox()
    sb.step()
    import testwindows
    tw = testwindows.TestWindows(cfg, sb.model, sb.data, lambda: sb.controller, tk_module=MagicMock())
    mine, theirs = tw.sb.force_snapshot(1), sb.force_snapshot(1)
    assert mine is not None and mine == theirs, (mine, theirs)
    tw.request_show("forces")                                   # F2 hides the shown window, once
    assert tw.update(min_interval_s=0.0) and tw.forces.visible is False
    tw.request_show("forces")
    assert tw.update(min_interval_s=0.0) and tw.forces.visible is True
    assert tw.sb.levels_measured_balls() == sb.levels_measured_balls()


def test_stick_and_setpoints_show_the_same_command():
    from dataclasses import replace
    from config import load_config
    from manual import ManualControls
    m = ManualControls(replace(load_config("A2"), num_trailers=2))
    m.set_steer_mode("joystick"); m.set_joystick(0.5, 0.8)
    v, k = m.lead_command()
    assert abs(m.get("lead_speed") - v) < 1e-9 and abs(m.get("lead_kappa") - k) < 1e-9 and v > 0 > k
    m.set_steer_mode("setpoints"); m.joy = [0.0, 0.0]; m.lead_command()
    assert abs(m.joy[0] - 0.5) < 1e-6 and abs(m.joy[1] - 0.8) < 1e-6


def test_descender_clearance_shrinks_with_a_dip_in_the_ground():
    from config import load_config
    c = load_config("A2")
    assert abs(c.descender_clearance_m(0.0) - 0.15) < 1e-9          # level with the axle: one wheel radius above the ground
    assert c.descender_clearance_m(10.0) < c.descender_clearance_m(5.0) < 0.15
    assert c.descender_clearance_m(20.0) < 0.0                       # about 18 degrees of dip and the tip digs in


def test_cad_meshes_replace_the_simple_shapes_in_the_view_only(tmp_path=None):
    import dataclasses as D, os, struct, tempfile, xml.etree.ElementTree as ET
    from config import load_config
    from xml_builder import generate_mujoco_xml
    d = tempfile.mkdtemp()
    for n in ("c1", "c1lw", "c1rw"):
        open(os.path.join(d, n + ".stl"), "wb").write(b"\0" * 80 + struct.pack("<I", 0))
    cfg = D.replace(load_config("A2"), num_trailers=2, view_meshes=True, view_mesh_dir=d)
    r = ET.fromstring(generate_mujoco_xml(cfg))
    meshes = [g for g in r.iter("geom") if g.get("type") == "mesh"]
    assert len(meshes) == 6 and all(g.get("contype") == "0" and g.get("mass") == "0" for g in meshes)
    assert all(m.get("scale") == "0.001 0.001 0.001" for m in r.iter("mesh"))
    assert [g.get("name") for g in r.iter("geom") if g.get("group") == "3" and g.get("name")] == ["t1_chassis", "t2_chassis"]
    off = ET.fromstring(generate_mujoco_xml(D.replace(cfg, view_meshes=False)))
    assert not list(off.iter("mesh")) and not [g for g in off.iter("geom") if g.get("group") == "3"]


def test_level_wheels_drive_toward_the_tipping_side():
    import numpy as np
    sb, _ = _sandbox()
    sb.ctl.flags["level_wheels"] = True
    # a chassis pitched nose UP by 5 degrees (xmat[2,0] = sin(pitch)): the centre of gravity is behind the axle, so the wheels reverse
    R = np.eye(3)
    R[2, 0] = np.sin(np.deg2rad(5.0)); R[0, 0] = np.cos(np.deg2rad(5.0))
    sb.data.xmat[:] = R.ravel()
    adds = sb._level_wheels()
    assert adds and all(a < 0 for a in adds), adds
    sb.data.xmat[:] = np.eye(3).ravel()
    assert all(abs(a) < 1e-9 for a in sb._level_wheels())


def test_rig_off_by_default_has_no_plates_and_no_rig_params():
    sb, cfg = _sandbox()
    assert not sb.rig and not any(p.key.startswith("plate") for p in sb.ctl.params)


def test_swap_lead_pulls_from_the_caboose():
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.toggle_swap()
    sb.ctl.set_joystick(0.0, 1.0)
    sb.step()
    assert sb.swapped
    w = _wheels(sb, cfg)
    assert all(x < 0.0 for x in w), w                                             # own forward of the caboose is physical backward
    assert abs(w[-1] + cfg.v_center_mps / cfg.wheel_radius_m) < 1e-6              # the caboose is the lead and runs at the commanded speed
    assert "caboose" in sb.ctl.readout


def test_swap_back_restores_front_lead():
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.toggle_swap()
    sb.step()
    sb.ctl.toggle_swap()
    sb.ctl.set_joystick(0.0, 1.0)
    sb.step()
    assert not sb.swapped and all(x > 0.0 for x in _wheels(sb, cfg))


def test_swap_stops_the_lead_and_centres_the_stick():
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.set_joystick(0.4, 0.9)
    sb.ctl.params[0].value = 0.7
    sb.ctl.toggle_swap()
    assert sb.ctl.joy == [0.0, 0.0] and sb.ctl.get("lead_speed") == 0.0


def test_state_survives_a_reload():
    from manual import ManualControls
    sb, cfg = _sandbox()
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.toggle_swap()
    sb.ctl.joy_latch = True
    new = ManualControls(cfg)
    new.copy_state_from(sb.ctl)
    assert (new.steer_mode, new.swapped, new.joy_latch) == ("joystick", True, True)


def test_every_wheel_is_commanded_whoever_leads_and_a_welded_base_is_flagged():
    """The train is 6WD in command, front or caboose lead. With --base fixed only the welded trailer's wheels can be seen turning."""
    for swapped in (False, True):
        sb, cfg = _sandbox()
        sb.base = "fixed"
        sb.ctl.set_steer_mode("joystick")
        if swapped:
            sb.ctl.toggle_swap()
        sb.ctl.set_joystick(0.0, 1.0)
        sb.step()
        w = _wheels(sb, cfg)
        assert all(abs(x) > 1.0 for x in w), (swapped, w)
        assert "WELDED" in sb.ctl.readout
    sb, cfg = _sandbox()
    sb.step()
    assert "BASE" not in sb.ctl.readout


def test_a1_chassis_also_works_swapped():
    sb, cfg = _sandbox("A1")
    sb.ctl.set_steer_mode("joystick")
    sb.ctl.toggle_swap()
    sb.ctl.set_joystick(0.0, 1.0)
    sb.step()
    assert all(x < 0.0 for x in _wheels(sb, cfg))


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except Exception as exc:                       # noqa: BLE001  (a smoke test reports every failure)
                failed += 1
                import traceback
                traceback.print_exc()
                print(f"FAIL {name}: {exc!r}")
    sys.exit(1 if failed else 0)
