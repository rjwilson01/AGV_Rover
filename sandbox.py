"""Physics + the REAL controller, driven by manual inputs, for --view.

Each frame:
  1. the IR camera model reads the true trailer orientations (as in a normal run);
  2. the real controller step() runs with an open-loop lead (speed and curvature come from the set-points or the joystick) and,
     optionally, a fixed curvature that every follower sees (the path ahead). With 'Swap lead' the caboose leads: the controller then
     runs on the mirrored train (leadswap.py) and its outputs are turned back into physical commands;
  3. per algorithm switch (see manual.py) the controller's output OR your manual set-point is written to the actuators;
  4. the hitch cables are sized exactly as in main.py.
So what you see here is what main.py would command from the same inputs. (main.py's actuator code is mirrored here, not
shared: if you change one, change the other.)
"""
from __future__ import annotations

from dataclasses import replace

import mujoco
import numpy as np

from bar_geometry import ball_ypr_from_trailer_relative, trailer_cable_len
from BaseSnakeController import calc_cable_len, create_controller, quat_to_euler
from ir_camera import IRCameraModel, relative_euler
from leadswap import (mirror_cfg, mirror_ir, mirror_pose, unmirror_bar_lengths, unmirror_bar_yaws, unmirror_joint_yaws,
                      unmirror_states, unmirror_wheels)
from manual import ManualControls

CORNER_SIGNS = (("tl", 1.0, 1.0), ("tr", -1.0, 1.0), ("bl", 1.0, -1.0), ("br", -1.0, -1.0))   # same as main.py


class Sandbox:
    def __init__(self, cfg, model, data):
        self.cfg = cfg
        self.model, self.data = model, data
        self.ctl = ManualControls(cfg)
        self.base_cfg = cfg
        self.cfg = replace(cfg, **self.ctl.cfg_overrides())
        self.swapped = bool(self.ctl.swapped)               # the lead the running controller was built for
        self.controller = self._make_controller()
        self.ir = IRCameraModel(self.cfg)
        self.actuators = {model.actuator(i).name for i in range(model.nu)}
        self.joints = {model.joint(i).name for i in range(model.njnt)}
        self.base = "free"                                   # set by viewmodel: free, fixed (trailer 1 welded) or planar
        self.sim_time = 0.0
        self.level_adds = []
        self.rig = False                                     # test rig: plates under the chassis, tethers at their centres (see _rig_step)
        self._rig_anchor, self._rig_t, self._plate_ang, self._tether, self._plate_h = None, 0.0, [], [], []
        if getattr(cfg, "view_plates", False):
            try:
                for i in range(1, cfg.num_trailers + 1):
                    model.body(f"plate_{i}")
                self.rig = True
                self._plate_ang = [[0.0, 0.0] for _ in range(cfg.num_trailers)]
                self._plate_h = [float(cfg.view_plate_height_m)] * cfg.num_trailers
            except Exception:
                print("[view] view_plates is on but the model has no plates: reload the model (Reload XML)")
        self._grace_until = 0.0
        self._cells = None                              # load-cell models, created on the first recorded sample
        self.states = []
        from actuatordyn import BraceDynamics, SlideDynamics
        self.brace_dyn = BraceDynamics(self.cfg, self.ctl.sensors)
        self.slide_dyn = SlideDynamics(self.cfg, self.ctl.sensors)
        self._last_flags = self._sig()
        self.baseline = [None] * max(cfg.num_trailers - 1, 0)      # resting cable sum per hitch (tared at 0.5 s or by the button)
        self._cable_sum = [0.0] * max(cfg.num_trailers - 1, 0)

    # open-loop lead: speed and curvature from the set-points or the joystick, in the lead's own frame (up = its forward)
    def _drive(self, t):
        return self.ctl.lead_command()

    def _own_cfg(self):
        """The config the controller works with: the physical one, or the mirrored one while the caboose leads."""
        return mirror_cfg(self.cfg) if self.swapped else self.cfg

    def _make_controller(self):
        ctl = create_controller(self._own_cfg())
        ctl.drive = self._drive
        return ctl

    def _sync_lead(self) -> None:
        """'Swap lead' pressed: rebuild the controller for the other end (its history starts again; the physics goes on)."""
        if self.ctl.swapped != self.swapped:
            self.swapped = bool(self.ctl.swapped)
            self.controller = self._make_controller()
            self.ir = IRCameraModel(self.cfg)

    def _sig(self):
        """What a config rebuild depends on: the algorithm flags and the sensor exist / noise switches."""
        return (dict(self.ctl.flags), self.ctl.sensors.sig())

    def _sync_cfg(self) -> None:
        if self._sig() != self._last_flags:
            self._last_flags = self._sig()
            self.cfg = replace(self.base_cfg, **self.ctl.cfg_overrides())
            self.controller.cfg = self._own_cfg()
            self.ir = IRCameraModel(self.cfg)

    def apply_cfg(self, cfg) -> None:
        """Live parameter edit: swap in a new config without rebuilding the model (the controller restarts; the physics goes on).
        Parameters that change the model itself need a reload (configsession.py keeps those at their built values)."""
        from manual import FLAGS
        self.base_cfg = cfg
        self.ctl.sensors.base = cfg
        for name, _, _, field in FLAGS:                       # a switch that mirrors a config field follows the config
            if field is not None and name != "ball_hold_ir" and hasattr(cfg, field):
                self.ctl.flags[name] = bool(getattr(cfg, field))
        self.cfg = replace(cfg, **self.ctl.cfg_overrides())
        self.controller = self._make_controller()
        self.ir = IRCameraModel(self.cfg)
        self._last_flags = self._sig()

    # -- one frame ------------------------------------------------------------------------------------------------
    def reset_controller(self) -> None:
        """Forget the trail and every history (the physics goes on): the controller starts afresh from where the train is."""
        self.controller = self._make_controller()
        self.ir = IRCameraModel(self.cfg)

    def reset_run(self) -> None:
        """Put the train back to its starting state (mj_resetData / keyframe 0) and start the controller afresh."""
        model, data = self.model, self.data
        if getattr(model, "nkey", 0):
            mujoco.mj_resetDataKeyframe(model, data, 0)
        else:
            mujoco.mj_resetData(model, data)
        mujoco.mj_forward(model, data)
        n = max(self.cfg.num_trailers - 1, 0)
        self.baseline, self._cable_sum = [None] * n, [0.0] * n
        self._grace_until = 0.0
        self._rig_anchor = None
        if self.rig:
            self._plate_ang = [[0.0, 0.0] for _ in range(self.cfg.num_trailers)]
            self._plate_h = [float(self.cfg.view_plate_height_m)] * self.cfg.num_trailers
        self.reset_controller()

    def step(self) -> None:
        if self.ctl.reset_run_requested:
            self.ctl.reset_run_requested = False
            self.reset_run()
        self._sync_lead()
        self._sync_cfg()
        cfg, data, model, ctl = self.cfg, self.data, self.model, self.ctl
        t = float(data.time)
        mujoco.mj_kinematics(model, data)
        quats = [data.body(f"trailer_{i}").xquat for i in range(1, cfg.num_trailers + 1)]
        ir = self.ir.measure(t, quats)
        if not self.ctl.sensors.exist("ir"):                      # no camera: the controller reads zero relative angles
            ir = [type(r)(0.0, 0.0, 0.0) for r in ir]
        self._last_ir = ir
        pos_xy = np.array(data.body("trailer_1").xpos[:2], dtype=float)
        hdg = self._ground_pose(1)[2]                            # trailer 1: what telemetry logs, whoever leads (ground-projected: roll and pitch do not leak in)
        self.controller.sim_time = t
        # The followers' own curvature set-point only applies in set-point mode. Driving with the stick, they read the lead's trail
        # (before this, the set-point's 0.0 overrode the trail, so every follower was told "straight" whatever the lead did).
        self.controller.follow_override = ctl.get("follow_kappa") if ctl.steer_mode != "joystick" else None
        if hasattr(self.controller, "measured_world"):           # layered control (A2): measured poses for L3 and the Levels window; your dragged poses
            n = cfg.num_trailers
            world = [self._ground_pose(i) for i in range(1, n + 1)]
            if self.swapped:                                     # own order and own heading (physical -x is own forward)
                world = [(x, y, float(np.arctan2(np.sin(h + np.pi), np.cos(h + np.pi)))) for x, y, h in reversed(world)]
            self.controller.measured_world = world
            self.controller.levels_manual_poses = ctl.level_poses if ctl.level_manual else None
        if self.swapped:                                         # the controller sees the mirrored train, led by the caboose
            lead_pos, lead_hdg = mirror_pose(np.array(data.body(f"trailer_{cfg.num_trailers}").xpos[:2], dtype=float),
                                             self._ground_pose(cfg.num_trailers)[2])
            wheel_vels, joint_yaws, bar_lengths = self.controller.step(lead_pos, lead_hdg, ir_readings=mirror_ir(ir))
            wheel_vels = unmirror_wheels(wheel_vels)
            joint_yaws = unmirror_joint_yaws(joint_yaws)
            bar_lengths = unmirror_bar_lengths(bar_lengths)
            own_bar_yaws = unmirror_bar_yaws(self.controller.last_bar_yaws)
            self.states = unmirror_states(self.controller.last_follow_states)
        else:
            wheel_vels, joint_yaws, bar_lengths = self.controller.step(pos_xy, hdg, ir_readings=ir)
            own_bar_yaws = list(self.controller.last_bar_yaws)
            self.states = list(self.controller.last_follow_states)
        sgn = cfg.joint_yaw_sign
        joint_yaws = [sgn * y for y in joint_yaws]
        bar_yaws = [(sgn * a, sgn * b) for a, b in own_bar_yaws]

        # --- wheels
        if ctl.flags["wheel_law"]:
            for name, w in zip(self._wheel_names(), wheel_vels):
                data.actuator(name).ctrl = w
        else:
            v = ctl.get("wheel_speed") / cfg.wheel_radius_m
            for name in self._wheel_names():
                data.actuator(name).ctrl = v
        self.level_adds = self._level_wheels() if ctl.flags.get("level_wheels") else []
        for i, add in enumerate(self.level_adds, start=1):                 # added on top of whatever the wheels were told
            for s in ("l", "r"):
                a = data.actuator(f"m_t{i}_{s}")
                a.ctrl = float(a.ctrl.item() if hasattr(a.ctrl, "item") else a.ctrl) + add

        # --- hitches
        rad = np.deg2rad
        _, r_max = cfg.rear_bar_range_m
        _, f_max = cfg.front_bar_range_m
        for j in range(1, cfg.num_trailers):
            k = j - 1
            r_cmd, f_cmd = bar_lengths[k] if ctl.flags["bar_len_law"] else (ctl.get(f"h{j}_rear"), ctl.get(f"h{j}_front"))
            if ctl.flags["bar_yaw_law"]:
                y_cmd, (psi_r, psi_f) = joint_yaws[k], bar_yaws[k]
            else:
                y_cmd = rad(ctl.get(f"h{j}_yaw"))
                psi_r = float(np.clip(y_cmd / 2.0, rad(cfg.rear_bar_yaw_range_deg[0]), rad(cfg.rear_bar_yaw_range_deg[1])))
                psi_f = float(np.clip(y_cmd / 2.0, rad(cfg.front_bar_yaw_range_deg[0]), rad(cfg.front_bar_yaw_range_deg[1])))
            rear_act, front_act = f"act_slide_rear_{j}", f"act_slide_front_{j + 1}"
            if rear_act in self.actuators:
                data.actuator(rear_act).ctrl = r_max - r_cmd
            if front_act in self.actuators:
                data.actuator(front_act).ctrl = f_max - f_cmd
            if self.ctl.bars:
                enc = ctl.sensors.encoder
                psi_r_m = enc(float(data.joint(f"yaw_rear_{j}").qpos.item()))
                psi_f_m = enc(float(data.joint(f"yaw_front_{j + 1}").qpos.item()))
                psi_r_c, psi_f_c = (psi_r_m, psi_f_m) if cfg.cable_use_measured_tubes else (psi_r, psi_f)
                r_c, f_c = r_cmd, f_cmd
                if cfg.cable_use_measured_tubes:
                    if rear_act in self.actuators and f"slide_rear_{j}" in self.joints:
                        r_c = r_max - float(data.joint(f"slide_rear_{j}").qpos.item())
                    if front_act in self.actuators and f"slide_front_{j + 1}" in self.joints:
                        f_c = f_max - float(data.joint(f"slide_front_{j + 1}").qpos.item())
                y_ball = y_cmd - psi_r_c - psi_f_c
                if ctl.flags["ball_hold_ir"]:
                    _, p_ball, r_ball = ball_ypr_from_trailer_relative((ir[k].yaw, ir[k].pitch, ir[k].roll), psi_r_m, psi_f_m)
                else:
                    p_ball, r_ball = rad(ctl.get(f"h{j}_pitch")), rad(ctl.get(f"h{j}_roll"))
                data.actuator(f"act_yaw_rear_{j}").ctrl = psi_r
                data.actuator(f"act_yaw_front_{j + 1}").ctrl = psi_f
                for code, ys, zs in CORNER_SIGNS:
                    data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                        trailer_cable_len(psi_r_c, psi_f_c, (y_ball, p_ball, r_ball), ys, zs, cfg, r_c, f_c)
                        - cfg.cable_preload_offset_m)
            else:
                p_ball, r_ball = rad(ctl.get(f"h{j}_pitch")), rad(ctl.get(f"h{j}_roll"))
                for code, ys, zs in CORNER_SIGNS:
                    data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                        calc_cable_len(-y_cmd, -p_ball, r_ball, ys, zs, cfg, rear_bar_m=r_cmd, front_bar_m=f_cmd)
                        - cfg.cable_preload_offset_m)
        ctl.direct.apply(self, ctl.get("joy_speed_max"))          # Actuators window: hand-driven wheels / hitches override the laws
        self.slide_dyn.step(self)                                 # bar slide targets become the lead screw's actual retraction
        self.brace_dyn.step(self)                                 # brace targets become the lead screw's actual position (delay, speed limit)
        if self.rig:
            self._apply_plate_friction()
            self._rig_step()
        self._rec = dict(hdg=hdg, joint_yaws=list(joint_yaws), bar_yaws=list(bar_yaws), ir=ir, bar_lengths=list(bar_lengths))
        v_lead, k_lead = ctl.lead_command()
        rtf = getattr(ctl, "rtf", None)
        head = (f"LEAD {ctl.lead_label()} | steering {ctl.steer_mode} | v {v_lead:+.2f} m/s  curvature {k_lead:+.3f} /m"
                + ("   (own forward = -x: pulled from the back)" if self.swapped else "")
                + (f"\nSIM TIME runs at {rtf:.2f}x real time ({ctl.steps_now} physics steps per frame = controller every {1000.0 * ctl.steps_now * float(self.model.opt.timestep):.0f} ms)"
                   + ("  <- SLOWER than real time: lower the redraw rate or raise the cap" if rtf < 0.9 else "") if rtf else ""))
        if self.base == "fixed":
            head += "\nBASE fixed: trailer 1 is WELDED to the world, so the train cannot move. All wheels are commanded; only the trailer free to spin shows it. Restart with --base free."
        elif self.base == "planar":
            head += "\nBASE planar: trailer 1 cannot turn, so the train cannot steer. Restart with --base free."
        ctl.readout = head + "\n" + self.readout_text(ir, bar_lengths, bar_yaws, joint_yaws)
        if ctl.pause_on_compression:
            self._check_compression(t)
        if ctl.alert:
            ctl.readout = ctl.alert + "\n" + ctl.readout

    def _apply_plate_friction(self) -> None:
        """The plates' sliding friction follows the 'plate friction' parameter live (no model reload): friction = tension without slip."""
        mu = float(self.ctl.get("plate_friction"))
        if getattr(self, "_mu_applied", None) == mu:
            return
        for i in range(1, self.cfg.num_trailers + 1):
            self.model.geom_friction[self.model.geom(f"plate_{i}_geom").id, 0] = mu
        self._mu_applied = mu

    def record_sample(self, telemetry) -> None:
        """Send one row to a TelemetryManager: the same channels (and PlotJuggler layout) as a normal run, from the sandbox state,
        plus view/* channels with the set-points and switches so a recording can be interpreted."""
        from telemetry_pack import cables_and_positions, hitch_names, joint_eulers, loadcell_metrics, tension_forces, trailer_hitch_metrics, wheel_contact_metrics
        r = getattr(self, "_rec", None)
        if r is None:
            return
        cfg, data, ctl = self.cfg, self.data, self.ctl
        tendons, capstans = hitch_names(cfg)
        quats = [data.body(f"trailer_{i}").xquat for i in range(1, cfg.num_trailers + 1)]
        extra = dict(self.controller.get_telemetry())
        if self.swapped:                                         # per-trailer and per-hitch channels come in the lead's own numbering: put them back
            dropped = {k for k in extra if k.startswith(("trailer", "joint")) and "/" in k}
            for k in dropped:
                extra.pop(k)
            if dropped:                                          # only what this controller emits (A1 has no bar commands)
                for i, (v, w) in enumerate(self.states, start=1):
                    extra[f"trailer{i}/v_cmd_mps"], extra[f"trailer{i}/omega_cmd_rad_s"] = round(float(v), 4), round(float(w), 4)
                lev = getattr(self.controller, "last_levels", None)
                if lev and getattr(cfg, "control_levels", False):      # layered control: physical numbering; poses stay in the lead's own frame
                    n = len(lev["kappa"])
                    for i, (k, (x, y, th)) in enumerate(zip(reversed(lev["kappa"]), reversed(lev["poses"])), start=1):
                        extra[f"trailer{i}/L1_kappa_des"] = round(-float(k), 4)      # the mirror flips the turn direction
                        extra[f"trailer{i}/L2_x_des_m"], extra[f"trailer{i}/L2_y_des_m"] = round(float(x), 3), round(float(y), 3)
                        extra[f"trailer{i}/L2_hdg_des_deg"] = round(float(np.degrees(th)), 2)
                for h, (r_cmd, f_cmd) in enumerate(r["bar_lengths"], start=1):
                    extra[f"joint{h}/rear_bar_cmd_m"], extra[f"joint{h}/front_bar_cmd_m"] = round(float(r_cmd), 4), round(float(f_cmd), 4)
        if self.rig:
            for i, ang in enumerate(self._plate_ang, start=1):
                extra[f"rig/plate{i}_roll_deg"], extra[f"rig/plate{i}_pitch_deg"] = round(ang[0], 3), round(ang[1], 3)
            for i, th in enumerate(self._tether, start=1):
                extra[f"rig/tether{i}_fx_N"], extra[f"rig/tether{i}_fy_N"], extra[f"rig/tether{i}_tz_Nm"] = round(th[0], 2), round(th[1], 2), round(th[2], 2)
        if ctl.flags.get("level_wheels"):
            for i, add in enumerate(self.level_adds, start=1):
                p, pr = self.chassis_pitch(i)
                extra[f"level/trailer{i}_pitch_deg"], extra[f"level/trailer{i}_pitch_rate_dps"] = round(float(np.degrees(p)), 3), round(float(np.degrees(pr)), 3)
                extra[f"level/trailer{i}_wheel_add_rads"] = round(add, 3)
        extra["view/lead_swapped"] = int(self.swapped)
        extra["view/steer_joystick"] = int(ctl.steer_mode == "joystick")
        extra["view/joy_x"], extra["view/joy_y"] = round(ctl.joy[0], 3), round(ctl.joy[1], 3)
        extra.update(trailer_hitch_metrics(cfg, data, quats, r["joint_yaws"], r["bar_yaws"], self.joints))
        extra.update(wheel_contact_metrics(cfg, self.model, data))
        for p in ctl.params[:4]:
            extra[f"view/{p.key}"] = round(float(p.value), 4)
        for name, on in ctl.flags.items():
            extra[f"view/algo_{name}"] = int(on)
        cables, positions = cables_and_positions(cfg, data, capstans, tendons)
        forces = tension_forces(data, capstans, tendons)
        if self._cells is None:
            from loadcell import LoadCell
            self._cells = ([LoadCell(cfg, ch) for ch in range(4 * (cfg.num_trailers - 1))],
                           [LoadCell(cfg, 100 + ch) for ch in range(cfg.num_trailers - 1)],
                           [0.0] * (cfg.num_trailers - 1))
        extra.update(loadcell_metrics(cfg, self.model, data, forces, tendons, *self._cells))
        telemetry.update(float(data.time), np.array(data.body("trailer_1").xpos[:2], dtype=float), r["hdg"], r["joint_yaws"],
                         joint_eulers(cfg, data, quats), forces, extra, cables, positions,
                         ir_readings=[(i.yaw, i.pitch, i.roll) for i in r["ir"]])

    # -- test rig: plates and tethers ------------------------------------------------------------------------------
    @staticmethod
    def _quat(roll: float, pitch: float, yaw: float):
        """Plate orientation: yaw about z, then roll about x (+ = left side up), then pitch (+ = rises toward the front, i.e. -rotation about y)."""
        def q(axis, a):
            h = 0.5 * a
            v = np.zeros(4)
            v[0] = np.cos(h)
            v[1 + axis] = np.sin(h)
            return v

        def mul(a, b):
            w1, x1, y1, z1 = a
            w2, x2, y2, z2 = b
            return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                             w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])
        return mul(mul(q(2, yaw), q(0, roll)), q(1, -pitch))

    def _rig_step(self) -> None:
        """Move the plates to their roll/pitch set-points (slewed at plate_rate) and tether each chassis at its CENTRE: a spring-damper on x, y
        and yaw only, so the chassis can still pitch, roll and heave freely about that point. The plate pivots about the same point."""
        cfg, data, model, ctl = self.cfg, self.data, self.model, self.ctl
        n = cfg.num_trailers
        if self._rig_anchor is None:                          # where each chassis centre is when the rig starts (or after Reset all)
            self._rig_anchor = []
            for i in range(1, n + 1):
                x, y, yaw = self._ground_pose(i)
                self._rig_anchor.append((x, y, yaw))
            self._rig_t = float(data.time)
        t = float(data.time)
        dt = min(max(t - self._rig_t, 0.0), 0.1)
        self._rig_t = t
        step = float(ctl.get("plate_rate")) * dt
        self._tether = []
        for i in range(1, n + 1):
            ang = self._plate_ang[i - 1]
            for k, key in enumerate((f"plate{i}_roll", f"plate{i}_pitch")):
                tgt = float(ctl.get(key))
                ang[k] += float(np.clip(tgt - ang[k], -step, step))
            x0, y0, yaw0 = self._rig_anchor[i - 1]
            mid = int(model.body(f"plate_{i}").mocapid[0])
            hz = self._plate_h[i - 1]                                             # height slews at plate_height_rate (0.1 m/s) so the chassis is lifted, not thrown
            rate = float(ctl.get("plate_height_rate")) * dt
            hz += float(np.clip(float(ctl.get(f"plate{i}_height")) - hz, -rate, rate))
            self._plate_h[i - 1] = hz
            data.mocap_pos[mid] = [x0, y0, hz]
            data.mocap_quat[mid] = self._quat(np.deg2rad(ang[0]), np.deg2rad(ang[1]), yaw0)
            b = data.body(f"trailer_{i}")
            bid = int(model.body(f"trailer_{i}").id)
            vel = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bid, vel, 0)       # [rot; lin] at the body origin, world axes
            x, y, yaw = self._ground_pose(i)
            f = np.array([-cfg.view_tether_k * (x - x0) - cfg.view_tether_c * vel[3],
                          -cfg.view_tether_k * (y - y0) - cfg.view_tether_c * vel[4], 0.0])
            dyaw = float(np.arctan2(np.sin(yaw - yaw0), np.cos(yaw - yaw0)))
            tz = -cfg.view_tether_yaw_k * dyaw - cfg.view_tether_yaw_c * vel[2]
            # xfrc_applied acts at the body's centre of mass: move the force to the chassis centre (body origin) with the matching torque
            arm = np.array(b.xpos, dtype=float) - np.array(b.xipos, dtype=float)
            data.xfrc_applied[bid, :3] = f
            data.xfrc_applied[bid, 3:] = np.cross(arm, f) + np.array([0.0, 0.0, tz])
            self._tether.append((float(f[0]), float(f[1]), float(tz)))

    def _ground_pose(self, i: int) -> tuple[float, float, float]:
        """(x, y, heading) of chassis i on the ground plane: the chassis centre's x, y and the heading of its forward axis projected onto
        the ground, so roll and pitch from uneven ground do not turn into heading error (a ZYX yaw angle mixes them in)."""
        b = self.data.body(f"trailer_{i}")
        r = np.asarray(b.xmat, dtype=float).reshape(3, 3)
        return float(b.xpos[0]), float(b.xpos[1]), float(np.arctan2(r[1, 0], r[0, 0]))

    def levels_measured_balls(self):
        """Measured ball of each hitch in the lead's frame, for the Levels window (None when it cannot be told: swapped lead, or no
        tube/slide joints). From the measured chassis poses, rear tube yaw and rear bar length, as the readout reads them."""
        import snake_levels as lv
        from bar_geometry import pivot_x_m
        cfg, data = self.cfg, self.data
        world = getattr(self.controller, "measured_world", None)
        if self.swapped or not world or not self.ctl.bars:
            return None
        poses = lv.poses_to_lead_frame(world)
        p, sgn = pivot_x_m(cfg), cfg.joint_yaw_sign
        r_max = cfg.rear_bar_range_m[1]
        out = []
        for j in range(1, cfg.num_trailers):
            try:
                yr = sgn * float(data.joint(f"yaw_rear_{j}").qpos.item())
                l_r = r_max - float(data.joint(f"slide_rear_{j}").qpos.item())
            except Exception:
                out.append(None)
                continue
            xa, ya, ta = poses[j - 1]
            d = ta + np.pi + yr
            out.append((xa - p * np.cos(ta) + (l_r - p) * np.cos(d), ya - p * np.sin(ta) + (l_r - p) * np.sin(d)))
        return out

    def _check_compression(self, t: float) -> None:
        """Freeze the physics at the first sign of a hitch being pushed (a failure mode), so the state can be inspected."""
        ctl = self.ctl
        if ctl.paused or t < max(self.cfg.retension_baseline_s, self._grace_until):
            return                                   # not before the resting tension is known; 1 s grace after a resume
        for j in range(1, self.cfg.num_trailers):
            snap = self.force_snapshot(j)
            if snap and snap.get("compression"):
                ctl.paused = True
                ctl.alert = f"PAUSED: hitch {j} is in compression (Space to resume)"
                self._grace_until = t + 1.0
                return

    # -- live force diagram data ---------------------------------------------------------------------------------
    def force_snapshot(self, j: int) -> dict | None:
        """Forces on hitch j (1-based) from the simulator state: cable tensions, bar axial force, wheel thrust."""
        from forceview import make_snapshot
        cfg, data, model = self.cfg, self.data, self.model
        if not (1 <= j < cfg.num_trailers):
            return None
        cable = []
        for code, _, _ in CORNER_SIGNS:
            cable.append(abs(float(data.actuator(f"cap_t{j}_t{j + 1}_{code}").force.item())))
        bar = None
        if cfg.bar_yaw_control:
            try:
                mujoco.mj_rnePostConstraint(model, data)
                b_id = model.body(f"t{j}_rear_slider").id
                axis = np.asarray(data.xmat[b_id]).reshape(3, 3)[:, 0]
                bar = cfg.bar_force_sign * float(np.dot(np.asarray(data.cfrc_int[b_id])[3:], axis))
            except Exception:
                bar = None
        r = cfg.wheel_radius_m
        thrust = lambda i: (float(data.actuator(f"m_t{i}_l").force.item()) + float(data.actuator(f"m_t{i}_r").force.item())) / r
        s = sum(cable)
        self._cable_sum[j - 1] = s
        if self.baseline[j - 1] is None and float(data.time) >= cfg.retension_baseline_s:
            self.baseline[j - 1] = s
        yaw = 0.0
        if self.states and hasattr(self, "_last_ir"):
            yaw = float(self._last_ir[j - 1].yaw)
        return make_snapshot(j, cable, bar, thrust(j), thrust(j + 1), self.baseline[j - 1], cfg.retension_thresh_n, yaw, ball=cfg.chassis_type not in ("A3", "A5"))

    def sensor_view(self) -> dict:
        """Everything the Actuators window shows for the sensors, from the live model through the exist / noise switches
        (None = the sensor does not exist). Called once per frame by the window."""
        from loadcell import LoadCell
        cfg, data, sn = self.cfg, self.data, self.ctl.sensors
        out: dict = {"hitch": {}, "chassis": {}, "gnss": None}
        if not hasattr(self, "_lc_view") or self._lc_cfg is not cfg:
            self._lc_view, self._lc_cfg = {}, cfg
        last_ir = getattr(self, "_last_ir", None)
        for j in range(1, cfg.num_trailers):
            h = {"ir": tuple(float(v) for v in last_ir[j - 1]) if (sn.exist("ir") and last_ir and j - 1 < len(last_ir)) else None}
            if sn.exist("enc"):
                for key, joint in (("yaw_rear", f"yaw_rear_{j}"), ("yaw_front", f"yaw_front_{j + 1}"), ("pitch_rear", f"pitch_rear_{j}"),
                                   ("pitch_front", f"pitch_front_{j + 1}"), ("roll", f"roll_front_{j + 1}")):
                    if joint in self.joints:
                        h[key] = sn.encoder(float(data.joint(joint).qpos.item()))
            if sn.exist("loadcell"):
                cells = []
                for k, (code, _, _) in enumerate(CORNER_SIGNS):
                    nm = f"cap_t{j}_t{j + 1}_{code}"
                    if nm not in self.actuators:
                        continue
                    lc = self._lc_view.setdefault(nm, LoadCell(cfg, 1000 * j + k))
                    cells.append((code, lc.measure(float(data.time), abs(float(data.actuator(nm).force.item())))))
                if cells:
                    h["loadcell"] = cells
            out["hitch"][j] = h
        for i in range(1, cfg.num_trailers + 1):
            p, r = self.chassis_pitch(i)
            out["chassis"][i] = (p, r) if sn.exist("imu") else None
        if sn.exist("gnss"):
            from gnss import GNSSModel
            if not hasattr(self, "_gnss_view") or self._gnss_cfg is not cfg:
                self._gnss_view, self._gnss_cfg, self._gnss_prev = GNSSModel(cfg), cfg, None
            xy = np.array(data.body("trailer_1").xpos[:2], dtype=float)
            t = float(data.time)
            prev = self._gnss_prev
            vel = (xy - prev[1]) / (t - prev[0]) if prev and t > prev[0] else np.zeros(2)
            self._gnss_prev = (t, xy)
            g = self._gnss_view.measure(t, xy, vel)
            out["gnss"] = (g.x, g.y, g.speed, g.valid)
        return out

    def tare(self) -> None:
        """Take the current cable sums as the resting values (do this with the hitch relaxed)."""
        self.baseline = list(self._cable_sum)

    def chassis_pitch(self, i: int):
        """(pitch, pitch rate) of chassis i from its own IMU: nose up is positive, radians and rad/s."""
        model, data = self.model, self.data
        b = model.body(f"trailer_{i}")
        pitch = float(np.arcsin(np.clip(data.xmat[b.id].reshape(3, 3)[2, 0], -1.0, 1.0)))
        vel = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, b.id, vel, 1)      # local axes: [rot; lin]
        return self.ctl.sensors.imu_pitch(pitch, float(-vel[1]))                           # rotation about +y is nose DOWN; the IMU switches apply

    def _level_wheels(self) -> list:
        """EXPERIMENTAL, Segway-style: each chassis is an inverted pendulum about its axle (centre of gravity above it), so its wheels
        drive toward the side the chassis is tipping: nose up (CG behind the axle) -> reverse. The same wheel speed goes to both wheels
        of a chassis; the bars and cables couple the chassis, so on two chassis the rear ones reverse while the front ones drive forward.
        Returns the wheel speed (rad/s) to add per chassis."""
        ctl, out = self.ctl, []
        kp, kd, ref, lim = ctl.get("level_kp"), ctl.get("level_kd"), np.deg2rad(ctl.get("level_pitch")), ctl.get("level_max")
        for i in range(1, self.cfg.num_trailers + 1):
            p, pr = self.chassis_pitch(i)
            out.append(float(np.clip(-(kp * (p - ref) + kd * pr), -lim, lim)))
        return out

    def _wheel_names(self):
        return [f"m_t{i}_{s}" for i in range(1, self.cfg.num_trailers + 1) for s in ("l", "r")]

    # -- live commanded-vs-measured table -------------------------------------------------------------------------
    def readout_text(self, ir, bar_lengths, bar_yaws, joint_yaws) -> str:
        cfg, data = self.cfg, self.data
        _, r_max = cfg.rear_bar_range_m
        _, f_max = cfg.front_bar_range_m
        deg = np.rad2deg
        lines = []
        for j in range(1, cfg.num_trailers):
            k = j - 1
            r_m = r_max - float(data.joint(f"slide_rear_{j}").qpos.item()) if f"slide_rear_{j}" in self.joints else r_max
            f_m = f_max - float(data.joint(f"slide_front_{j + 1}").qpos.item()) if f"slide_front_{j + 1}" in self.joints else f_max
            lines.append(f"HITCH {j}   IR yaw {deg(ir[k].yaw):+6.1f} deg  pitch {deg(ir[k].pitch):+5.1f}  roll {deg(ir[k].roll):+5.1f}")
            lines.append(f"  bars   rear  cmd {bar_lengths[k][0]:5.3f} / meas {r_m:5.3f} m    front cmd {bar_lengths[k][1]:5.3f} / meas {f_m:5.3f} m")
            if self.ctl.bars:
                tr = float(data.joint(f"yaw_rear_{j}").qpos.item())
                tf = float(data.joint(f"yaw_front_{j + 1}").qpos.item())
                lines.append(f"  tubes  rear  cmd {deg(bar_yaws[k][0]):+6.1f} / meas {deg(tr):+6.1f} deg   front cmd {deg(bar_yaws[k][1]):+6.1f} / meas {deg(tf):+6.1f} deg")
            tens = []
            for code, _, _ in CORNER_SIGNS:
                nm = f"cap_t{j}_t{j + 1}_{code}"
                try:
                    tens.append(f"{code} {float(data.actuator(nm).ctrl.item()):.3f}/{float(data.tendon(f't{j}_t{j + 1}_{code}').length.item()):.3f}")
                except Exception:
                    tens.append(f"{code} {float(data.actuator(nm).ctrl.item()):.3f}/-")
            lines.append("  cables (cmd/actual m): " + "  ".join(tens))
            if self.ctl.bars:
                # Does the cable-length formula match the model? Evaluate it at the MEASURED pose (tube yaws, bar lengths, ball
                # angles from the IR camera) and compare with the real tendon length. ~0 mm means the formula includes the angles
                # correctly; a systematic error means the formula and the model disagree.
                try:
                    tr_m = float(data.joint(f"yaw_rear_{j}").qpos.item())
                    tf_m = float(data.joint(f"yaw_front_{j + 1}").qpos.item())
                    ball = ball_ypr_from_trailer_relative((ir[k].yaw, ir[k].pitch, ir[k].roll), tr_m, tf_m)
                    errs = []
                    for code, ys, zs in CORNER_SIGNS:
                        f_len = trailer_cable_len(tr_m, tf_m, ball, ys, zs, cfg, r_m, f_m)
                        a_len = float(data.tendon(f"t{j}_t{j + 1}_{code}").length.item())
                        errs.append(f"{code} {1000.0 * (f_len - a_len):+.1f}")
                    lines.append("  formula check (formula - actual tendon, mm, at the measured pose): " + "  ".join(errs))
                except Exception:
                    pass
        if self.rig:
            lines.append("RIG   plate roll/pitch (deg)   tether Fx / Fy (N)  Tz (N*m)")
            for i, (ang, th) in enumerate(zip(self._plate_ang, self._tether), start=1):
                lines.append(f"  chassis {i}: roll {ang[0]:+5.1f} pitch {ang[1]:+5.1f}   tether {th[0]:+7.1f} {th[1]:+7.1f}  {th[2]:+7.1f}")
        lines.append("WHEELS (cmd rad/s)  L / R")
        for i in range(1, cfg.num_trailers + 1):
            l = float(data.actuator(f"m_t{i}_l").ctrl.item())
            r = float(data.actuator(f"m_t{i}_r").ctrl.item())
            st = f"   law: v {self.states[i - 1][0]:+.3f} m/s  w {self.states[i - 1][1]:+.3f} rad/s" if i - 1 < len(self.states) else ""
            lines.append(f"  trailer {i}: {l:+7.2f} / {r:+7.2f}{st}")
        return "\n".join(lines)
