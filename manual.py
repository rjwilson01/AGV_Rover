"""State for the --view sandbox: set-points, algorithm switches, key handling and the text panel.

No viewer / physics / Tk code here, so it can be tested without a window. The physics side is in sandbox.py and the
pop-out window in tkpanel.py.

SET-POINTS are numbers you control. ALGORITHM SWITCHES decide, for each stage of the real controller, whether the
controller's own output is used (ON) or your manual set-point (OFF):

    wheel_law      ON: lead wheels from lead speed + curvature, follower wheels from the hitch kinematics + measured
                       hitch yaw (the real follower law).   OFF: every wheel at the manual 'all wheels speed'.
    bar_len_law    ON: bar lengths from the A2 controller (tightness law, driven by the curvature the followers see).
                   OFF: manual rear/front bar length set-points.
    bar_yaw_law    ON: tube yaw from the controller's feed-forward (arctan(length * curvature)).
                   OFF: the manual hitch-yaw set-point (split between the two tubes, ball takes the rest).
    pitch_limit    ON: bars shorten when the hitch pitch would put a bar end on the ground.
    tube_geometry  ON: follower wheel law uses the ball's true off-axis position from the tube yaws.
    cable_measured ON: cables sized for the MEASURED tube yaws and bar lengths.  OFF: for the commanded ones.
    ball_hold_ir   ON: ball pitch/roll is held at the value measured by the IR camera (ignores manual pitch/roll).
                   OFF: the manual ball pitch/roll set-points are used.

STEERING says where the lead's speed and curvature come from (there is no path follower in the sandbox):

    setpoints      the 'lead speed' and 'lead curvature' rows below.
    joystick       a stick: up/down = speed, left/right = curvature (left = left turn for whoever leads), scaled by 'joystick
                   full-scale speed' and 'joystick full-scale curvature'. The Tk pad springs back to centre when released unless
                   'Latch' is ticked; the arrow keys nudge it in steps and Backspace centres it.

LEAD says which end of the train leads. 'Swap lead' makes the last trailer (the caboose) the lead: the same controller then runs on
the mirrored train (leadswap.py), so the train is pulled the other way. Swapping stops the lead and centres the stick.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# GLFW key codes (MuJoCo viewer) -- the Tk window maps its own keysyms onto these
KEY_SPACE, KEY_R, KEY_BACKSPACE = 32, 82, 259
KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP = 262, 263, 264, 265
KEY_PAGE_UP, KEY_PAGE_DOWN = 266, 267
KEY_J, KEY_L = 74, 76          # J: toggle joystick steering, L: swap the lead

STEER_MODES = ("setpoints", "joystick")
JOY_DEADZONE = 0.05            # fraction of full deflection treated as zero
JOY_KEY_STEP = 0.1             # arrow-key nudge of the stick

# (name, default, label, cfg field it toggles or None)
FLAGS = (
    ("wheel_law", True, "Wheel-speed law (follower speeds from hitch kinematics)", None),
    ("bar_len_law", True, "Bar-length law (tightness from curvature)", None),
    ("bar_yaw_law", False, "Tube-yaw law (feed-forward from curvature)", None),
    ("pitch_limit", True, "Pitch limit (shorten bars near the ground)", "bar_pitch_limit"),
    ("tube_geometry", True, "Wheel law uses tube/ball geometry", "wheel_use_tube_geometry"),
    ("cable_measured", True, "Cables sized for MEASURED tubes/bars", "cable_use_measured_tubes"),
    ("pose_corr", False, "A2 levels: L3 also corrects the measured-vs-desired pose error", "levels_pose_correction"),
    ("level_wheels", False, "Level: wheels balance each chassis's pitch (EXPERIMENTAL)", None),
    ("ball_hold_ir", False, "Ball pitch/roll held by IR (off: manual)", "use_ir_camera_feedback"),
)


@dataclass
class Param:
    key: str            # short id, e.g. "h1_yaw"
    label: str          # shown on screen
    unit: str
    value: float
    default: float
    lo: float
    hi: float
    step: float         # base step per key press
    scale: float = 1.0  # multiplier applied to the step (Page Up/Down)

    def nudge(self, direction: int) -> None:
        self.value = float(np.clip(self.value + direction * self.step * self.scale, self.lo, self.hi))


class ManualControls:
    def __init__(self, cfg):
        self.cfg = cfg
        self.bars = bool(cfg.bar_yaw_control)
        self.paused = False
        self.pause_on_compression = bool(cfg.view_pause_on_compression)
        self.alert = ""                                  # why the physics was paused automatically
        self.steer_mode = "setpoints"                    # see STEERING above
        self.joy = [0.0, 0.0]                            # stick deflection, -1..1: [x (right +), y (up = forward +)]
        self.joy_latch = False                           # keep the deflection when the mouse is released
        self.steps_per_frame = int(cfg.view_steps_per_frame)       # 0 = automatic
        self.max_steps_per_frame = max(int(cfg.view_max_steps_per_frame), 1)
        self.ui_hz = float(cfg.view_ui_hz)               # 0 = redraw every frame
        self.steps_now = 1                               # what the viewer loop is using (shown in the readout)
        self.reset_run_requested = False                 # 'Reset all': the sandbox also puts the train back and starts the controller afresh
        self.rtf: float | None = None                    # sim seconds per wall second, measured by the viewer loop
        self.level_manual = False                        # Levels window: True = the desired chassis poses are the ones you dragged (level_poses)
        self.level_poses: list | None = None             # [(x, y, heading rad)] per chassis in the lead's own frame (lead first, fixed at 0)
        self.swapped = False                             # False: trailer 1 leads. True: the caboose leads (mirrored controller)
        self.params: list[Param] = []
        self.sel = 0
        self.flags = {name: default for name, default, _, _ in FLAGS}
        from sensorstate import SensorState
        self.sensors = SensorState(cfg)                       # live exist / noise switches per sensor (the Actuators window)
        for name, _, _, field in FLAGS:                      # a flag that mirrors a config field starts from the config
            if field is not None and hasattr(cfg, field):
                self.flags[name] = bool(getattr(cfg, field)) if name != "ball_hold_ir" else False
        if getattr(cfg, "control_levels", False):         # layered control: the tube yaws come from Level 4. Left off, the tubes sit at your 0 deg
            self.flags["bar_yaw_law"] = True              # set-point with up to 200 N*m and fight every bend (that dragged the lead straight)
        yl, yh = cfg.yaw_angle_range_deg
        r_min, r_max = cfg.rear_bar_range_m
        f_min, f_max = cfg.front_bar_range_m
        kmax = float(cfg.max_curvature)
        k_joy = kmax
        try:                                             # the curvature the hitches can follow is a better stick full-scale
            from planner import chain_curvature_limit
            k_chain = float(chain_curvature_limit(cfg, cfg.planner_margin))
            if k_chain > 0.0:
                k_joy = min(kmax, k_chain)
        except Exception:
            pass
        if cfg.drive_curvature_limit > 0.0:
            k_joy = min(k_joy, cfg.drive_curvature_limit)
        self.params += [
            Param("lead_speed", "lead speed", "m/s", float(cfg.view_lead_speed_mps), float(cfg.view_lead_speed_mps), -2.0, 2.0, 0.05),
            Param("lead_kappa", "lead curvature", "1/m", 0.0, 0.0, -kmax, kmax, 0.02),
            Param("follow_kappa", "curvature the followers see", "1/m", 0.0, 0.0, -kmax, kmax, 0.02),
            Param("wheel_speed", "all wheels speed (wheel law OFF)", "m/s", 0.0, 0.0, -3.0, 3.0, 0.05),
            Param("joy_speed_max", "joystick full-scale speed", "m/s", float(cfg.v_center_mps), float(cfg.v_center_mps), 0.05, 2.0, 0.05),
            Param("joy_kappa_max", "joystick full-scale curvature", "1/m", k_joy, k_joy, 0.02, max(kmax, k_joy), 0.02),
        ]
        for j in range(1, cfg.num_trailers):
            self.params += [
                Param(f"h{j}_yaw", f"hitch {j} yaw (yaw law OFF)", "deg", 0.0, 0.0, float(yl), float(yh), 1.0),
                Param(f"h{j}_pitch", f"hitch {j} ball pitch", "deg", 0.0, 0.0, -30.0, 30.0, 1.0),
                Param(f"h{j}_roll", f"hitch {j} ball roll", "deg", 0.0, 0.0, -30.0, 30.0, 1.0),
                Param(f"h{j}_rear", f"hitch {j} rear bar (len law OFF)", "m", r_max, r_max, r_min, r_max, 0.02),
                Param(f"h{j}_front", f"hitch {j} front bar (len law OFF)", "m", f_max, f_max, f_min, f_max, 0.02),
            ]
        if getattr(cfg, "view_plates", False):
            # TEST RIG: tiltable plates under the chassis (set-points below), open-loop controller switches off, the stick not used
            for name in ("wheel_law", "bar_len_law", "bar_yaw_law"):
                self.flags[name] = False
            self.params += [Param("plate_friction", "plate friction (sliding, live)", "mu", float(cfg.view_plate_friction), float(cfg.view_plate_friction), 0.0, 2.0, 0.01)]
            self.params += [Param("plate_rate", "plate speed", "deg/s", float(cfg.view_plate_rate_dps), float(cfg.view_plate_rate_dps), 0.5, 60.0, 0.5),
                            Param("plate_height_rate", "plate height speed", "m/s", float(cfg.view_plate_height_rate_mps), float(cfg.view_plate_height_rate_mps), 0.01, 1.0, 0.01)]
            for i in range(1, cfg.num_trailers + 1):
                self.params += [
                    Param(f"plate{i}_roll", f"plate {i} roll (+ = left side up)", "deg", 0.0, 0.0, -45.0, 45.0, 1.0),
                    Param(f"plate{i}_pitch", f"plate {i} pitch (+ = rises toward the front)", "deg", 0.0, 0.0, -45.0, 45.0, 1.0),
                    Param(f"plate{i}_height", f"plate {i} height at its pivot", "m", float(cfg.view_plate_height_m), float(cfg.view_plate_height_m), 0.0, float(cfg.view_plate_height_max_m), 0.01),
                ]
        self.params += [
            Param("level_kp", "level: wheel speed per rad of pitch error", "rad/s/rad", 12.0, 12.0, 0.0, 60.0, 1.0),
            Param("level_kd", "level: wheel speed per rad/s of pitch rate", "rad/s/(rad/s)", 1.5, 1.5, 0.0, 10.0, 0.1),
            Param("level_pitch", "level: pitch each chassis is held at (nose up +)", "deg", 0.0, 0.0, -45.0, 45.0, 1.0),
            Param("level_max", "level: largest wheel speed the law may add", "rad/s", 3.0, 3.0, 0.5, 10.0, 0.5),
        ]
        from directstate import DirectState
        self.direct = DirectState(cfg)       # Actuators window: every wheel, bar and cable driven by hand (see directstate.py)
        self.readout = ""        # filled by the sandbox each frame: commanded vs measured values

    def copy_state_from(self, old: "ManualControls") -> None:
        """Carry the set-point values, switches and selection over after an XML reload (matched by key)."""
        vals = {p.key: p for p in old.params}
        for p in self.params:
            if p.key in vals:
                p.value = float(np.clip(vals[p.key].value, p.lo, p.hi))
                p.scale = vals[p.key].scale
        self.flags.update({k: v for k, v in old.flags.items() if k in self.flags})
        self.steer_mode, self.joy, self.joy_latch, self.swapped = old.steer_mode, list(old.joy), old.joy_latch, old.swapped
        self.paused = old.paused
        self.steps_per_frame, self.max_steps_per_frame, self.ui_hz = old.steps_per_frame, old.max_steps_per_frame, old.ui_hz
        if old.level_poses is not None and len(old.level_poses) == self.cfg.num_trailers:
            self.level_manual, self.level_poses = old.level_manual, list(old.level_poses)
        self.pause_on_compression = old.pause_on_compression
        self.direct.copy_state_from(old.direct)
        self.sensors.copy_from(old.sensors)
        self.sel = min(old.sel, len(self.params) - 1)

    # -- values ---------------------------------------------------------------------------------------------------
    def get(self, key: str) -> float:
        return next(p.value for p in self.params if p.key == key)

    def reset_all(self) -> None:
        self.direct.reset()
        for p in self.params:
            p.value = p.default
        self.centre_joystick()
        self.level_manual, self.level_poses = False, None
        self.reset_run_requested = True

    # -- steering and lead ----------------------------------------------------------------------------------------
    def set_steer_mode(self, mode: str) -> None:
        if mode not in STEER_MODES:
            raise ValueError(f"steering mode must be one of {STEER_MODES}, got {mode!r}")
        if mode != self.steer_mode:
            self.steer_mode = mode                       # the stick and the set-points always show the same command (sync_stick), so nothing jumps

    def set_joystick(self, x: float, y: float) -> None:
        self.joy = [float(np.clip(x, -1.0, 1.0)), float(np.clip(y, -1.0, 1.0))]

    def centre_joystick(self) -> None:
        self.joy = [0.0, 0.0]

    def release_joystick(self) -> None:
        """The mouse let go of the stick: spring back to centre unless it is latched."""
        if not self.joy_latch:
            self.centre_joystick()

    def _unshape(self, v: float, full: float) -> float:
        """Inverse of the stick's dead-zone shaping: the stick deflection that gives the command v (full = full-scale)."""
        u = max(-1.0, min(1.0, v / full)) if full else 0.0
        return 0.0 if u == 0.0 else float(np.sign(u)) * (abs(u) * (1.0 - JOY_DEADZONE) + JOY_DEADZONE)

    def sync_stick(self) -> None:
        """Keep the stick and the lead speed / curvature set-points showing the same thing, whichever one you are moving.

        Joystick mode: the stick writes the set-points. Set-points mode: the stick follows the set-points (the knob moves
        when you change a row, to the nearest deflection the stick range allows)."""
        names = {p.key: p for p in self.params}
        if "lead_speed" not in names:
            return
        if self.steer_mode == "joystick":
            v, k = self.joystick_command()
            names["lead_speed"].value, names["lead_kappa"].value = v, k
        else:
            self.joy = [float(np.clip(-self._unshape(self.get("lead_kappa"), self.get("joy_kappa_max")), -1, 1)),
                        float(np.clip(self._unshape(self.get("lead_speed"), self.get("joy_speed_max")), -1, 1))]

    def joystick_command(self) -> tuple[float, float]:
        """(speed m/s, curvature 1/m) for the lead from the stick, in the LEAD's own frame: up = its forward, stick left = its left turn."""
        def shape(u: float) -> float:
            a = abs(u)
            return 0.0 if a < JOY_DEADZONE else float(np.sign(u)) * (a - JOY_DEADZONE) / (1.0 - JOY_DEADZONE)
        x, y = self.joy
        return shape(y) * self.get("joy_speed_max"), -shape(x) * self.get("joy_kappa_max")

    def lead_command(self) -> tuple[float, float]:
        """What the lead is told: the stick in joystick mode, otherwise the two set-points."""
        self.sync_stick()
        if self.steer_mode == "joystick":
            return self.joystick_command()
        return self.get("lead_speed"), self.get("lead_kappa")

    def toggle_swap(self) -> bool:
        """Swap which end leads. The lead is stopped and the stick centred first: the roles change under a moving train otherwise."""
        self.swapped = not self.swapped
        self.level_manual, self.level_poses = False, None      # dragged poses are in the old lead's frame
        self.centre_joystick()
        for key in ("lead_speed", "lead_kappa", "follow_kappa"):
            p = next(p for p in self.params if p.key == key)
            p.value = 0.0
        return self.swapped

    def lead_label(self) -> str:
        n = self.cfg.num_trailers
        return f"trailer {n} (the caboose)" if self.swapped else "trailer 1 (the front)"

    def toggle(self, name: str) -> bool:
        self.flags[name] = not self.flags[name]
        return self.flags[name]

    def cfg_overrides(self) -> dict:
        """Config fields implied by the switches (applied by the sandbox with dataclasses.replace)."""
        out = {field: self.flags[name] for name, _, _, field in FLAGS if field is not None}
        out.update(self.sensors.cfg_overrides())
        return out

    # -- keys -----------------------------------------------------------------------------------------------------
    def key(self, code: int) -> bool:
        """Handle a key press; True if it was one of ours."""
        n = len(self.params)
        stick = self.steer_mode == "joystick"
        if stick and code in (KEY_RIGHT, KEY_LEFT, KEY_UP, KEY_DOWN):        # in joystick mode the arrows move the stick, not the selection
            dx = {KEY_RIGHT: +1.0, KEY_LEFT: -1.0}.get(code, 0.0)
            dy = {KEY_UP: +1.0, KEY_DOWN: -1.0}.get(code, 0.0)
            self.set_joystick(self.joy[0] + dx * JOY_KEY_STEP, self.joy[1] + dy * JOY_KEY_STEP)
        elif code == KEY_J:
            self.set_steer_mode("setpoints" if stick else "joystick")
        elif code == KEY_L:
            self.toggle_swap()
        elif code == KEY_RIGHT:
            self.sel = (self.sel + 1) % n
        elif code == KEY_LEFT:
            self.sel = (self.sel - 1) % n
        elif code == KEY_UP:
            self.params[self.sel].nudge(+1)
        elif code == KEY_DOWN:
            self.params[self.sel].nudge(-1)
        elif code == KEY_PAGE_UP:
            self.params[self.sel].scale = min(self.params[self.sel].scale * 2.0, 32.0)
        elif code == KEY_PAGE_DOWN:
            self.params[self.sel].scale = max(self.params[self.sel].scale * 0.5, 1.0 / 16.0)
        elif code == KEY_BACKSPACE:
            if stick:
                self.centre_joystick()
            else:
                self.params[self.sel].value = self.params[self.sel].default
        elif code == KEY_R:
            self.reset_all()
        elif code == KEY_SPACE:
            self.paused = not self.paused
            if not self.paused:
                self.alert = ""
        else:
            return False
        return True

    # -- on-screen text (viewer overlay; the Tk window shows the same information as widgets) ----------------------
    def panel(self) -> tuple[str, str]:
        head = [
            "MANUAL SANDBOX" + ("   [PHYSICS PAUSED]" if self.paused else ""),
            *([self.alert] if self.alert else []),
            "Left/Right select | Up/Down +/- | PgUp/PgDn step | Backspace zero | R reset | Space pause | J joystick | L swap lead",
            "(the pop-out window has the same controls plus switches for each algorithm)",
            f"LEAD: {self.lead_label()}   STEERING: {self.steer_mode}"
            + (f"   stick x {self.joy[0]:+.2f} y {self.joy[1]:+.2f} (arrows move it, Backspace centres)" if self.steer_mode == "joystick" else ""),
            "",
        ]
        left = list(head)
        right = [""] * len(head)
        for name, _, label, _ in FLAGS:
            left.append(f"[{'x' if self.flags[name] else ' '}] {label}")
            right.append("")
        left.append("")
        right.append("")
        for i, p in enumerate(self.params):
            left.append(("> " if i == self.sel else "  ") + p.label)
            right.append(f"{p.value:+8.2f} {p.unit}  (step {p.step * p.scale:g}, {p.lo:g}..{p.hi:g})")
        return "\n".join(left), "\n".join(right)
