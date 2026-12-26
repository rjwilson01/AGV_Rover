"""Direct actuator control for the manual sandbox (--view): one panel per chassis, each with that chassis's wheels and the hitch behind it.

No Tk here, so it can be tested headless; the window is actuatorwin.py.

Per chassis i (the last chassis has no hitch behind it, so no drawbar or cable actuators):
  wheels   left and right wheel speeds (m/s), or combined: one joystick (up = forward, right = turn right, the left wheel runs faster).
  bars     dbl: rear and front bar length (m), or combined: one length for both.
           dby: rear and front tube yaw (deg), or combined: one total hitch yaw, shared equally by the two tubes (as the manual yaw does).
  cables   the four cable lengths as a change from the geometric neutral length (mm, + = longer), or combined into three:
             mode "top / bottom / yaw"      top = both upper cables, bottom = both lower cables, yaw = + on the port (left) pair, - on the starboard pair
             mode "port / starboard / pitch" port = both left cables, starboard = both right cables, pitch = + on the upper pair, - on the lower pair
           so a zero third control leaves the pair midpoint where the other two put it.
  brace    (chassis A3 and A5, which have no cables) the pitch brace angle (deg). A5 has a brace at each end of its fixed bar and no length or
           yaw actuators (yaw is passive and only measured): the two braces are separate sliders, or combined into one pitch.
A panel's wheels and its hitch each have a 'direct' switch; off = the controller's laws drive them as before.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

WHEEL_MODES = ("torque (N*m)", "speed (m/s)")      # level 1 is the actuator (force); speed is the geometric level above it
WHEEL_TORQUE_MAX_NM = 40.0                        # PLACEHOLDER: full-stick wheel torque in torque mode (set from the motor and gearbox)
BRACE_MODES = ("length (mm)", "pitch (deg)")     # A5: the brace is a straight length at the lowest level; pitch is the next level up
CABLE_MODES = ("top / bottom / yaw", "port / starboard / pitch")
CODES = (("tl", 1.0, 1.0), ("tr", -1.0, 1.0), ("bl", 1.0, -1.0), ("br", -1.0, -1.0))     # (code, y sign: + = port/left, z sign: + = top)


@dataclass
class Panel:
    index: int                       # chassis number, 1 = lead
    has_hitch: bool                  # False for the last chassis
    has_bars: bool                   # telescoping bars and yaw tubes (A2, A3, A4)
    has_cables: bool                 # False on A3
    has_brace: bool                  # A3
    wheels_on: bool = False
    wheels_combined: bool = True
    joy_latch: bool = False          # the stick keeps its deflection when released (Tk window; the tablet has its own Latch)
    wheel_mode: str = WHEEL_MODES[1]  # torque: the wheels push with a force whatever the speed (opposite pairs can hold a tension with no movement)
    torque_active: bool = False      # torque was written last step: zero it when the mode or Direct goes off
    torque_l: float = 0.0            # N*m, torque mode with separate wheels
    torque_r: float = 0.0
    wheel_l: float = 0.0
    wheel_r: float = 0.0
    joy: list = field(default_factory=lambda: [0.0, 0.0])
    hitch_on: bool = False
    len_combined: bool = True
    len_rear: float = 0.0
    len_front: float = 0.0
    yaw_combined: bool = True
    yaw_total: float = 0.0           # deg
    yaw_rear: float = 0.0
    yaw_front: float = 0.0
    cables_combined: bool = True
    cable_mode: str = CABLE_MODES[0]
    cable_mm: dict = field(default_factory=lambda: {"tl": 0.0, "tr": 0.0, "bl": 0.0, "br": 0.0})
    combo_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])     # first, second, third control of the current mode
    brace_deg: float = 0.0           # A3: the brace; A5: the rear brace (both braces when brace_combined)
    brace_front_deg: float = 0.0     # A5: the front brace (used when not brace_combined)
    brace_combined: bool = True      # A5: one pitch control for both braces
    brace_mode: str = BRACE_MODES[0]  # A5: sliders are brace stroke (mm) or pitch (deg)
    brace_mm: float = 0.0            # A5 stroke, rear (or both when combined)
    brace_front_mm: float = 0.0
    two_braces: bool = False         # A5: a pitch brace at each end of the bar
    bars_driven: bool = True         # False on A5: fixed length and passive yaw, so no length or yaw actuators to drive

    # -- mapping -------------------------------------------------------------------------------------------------------
    def wheel_torques_nm(self) -> tuple[float, float]:
        """Torque mode: the stick or the two sliders give N*m (the same mixing as the speeds: up = forward, right = turn right)."""
        if not self.wheels_combined:
            return self.torque_l, self.torque_r
        x, y = self.joy
        return (float(np.clip(y + 0.5 * x, -1, 1)) * WHEEL_TORQUE_MAX_NM, float(np.clip(y - 0.5 * x, -1, 1)) * WHEEL_TORQUE_MAX_NM)

    def wheel_speeds_mps(self, vmax: float) -> tuple[float, float]:
        if not self.wheels_combined:
            return self.wheel_l, self.wheel_r
        x, y = self.joy
        left, right = vmax * (y + 0.5 * x), vmax * (y - 0.5 * x)
        return float(np.clip(left, -vmax, vmax)), float(np.clip(right, -vmax, vmax))

    def tube_yaws_deg(self) -> tuple[float, float]:
        if self.yaw_combined:
            return self.yaw_total / 2.0, self.yaw_total / 2.0
        return self.yaw_rear, self.yaw_front

    def bar_lengths_m(self) -> tuple[float, float]:
        return (self.len_rear, self.len_rear) if self.len_combined else (self.len_rear, self.len_front)

    def cable_delta_m(self) -> dict:
        """Change from the neutral length (m) for tl, tr, bl, br."""
        if not self.cables_combined:
            return {c: v / 1000.0 for c, v in self.cable_mm.items()}
        a, b, c = (v / 1000.0 for v in self.combo_mm)
        if self.cable_mode == CABLE_MODES[0]:           # a = top, b = bottom, c = yaw
            return {"tl": a + c, "tr": a - c, "bl": b + c, "br": b - c}
        return {"tl": a + c, "bl": a - c, "tr": b + c, "br": b - c}      # a = port, b = starboard, c = pitch

    def brace_degs(self, cfg) -> tuple[float, float]:
        """(rear, front) brace pitch in deg that the sliders ask for. In length mode the stroke is turned into pitch by the lever arm."""
        if self.brace_mode == BRACE_MODES[1] or not self.two_braces:
            return self.brace_deg, (self.brace_deg if self.brace_combined else self.brace_front_deg)
        conv = lambda mm: float(np.degrees(np.arcsin(np.clip(mm / 1000.0 / cfg.brace_lever_m, -1.0, 1.0))))
        r = conv(self.brace_mm)
        return r, (r if self.brace_combined else conv(self.brace_front_mm))

    def set_cable_mode(self, mode: str) -> None:
        self.cable_mode = mode
        self.combo_mm = [0.0, 0.0, 0.0]


class DirectState:
    def __init__(self, cfg):
        self.cfg = cfg
        self.panels: list[Panel] = []
        n = int(cfg.num_trailers)
        bars = bool(cfg.bar_yaw_control)
        brace = cfg.chassis_type in ("A3", "A5")
        for i in range(1, n + 1):
            p = Panel(i, i < n, bars, not brace, brace)
            p.len_rear, p.len_front = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
            p.two_braces = cfg.chassis_type == "A5"
            p.bars_driven = cfg.chassis_type != "A5"
            self.panels.append(p)

    def copy_state_from(self, old: "DirectState") -> None:
        if old is not None and len(old.panels) == len(self.panels):
            for new, o in zip(self.panels, old.panels):
                for k, v in o.__dict__.items():
                    if k not in ("has_hitch", "has_bars", "has_cables", "has_brace", "index"):
                        setattr(new, k, v)

    def set_remote(self, index: int, msg: dict) -> None:
        """Apply one chassis's fields from the tablet page. Every value is clipped here (the page does not know the config ranges):
        lengths and yaws arrive as fractions (len_frac_*: 0 = shortest, 1 = longest; *_yaw_frac and brace_frac: -1..1 of the travel)."""
        if not 1 <= index <= len(self.panels) or not isinstance(msg, dict):
            return
        p, cfg = self.panels[index - 1], self.cfg

        def num(k, lo, hi, default=0.0):
            try:
                return float(np.clip(float(msg[k]), lo, hi))
            except (KeyError, TypeError, ValueError):
                return default

        for k in ("wheels_on", "wheels_combined", "hitch_on", "len_combined", "yaw_combined", "cables_combined"):
            if k in msg:
                setattr(p, k, bool(msg[k]))
        if "wheel_mode" in msg:
            p.wheel_mode = WHEEL_MODES[0 if int(num("wheel_mode", 0, 1)) == 0 else 1]
        if "wheel_l" in msg:
            p.wheel_l = num("wheel_l", -1.5, 1.5)
        if "wheel_r" in msg:
            p.wheel_r = num("wheel_r", -1.5, 1.5)
        if isinstance(msg.get("joy"), (list, tuple)) and len(msg["joy"]) == 2:
            p.joy[:] = [float(np.clip(float(v), -1.0, 1.0)) for v in msg["joy"]]
        if "cable_mode" in msg:
            mode = CABLE_MODES[1 if int(num("cable_mode", 0, 1)) == 1 else 0]
            if mode != p.cable_mode:
                p.set_cable_mode(mode)
        if isinstance(msg.get("combo_mm"), (list, tuple)) and len(msg["combo_mm"]) == 3:
            p.combo_mm[:] = [float(np.clip(float(v), -150.0, 150.0)) for v in msg["combo_mm"]]
        if isinstance(msg.get("cable_mm"), dict):
            for c in ("tl", "tr", "bl", "br"):
                if c in msg["cable_mm"]:
                    p.cable_mm[c] = float(np.clip(float(msg["cable_mm"][c]), -150.0, 150.0))
        if "len_frac_rear" in msg:
            lo, hi = cfg.rear_bar_range_m
            p.len_rear = lo + num("len_frac_rear", 0.0, 1.0) * (hi - lo)
        if "len_frac_front" in msg:
            lo, hi = cfg.front_bar_range_m
            p.len_front = lo + num("len_frac_front", 0.0, 1.0) * (hi - lo)
        rl, rh = cfg.rear_bar_yaw_range_deg
        fl, fh = cfg.front_bar_yaw_range_deg

        def span(frac, lo, hi):
            return frac * (hi if frac >= 0.0 else -lo)
        if "yaw_total_frac" in msg:
            p.yaw_total = span(num("yaw_total_frac", -1.0, 1.0), rl + fl, rh + fh)
        if "yaw_rear_frac" in msg:
            p.yaw_rear = span(num("yaw_rear_frac", -1.0, 1.0), rl, rh)
        if "yaw_front_frac" in msg:
            p.yaw_front = span(num("yaw_front_frac", -1.0, 1.0), fl, fh)
        if "brace_frac" in msg:
            p.brace_deg = num("brace_frac", -1.0, 1.0) * cfg.brace_pitch_range_deg
        if "brace_front_frac" in msg:
            p.brace_front_deg = num("brace_front_frac", -1.0, 1.0) * cfg.brace_pitch_range_deg
        if "brace_combined" in msg:
            p.brace_combined = bool(msg["brace_combined"])

    def any_on(self) -> bool:
        return any(p.wheels_on or p.hitch_on for p in self.panels)

    def reset(self) -> None:
        for p in self.panels:
            keep = (p.index, p.has_hitch, p.has_bars, p.has_cables, p.has_brace)
            fresh = Panel(*keep)
            fresh.len_rear, fresh.len_front = self.cfg.rear_bar_range_m[1], self.cfg.front_bar_range_m[1]
            p.__dict__.update(fresh.__dict__)

    # -- apply to the model ------------------------------------------------------------------------------------------------
    def apply(self, sb, vmax: float) -> None:
        """Write the direct commands into the actuators, after the laws have written theirs."""
        from bar_geometry import trailer_cable_len
        from BaseSnakeController import calc_cable_len
        cfg, data, acts = sb.cfg, sb.data, sb.actuators
        rad = np.deg2rad
        r_max, f_max = cfg.rear_bar_range_m[1], cfg.front_bar_range_m[1]
        for p in self.panels:
            i = p.index
            torque = p.wheels_on and p.wheel_mode == WHEEL_MODES[0]
            if torque:
                # Force at the wheel: the speed servo is told the wheel's own speed (zero error, no force) and the torque goes on the joint directly.
                for side, tq in zip(("l", "r"), p.wheel_torques_nm()):
                    d = sb.model.joint(f"j_t{i}_{side}").dofadr[0]
                    data.actuator(f"m_t{i}_{side}").ctrl = float(data.qvel[d])
                    data.qfrc_applied[d] = tq
                p.torque_active = True
            else:
                if p.torque_active:
                    for side in ("l", "r"):
                        data.qfrc_applied[sb.model.joint(f"j_t{i}_{side}").dofadr[0]] = 0.0
                    p.torque_active = False
                if p.wheels_on:
                    left, right = p.wheel_speeds_mps(vmax)
                    data.actuator(f"m_t{i}_l").ctrl = left / cfg.wheel_radius_m
                    data.actuator(f"m_t{i}_r").ctrl = right / cfg.wheel_radius_m
            if not (p.has_hitch and p.hitch_on):
                continue
            j = i
            delta = p.cable_delta_m()
            if p.has_bars:
                r_len, f_len = p.bar_lengths_m()
                yr, yf = (rad(v) for v in p.tube_yaws_deg())
                if p.bars_driven:                       # A5: fixed bar, passive yaw: nothing to drive here
                    if f"act_slide_rear_{j}" in acts:
                        data.actuator(f"act_slide_rear_{j}").ctrl = r_max - r_len
                    if f"act_slide_front_{j + 1}" in acts:
                        data.actuator(f"act_slide_front_{j + 1}").ctrl = f_max - f_len
                    data.actuator(f"act_yaw_rear_{j}").ctrl = yr
                    data.actuator(f"act_yaw_front_{j + 1}").ctrl = yf
                br, bf = p.brace_degs(cfg)
                if p.has_brace and f"act_pitch_rear_{j}" in acts:
                    data.actuator(f"act_pitch_rear_{j}").ctrl = rad(br)
                if p.has_brace and f"act_pitch_front_{j + 1}" in acts:      # A5: the front brace (the rear one's angle when combined)
                    data.actuator(f"act_pitch_front_{j + 1}").ctrl = rad(bf)
                if p.has_cables:
                    for code, ys, zs in CODES:
                        data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                            trailer_cable_len(yr, yf, (0.0, 0.0, 0.0), ys, zs, cfg, r_len, f_len)
                            - cfg.cable_preload_offset_m + delta[code])
            elif p.has_cables:
                for code, ys, zs in CODES:
                    data.actuator(f"cap_t{j}_t{j + 1}_{code}").ctrl = (
                        calc_cable_len(0.0, 0.0, 0.0, ys, zs, cfg) - cfg.cable_preload_offset_m + delta[code])
